#!/usr/bin/env python
"""
Compare the VLM with the robot's existing networks on the evaluation photos of vlm_photo_test.py: which source should
answer each attribute (LLM_PLANNING_DISCUSSION.md 37k, 37n). A benchmark for us, not a test.

    vlm_compare_networks.py --detect         write detections.json next to the photos: the boxes the robot's detectors
                                             give (YOLO26m objects, YOLOv8-pose people), for vlm_photo_test.py --boxes
                                             detector
    vlm_compare_networks.py                  score the existing networks against the expected answers
    vlm_compare_networks.py --vlm run.json   side by side with a run of vlm_photo_test.py (its crop view by default)

The networks are the robot's, run on the photos as on a camera frame scaled to 640:
- objects: yolo26m (yolo_onnx_ros' model, ED's confidence 0.4), its labels translated with the environment's label map
  (robocup_knowledge detector_labels): a type, a category or nothing; the colour is the object list's for a type;
- people: YOLOv8-pose through image_recognition_pose_estimation; the shirt colour by people_recognition_2d's shirt
  region (the face region moved down) and the colour extractor; gesture and pose by people_recognition_3d's tag rules
  on the 2D keypoints. That last one is an approximation: on the robot the rules compare joints in metres from the
  depth image; here the thresholds are scaled to pixels by the shoulder width (taken as 0.4 m). The real comparison is
  on the robot (both asked about the same frame, P4d);
- garment: no network gives it.

The networks (torch, ultralytics, scikit-learn) are imported here only, so action_server does not depend on them;
ultralytics may not install packages by itself (YOLO_AUTOINSTALL=false). Runs on the CPU.
"""

import argparse
import json
import os
import sys
from collections import defaultdict

# ultralytics reads this when it is imported: it must not change the Python environment
os.environ["YOLO_AUTOINSTALL"] = "false"

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import cv2  # noqa: E402
import yaml  # noqa: E402

import vlm_photo_test as photo_test  # noqa: E402

YOLO_MODEL = "~/ros/noetic/system/build/yolo_onnx_ros/resources/yolo26m/yolo26m.onnx"
POSE_MODEL = "~/MEGA/data/impuls/models/image_recognition_yolo/yolov8n-pose.pt"
#: ED's confidence for YOLO (hero_bringup world_model_plugin_rgbd.yaml)
YOLO_CONFIDENCE = 0.4
#: The width between the shoulders the 3D thresholds are scaled by, in metres
SHOULDER_WIDTH = 0.4
#: people_recognition_3d's thresholds (config/config.yaml), in metres
THRESHOLDS = {"waving": 0.2, "hor": 0.4, "vert": 0.7}


class Networks(object):
    """The robot's networks for objects and people, loaded once"""

    def __init__(self, yolo_model, pose_model, knowledge):
        from people_recognition_2d.people_recognizer_2d import PeopleRecognizer2D
        from people_recognition_3d import people_recognizer_3d
        from image_recognition_color_extractor.color_extractor import ColorExtractor
        from image_recognition_pose_estimation.yolo_pose_wrapper import YoloPoseWrapper
        from robocup_knowledge import detector_labels
        from ultralytics import YOLO

        self._yolo = YOLO(os.path.expanduser(yolo_model), task="detect")
        self._pose = YoloPoseWrapper(os.path.expanduser(pose_model), device="cpu")
        self._colors = ColorExtractor(3, 10)  # the colour extractor node's defaults
        self._people_2d = PeopleRecognizer2D
        self._people_3d = people_recognizer_3d
        self._labels = detector_labels
        self._label_map = detector_labels.build_label_map(knowledge)
        self._knowledge = knowledge

    def objects(self, image):
        """
        YOLO's objects as ED keeps them: labels that mean "drop" (people, furniture) are left out.

        :return: [{"kind": "object", "label", "confidence", "box", "type", "category"}]; type and category from the
            label map (None when the label does not tell)
        """
        result = self._yolo.predict(image, conf=YOLO_CONFIDENCE, verbose=False, device="cpu", imgsz=640)[0]
        found = []
        for box, cls, confidence in zip(result.boxes.xyxy.tolist(), result.boxes.cls.tolist(),
                                        result.boxes.conf.tolist()):  # fmt: skip
            label = result.names[int(cls)]
            target = self._labels.lookup(self._label_map, label)
            if target is not None and target.kind == self._labels.DROP:
                continue
            object_type = target.name if target is not None and target.kind == self._labels.OBJECT else None
            category = target.name if target is not None and target.kind == self._labels.CATEGORY else None
            if object_type:
                category = self._knowledge.get_object_category(object_type)
            found.append({"kind": "object", "label": label, "confidence": round(confidence, 2),
                          "box": [int(round(v)) for v in box], "type": object_type, "category": category})  # fmt: skip
        return found

    def people(self, image):
        """
        The people of the pose network, with what people_recognition makes of them.

        :return: [{"kind": "person", "label": "person", "box" (around the keypoints), "colors" (the shirt's, dominant
            first), "tags", "gesture", "pose"}]
        """
        recognitions, _ = self._pose.detect_poses(image)
        groups = defaultdict(list)
        for recognition in recognitions:
            groups[recognition.group_id].append(recognition)
        faces = dict(zip(*reversed(self._people_2d._get_face_rois_ids_pose_estimation(recognitions))))
        found = []
        for group_id, parts in groups.items():
            xs, ys = [p.roi.x_offset for p in parts], [p.roi.y_offset for p in parts]
            person = {"kind": "person", "label": "person", "confidence": None,
                      "box": [min(xs), min(ys), max(xs) + 1, max(ys) + 1], "colors": []}  # fmt: skip
            if group_id in faces:
                shirt = self._people_2d._shirt_roi_from_face_roi(faces[group_id], image.shape)
                patch = image[
                    shirt.y_offset : shirt.y_offset + shirt.height, shirt.x_offset : shirt.x_offset + shirt.width
                ]
                if patch.size:
                    # (colour, percentage) pairs, dominant first; the descriptions write grey as gray
                    person["colors"] = ["gray" if c == "grey" else c for c, _ in self._colors.recognize(patch)]
            person["tags"], person["pose"] = self._tags(parts)
            person["gesture"] = gesture_of(person["tags"])
            found.append(person)
        return found

    def _tags(self, parts):
        """people_recognition_3d's tags and posture for 2D keypoints, its thresholds scaled to pixels"""
        from geometry_msgs.msg import Point

        joints = {}
        for part in parts:
            label = part.categorical_distribution.probabilities[0].label
            point = Point(x=float(part.roi.x_offset), y=float(part.roi.y_offset), z=0.0)
            joints[label] = self._people_3d.Joint(part.group_id, label, part.categorical_distribution.probabilities[0]
                                                  .probability, point)  # fmt: skip
        if "LShoulder" not in joints or "RShoulder" not in joints:
            return [], ""
        pixels_per_metre = abs(joints["LShoulder"].point.x - joints["RShoulder"].point.x) / SHOULDER_WIDTH
        rules = self._people_3d.PeopleRecognizer3D.__new__(self._people_3d.PeopleRecognizer3D)
        rules._heuristic = "shoulder"
        rules._waving_threshold = THRESHOLDS["waving"] * pixels_per_metre
        rules._hor_threshold = THRESHOLDS["hor"] * pixels_per_metre
        rules._vert_threshold = THRESHOLDS["vert"] * pixels_per_metre
        skeleton = self._people_3d.Skeleton(joints)
        tags = self._people_3d.PeopleRecognizer3D.get_person_tags(rules, skeleton)
        return tags, self._people_3d.posture_from_tags(tags, skeleton)


def gesture_of(tags):
    """
    The gesture people_recognition's tags say, as describe would answer it (it cannot tell waving from a raised arm).

    Example: gesture_of(["LWaving", "RNotHolding"]) -> "waving"; gesture_of(["PointingRight"]) -> "pointing_right";
             gesture_of([]) -> "none"
    """
    tags = set(tags)
    if tags & {"LWaving", "RWaving"}:
        return "waving"
    if "PointingLeft" in tags:
        return "pointing_left"
    if "PointingRight" in tags:
        return "pointing_right"
    return "none"


def best_match(subject, detections):
    """The detection of the subject's kind that overlaps its box most, if enough (vlm_photo_test.MATCHING_IOU)"""
    best = None
    for detection in detections:
        if detection["kind"] == subject["kind"]:
            overlap = photo_test.iou(subject["box"], detection["box"])
            if overlap >= photo_test.MATCHING_IOU and (best is None or overlap > best[0]):
                best = (overlap, detection)
    return best[1] if best else None


def network_answers(subject, detection, knowledge):
    """
    What the networks answer for the attributes of a subject, as describe's values (UNKNOWN where they do not tell).

    :return: dict attribute -> value; None when the networks missed the subject
    """
    if detection is None:
        return None
    unknown = "unknown"
    if subject["kind"] == "person":
        return {"gesture": detection.get("gesture") or unknown, "pose": detection.get("pose") or unknown,
                "clothing_color": (detection.get("colors") or [unknown])[0], "garment": unknown}  # fmt: skip
    color = knowledge.get_object_color(detection["type"]) if detection.get("type") else None
    return {"type": detection.get("type") or unknown, "category": detection.get("category") or unknown,
            "color": color or unknown}  # fmt: skip


def compare(expected, detections, knowledge, vlm_run=None, vlm_view="crop", out=sys.stdout):
    """Per attribute: the networks' and the VLM's correct / wrong / declined / missed, on the expected boxes"""
    counts = defaultdict(lambda: defaultdict(int))
    for photo, entry in expected["photos"].items():
        for subject in entry.get("subjects") or []:
            if not subject.get("describe") or subject["kind"] not in photo_test.DESCRIBE_SUBJECT:
                continue
            answers = network_answers(subject, best_match(subject, detections.get(photo, [])), knowledge)
            for name, accepted in subject["describe"].items():
                outcome = "missed" if answers is None else photo_test.judge_value(answers[name], accepted)
                counts[("networks", name)][outcome] += 1
    if vlm_run:
        for r in vlm_run["results"]:
            if r["task"] == "describe" and r["boxes"] == "expected" and r["view"] == vlm_view:
                for name in r["accepted"]:
                    outcome = "failed" if r.get("failure") else r["correct"][name]
                    counts[("vlm", name)][outcome] += 1
    sources = ["networks"] + (["vlm"] if vlm_run else [])
    out.write(
        "{:15s} {}\n".format(
            "attribute",
            "  ".join(
                "{:>36s}".format(s if s == "networks" else "VLM {} ({})".format(vlm_run["label"], vlm_view))
                for s in sources
            ),
        )
    )
    out.write(
        "{:15s} {}\n".format("", "  ".join("{:>36s}".format("right wrong declined missed  acc") for _ in sources))
    )
    for name in sorted({k[1] for k in counts}):
        cells = []
        for source in sources:
            c = counts[(source, name)]
            acc = photo_test.accuracy(c)
            cells.append(
                "{:>36s}".format(
                    "{:5d} {:5d} {:8d} {:6d} {:5s}".format(
                        c["correct"],
                        c["wrong"],
                        c["declined"],
                        c["missed"],
                        "{:.2f}".format(acc) if acc is not None else "-",
                    )
                )
            )
        out.write("{:15s} {}\n".format(name, "  ".join(cells)))
    return counts


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--folder", default=photo_test.PHOTOS)
    parser.add_argument("--detect", action="store_true", help="run the networks and write detections.json")
    parser.add_argument("--yolo", default=YOLO_MODEL)
    parser.add_argument("--pose", default=POSE_MODEL)
    parser.add_argument("--vlm", help="a JSON run of vlm_photo_test.py to compare with")
    parser.add_argument("--vlm-view", default="crop", choices=photo_test.SUBJECT_VIEWS)
    args = parser.parse_args()

    with open(os.path.join(args.folder, photo_test.EXPECTED_FILE)) as f:
        expected = yaml.safe_load(f)
    os.environ["ROBOT_ENV"] = expected.get("environment", "impuls")
    from robocup_knowledge import load_knowledge

    knowledge = load_knowledge("common")
    detections_file = os.path.join(args.folder, photo_test.DETECTIONS_FILE)
    if args.detect:
        networks = Networks(args.yolo, args.pose, knowledge)
        detections = {}
        for photo in expected["photos"]:
            image, _ = photo_test.scale_to_robot(cv2.imread(os.path.join(args.folder, photo)))
            detections[photo] = networks.objects(image) + networks.people(image)
            print("{}: {}".format(photo, ", ".join(
                "{} {}".format(d["label"], d.get("type") or d.get("category") or d.get("gesture") or "") for d in
                detections[photo]) or "nothing"))  # fmt: skip
        with open(detections_file, "w") as f:
            json.dump(detections, f, indent=1)
        print("Written to {}".format(detections_file))
    with open(detections_file) as f:
        detections = json.load(f)
    vlm_run = None
    if args.vlm:
        with open(args.vlm) as f:
            vlm_run = json.load(f)
    compare(expected, detections, knowledge, vlm_run, args.vlm_view)
    return 0


if __name__ == "__main__":
    sys.exit(main())
