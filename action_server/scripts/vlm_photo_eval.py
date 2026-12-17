#!/usr/bin/env python
"""
Score the VLM tools (robot_skills.vlm: describe and check) on photos with known answers, the way the robot asks them:
every photo scaled to the robot camera's resolution, every subject shown in every view (LLM_PLANNING_DISCUSSION.md 37m).
Every person is also asked the robot's own questions (37w: vlm_person_questions.md of its bringup, one per attribute
value, in the view the robot asks them): "person_check", scored per attribute.

    vlm_photo_eval.py                                every photo and view, boxes from the expected answers
    vlm_photo_eval.py --label qwen3.5-4b --output qwen3.5-4b.json
    LLM_PROFILE=cloud vlm_photo_eval.py --label claude-sonnet --output claude.json
    vlm_photo_eval.py --boxes expected detector      also as the robot sees today (detections.json, written by
                                                     vlm_compare_networks.py): a subject its detectors miss is missed
    vlm_photo_eval.py --views crop --photos person   one view, only the photos whose path contains "person"
    vlm_photo_eval.py --full-size                    the photos at their own size (a reference: the robot has 640)
    vlm_photo_eval.py --report a.json b.json         the scores of earlier runs side by side

The photos and their expected answers (expected_vlm_answers.yaml: subjects with their boxes, the accepted values of
each attribute, yes-or-no questions with their answer) are private and stay out of git (default folder
~/data/vlm_eval). The model is llm_client's vlm job (LLM_PROFILE=cloud for Claude through Claude Code); the prompts
and picture settings are the robot's (its bringup's parameters/llm/vlm*, robot_skills.vlm.load_vlm_config), so a change
there is measured here.
Scores: describe per attribute (correct, wrong, declined = unknown), check as balanced accuracy (the mean of the yes
and the no questions answered right: a model that always says yes scores 0.5), and the latency and tokens of every
request, for us (not for the paper; the robot's numbers come from HERO2). Not a CI test: it needs a model and the
photos. Exit code 1 when a request failed.
"""

import argparse
import json
import os
import statistics
import sys
import threading
from collections import OrderedDict, defaultdict
from concurrent.futures import ThreadPoolExecutor

# Use the code of the checkout this script is in, also when that is a git worktree; llm_measure is next to this script
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import cv2  # noqa: E402
import yaml  # noqa: E402

from llm_client import BackendError, SettingsError, for_job  # noqa: E402
from robot_skills import vlm  # noqa: E402
from robot_smach_states.util.attribute_sources import person_check_question  # noqa: E402
from robot_smach_states.util.entity_descriptions import (  # noqa: E402
    OBJECT_ATTRIBUTE_MEANINGS,
    PERSON_ATTRIBUTE_MEANINGS,
    PERSON_ATTRIBUTES,
    object_attributes_to_describe,
    person_attributes_to_describe,
)

from llm_measure import record, summary  # noqa: E402

PHOTOS = os.path.expanduser("~/data/vlm_eval")
EXPECTED_FILE = "expected_vlm_answers.yaml"
DETECTIONS_FILE = "detections.json"
#: The robot camera's longest side (HERO's head camera: 640 x 480)
ROBOT_LONG_SIDE = 640
#: The kinds of subject describe is asked about (furniture is only checked); each named as the robot names it (vlm.yaml
#: subjects: never by what it is, which would give the answer away)
DESCRIBED_KINDS = ("person", "object")
#: A detector's box is that of a subject when it overlaps it this much (intersection over union)
MATCHING_IOU = 0.5


def scale_to_robot(image, long_side=ROBOT_LONG_SIDE):
    """
    A photo scaled (down) to the robot camera's longest side, as the robot would see the scene.

    Example: a 1536 x 2048 photo -> 480 x 640

    :return: (the scaled image, the factor it was scaled by)
    """
    factor = float(long_side) / max(image.shape[:2])
    if factor >= 1.0:
        return image, 1.0
    size = (int(round(image.shape[1] * factor)), int(round(image.shape[0] * factor)))
    return cv2.resize(image, size, interpolation=cv2.INTER_AREA), factor


def iou(a, b):
    """
    How much two boxes [x_min, y_min, x_max, y_max] overlap: the intersection's area over the union's.

    Example: iou([0, 0, 10, 10], [5, 0, 15, 10]) -> 0.333...
    """
    width = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - intersection
    return float(intersection) / union if union > 0 else 0.0


def best_detection(subject, detections):
    """
    The detection of the subject's kind that overlaps its box most, when it overlaps enough (MATCHING_IOU).

    Example: best_detection({"kind": "object", "box": [148, 350, 186, 412]}, [{"kind": "object", "label": "cup",
             "box": [150, 352, 186, 410]}]) -> {"kind": "object", "label": "cup", "box": [150, 352, 186, 410]}

    :param subject: a subject of the expected answers
    :param detections: the photo's detections, [{"kind", "label", "confidence", "box"}]
    :return: the detection, or None when none overlaps it enough
    """
    best = None
    for detection in detections:
        if detection["kind"] != subject["kind"]:
            continue
        overlap = iou(subject["box"], detection["box"])
        if overlap >= MATCHING_IOU and (best is None or overlap > best[0]):
            best = (overlap, detection)
    return best[1] if best else None


def detector_box(subject, detections):
    """
    The box the robot's detectors give a subject: its best detection (a person's from the pose network, an object's
    from YOLO); furniture keeps its expected box, which on the robot comes from the map.

    Example: detector_box({"kind": "object", "box": [148, 350, 186, 412]}, [{"kind": "object", "label": "bottle",
             "box": [248, 300, 285, 412]}]) -> None (the detector missed it)

    :return: (box, the detection's label), or None when the detectors missed it
    """
    if subject["kind"] == "furniture":
        return subject["box"], "map"
    detection = best_detection(subject, detections)
    return (detection["box"], detection["label"]) if detection else None


def describe_request(kind, knowledge):
    """
    What describe asks about a subject of this kind: (attributes, meanings); None for furniture (nothing to describe).

    Example: describe_request("person", knowledge) -> ({"gesture": (..., "none"), "pose": ..., ...},
                                                        PERSON_ATTRIBUTE_MEANINGS)
    """
    if kind == "person":
        return person_attributes_to_describe(), PERSON_ATTRIBUTE_MEANINGS
    if kind == "object":
        return object_attributes_to_describe(knowledge, color=True), OBJECT_ATTRIBUTE_MEANINGS
    return None


#: The view the robot asks its person questions in: check's own default for a subject with a region (vlm.check)
ROBOT_VIEW = "robot"


def robot_person_checks(subject, questions):
    """
    The robot's questions about a person (37w): for each labelled attribute every value of its list, expected yes when
    the labels accept it.

    Example: robot_person_checks({"describe": {"pose": ["sitting"]}}, {"pose": "Is the person {{value}}?"}) ->
        [("pose", "sitting", "Is the person sitting?", True), ("pose", "standing", ..., False), ("pose", "lying", ...)]

    :return: list of (attribute, value, question, expected)
    """
    return [(name, value, person_check_question(questions, name, value), value in accepted)
            for name, accepted in (subject.get("describe") or {}).items() if name in questions
            for value in PERSON_ATTRIBUTES[name]]  # fmt: skip


def plan_requests(expected, args, detections, questions=None):
    """
    Every request of this run, without sending one: per photo, per box source, per subject, describe and its checks in
    every view; the photo's own checks once, on the whole photo.

    :param questions: the robot's person questions (vlm.load_person_questions); None: no person_check
    :return: list of dicts, each one request: photo, boxes ("expected" / "detector"), subject (index), kind, view, task
        ("describe" / "check" / "person_check"), question and expected (checks), accepted (describe), attribute and
        value (person_check), box, label (the detector's)
    """
    requests = []
    for photo, entry in expected["photos"].items():
        if args.photos and not any(word in photo for word in args.photos):
            continue
        for index, subject in enumerate(entry.get("subjects") or []):
            for source in args.boxes:
                found = (
                    (subject["box"], None) if source == "expected" else detector_box(subject, detections.get(photo, []))
                )
                common = {"photo": photo, "boxes": source, "subject": index, "kind": subject["kind"],
                          "name": subject["subject"], "box": found[0] if found else None,
                          "label": found[1] if found else None}  # fmt: skip
                for view in args.views:
                    if subject.get("describe") and subject["kind"] in DESCRIBED_KINDS:
                        requests.append(dict(common, task="describe", view=view, accepted=subject["describe"]))
                    for check in subject.get("checks") or []:
                        if check["expected"] is not None:
                            requests.append(dict(common, task="check", view=view, question=check["question"],
                                                 expected=check["expected"]))  # fmt: skip
                if questions and subject["kind"] == "person":
                    for name, value, question, wanted in robot_person_checks(subject, questions):
                        requests.append(dict(common, task="person_check", view=ROBOT_VIEW, attribute=name, value=value,
                                             question=question, expected=wanted))  # fmt: skip
        for check in entry.get("checks") or []:
            if check["expected"] is not None:
                requests.append({"photo": photo, "boxes": "none", "subject": None, "kind": None, "name": None,
                                 "box": None, "label": None, "task": "check", "view": vlm.WHOLE,
                                 "question": check["question"], "expected": check["expected"]})  # fmt: skip
    return requests


class Photos(object):
    """The photos as the model is shown them, read and scaled once"""

    def __init__(self, folder, full_size):
        self._folder = folder
        self._full_size = full_size
        self._cache = {}
        self._lock = threading.Lock()

    def get(self, photo):
        """:return: (the image, the factor from the expected answers' boxes (robot size) to this image)"""
        with self._lock:
            if photo not in self._cache:
                image = cv2.imread(os.path.join(self._folder, photo))
                if image is None:
                    raise IOError("Cannot read the photo {}".format(photo))
                robot, factor = scale_to_robot(image)
                self._cache[photo] = (image, 1.0 / factor) if self._full_size else (robot, 1.0)
            return self._cache[photo]


def send(job, config, request, photos, knowledge):
    """
    Send one request and score its answer, with the robot's prompts and picture settings (config).

    :return: the request with its result: answer (describe: attribute -> [value, words]; check: [answer, seen]),
        correct (describe: attribute -> "correct" / "wrong" / "declined"; check: the same, one word), the numbers of
        the request (llm_measure.record), or failure (any error, e.g. no model or an unreadable photo: the run goes
        on); a subject its detectors missed is "missed", without a request
    """
    result = dict(request)
    if request["subject"] is not None and request["box"] is None:
        result["missed"] = True
        return result
    try:
        image, factor = photos.get(request["photo"])
        subject_region = vlm.region(*[v * factor for v in request["box"]]) if request["box"] else None
        if request["task"] == "describe":
            attributes, meanings = describe_request(request["kind"], knowledge)
            answer = vlm.describe(job, config, image, attributes, config.subjects[request["kind"]], subject_region,
                                  request["view"], meanings)  # fmt: skip
            result["answer"] = {name: list(a) for name, a in answer.answers.items()}
            result["correct"] = judge_description(result["answer"], request["accepted"])
        else:
            view = None if request["view"] == ROBOT_VIEW else request["view"]  # the robot's: check's default
            answer = vlm.check(job, config, image, request["question"], request["name"], subject_region, view)
            result["answer"] = [answer.answer, answer.seen]
            result["correct"] = judge_check(answer.answer, request["expected"])
        result["measured"] = record(answer.completion)
    except Exception as e:  # any error is this request's failure: the run goes on and is written
        result["failure"] = "{}: {}".format(type(e).__name__, e)
    return result


def judge_value(value, accepted):
    """
    Whether a describe value is right.

    Example: judge_value("blue", ["blue", "black"]) -> "correct"; judge_value("unknown", ["blue"]) -> "declined"
    """
    if value == vlm.UNKNOWN:
        return "declined"
    return "correct" if value in [str(a) for a in accepted] else "wrong"


def judge_description(answers, accepted):
    """
    The attributes of a describe answer judged against the accepted values; an attribute that was not asked (added to
    the expected answers after the run) is left out.

    Example: judge_description({"type": ["coke", ""]}, {"type": ["coke"], "material": ["metal"]}) -> {"type": "correct"}

    :param answers: attribute -> [value, words], as a result keeps them
    :param accepted: attribute -> the accepted values (the expected answers)
    """
    return {name: judge_value(answers[name][0], values) for name, values in accepted.items() if name in answers}


def judge_check(answer, expected):
    """
    Whether a check answer is right; expected is True (yes) or False (no).

    Example: judge_check("no", False) -> "correct"; judge_check("unknown", True) -> "declined"
    """
    if vlm.truth(answer) is None:
        return "declined"
    return "correct" if vlm.truth(answer) == bool(expected) else "wrong"


def scores(results):
    """
    The scores of a run, per box source and view.

    :return: OrderedDict with "describe" ({(boxes, view): {"correct", "wrong", "declined", "missed", "failed"}}),
        "attributes" ({(boxes, view, attribute): {...}}), "check" ({(boxes, view): {"yes": [right, n], "no": [...],
        "declined", "missed", "failed"}}; the robot's person questions under the view "robot"), "person_check"
        ({(boxes, attribute): the same as check})
    """
    describe, attributes = defaultdict(lambda: defaultdict(int)), defaultdict(lambda: defaultdict(int))
    check = defaultdict(lambda: {"yes": [0, 0], "no": [0, 0], "declined": 0, "missed": 0, "failed": 0})
    person_check = defaultdict(lambda: {"yes": [0, 0], "no": [0, 0], "declined": 0, "missed": 0, "failed": 0})
    for r in results:
        key = (r["boxes"], r["view"])
        if r["task"] == "describe":
            unasked = r.get("missed") or r.get("failure")
            for name in r["accepted"] if unasked else r["correct"]:  # answered: the attributes it was asked
                outcome = "missed" if r.get("missed") else "failed" if r.get("failure") else r["correct"][name]
                describe[key][outcome] += 1
                attributes[key + (name,)][outcome] += 1
        else:
            tables = [check[key]] + (
                [person_check[(r["boxes"], r["attribute"])]] if r["task"] == "person_check" else []
            )
            for table in tables:
                if r.get("missed") or r.get("failure"):
                    table["missed" if r.get("missed") else "failed"] += 1
                    continue
                side = table["yes" if r["expected"] else "no"]
                side[1] += 1
                side[0] += r["correct"] == "correct"
                table["declined"] += r["correct"] == "declined"
    return OrderedDict([("describe", describe), ("attributes", attributes), ("check", check),
                        ("person_check", person_check)])  # fmt: skip


def accuracy(counts):
    """Right answers over all asked (declined, missed and failed count as not right)"""
    total = sum(counts.values())
    return float(counts.get("correct", 0)) / total if total else None


def balanced(check):
    """The mean of the share of yes questions and of no questions answered right"""
    shares = [float(right) / n for right, n in (check["yes"], check["no"]) if n]
    return sum(shares) / len(shares) if shares else None


def print_scores(results, out=sys.stdout):
    """The scores of a run as tables"""
    s = scores(results)
    out.write("\ndescribe (per attribute asked)       correct  wrong  declined  missed  failed  accuracy\n")
    for (boxes, view), c in sorted(s["describe"].items()):
        out.write(
            "  {:9s} {:8s} {:15s} {:7d} {:6d} {:9d} {:7d} {:7d}  {:8.2f}\n".format(
                boxes, view, "", c["correct"], c["wrong"], c["declined"], c["missed"], c["failed"], accuracy(c) or 0
            )
        )
    out.write("\n  per attribute: accuracy per view\n")
    names = sorted({k[2] for k in s["attributes"]})
    keys = sorted({k[:2] for k in s["attributes"]})
    out.write("  {:15s} {}\n".format("", " ".join("{:>17s}".format("/".join(k)) for k in keys)))
    for name in names:
        out.write(
            "  {:15s} {}\n".format(
                name, " ".join("{:17.2f}".format(accuracy(s["attributes"][k + (name,)]) or 0) for k in keys)
            )
        )
    out.write("\ncheck (questions)           yes right   no right  declined  missed  failed  balanced\n")
    for (boxes, view), c in sorted(s["check"].items()):
        out.write("  {:9s} {:8s} {:5s} {:4d}/{:<4d} {:5d}/{:<4d} {:8d} {:7d} {:7d}  {:8.2f}\n".format(
            boxes, view, "", c["yes"][0], c["yes"][1], c["no"][0], c["no"][1], c["declined"], c["missed"], c["failed"],
            balanced(c) or 0))  # fmt: skip
    out.write("\nperson_check (the robot's questions) yes right   no right  declined  missed  failed  balanced\n")
    for (boxes, attribute), c in sorted(s["person_check"].items()):
        out.write("  {:9s} {:15s} {:4d}/{:<4d} {:5d}/{:<4d} {:8d} {:7d} {:7d}  {:8.2f}\n".format(
            boxes, attribute, c["yes"][0], c["yes"][1], c["no"][0], c["no"][1], c["declined"], c["missed"],
            c["failed"], balanced(c) or 0))  # fmt: skip
    for task in ("describe", "check", "person_check"):
        measured = [r["measured"] for r in results if r["task"] == task and r.get("measured")]
        out.write("\n{:8s} {}".format(task, summary(measured)))
    out.write("\n")


def rejudge(results, expected):
    """
    The answers of a run judged again against the expected answers as they are now (after a correction), without
    asking the model again: the expected answers file is the one truth for every run.

    A question whose expected answer is now null, or that is no longer in the file, is left out, and so is an
    attribute the run did not ask about; a subject is found by its photo and its index, so a correction keeps the order
    of the subjects.

    Example: a check "is there a bag of chips on the table?" answered "no" and expected yes when it ran, now expected
    null -> left out of the scores

    :param results: the results of a run (send's)
    :param expected: the expected answers (the YAML file, read)
    :return: the results to score, each with accepted / expected and correct as the file says now
    """
    judged = []
    for result in results:
        entry = expected["photos"].get(result["photo"])
        if entry is None:
            continue
        subjects = entry.get("subjects") or []
        if result["subject"] is not None and result["subject"] >= len(subjects):
            continue
        subject = subjects[result["subject"]] if result["subject"] is not None else None
        result = dict(result)
        if result["task"] == "describe":
            if not subject or not subject.get("describe"):
                continue
            result["accepted"] = subject["describe"]
            if result.get("answer"):
                result["correct"] = judge_description(result["answer"], result["accepted"])
        elif result["task"] == "person_check":
            accepted = ((subject or {}).get("describe") or {}).get(result["attribute"])
            if accepted is None:
                continue
            result["expected"] = result["value"] in accepted
            if result.get("answer"):
                result["correct"] = judge_check(result["answer"][0], result["expected"])
        else:
            checks = (subject or entry).get("checks") or []
            now = [c["expected"] for c in checks if c["question"] == result.get("question")]  # a run from before: none
            if not now or now[0] is None:
                continue
            result["expected"] = now[0]
            if result.get("answer"):
                result["correct"] = judge_check(result["answer"][0], result["expected"])
        judged.append(result)
    return judged


def report(files, expected, out=sys.stdout):
    """
    Earlier runs side by side, judged against the expected answers as they are now: describe accuracy and check
    balanced accuracy per box source and view, the checks of whole photos, median latency.
    """
    runs = []
    for path in files:
        with open(path) as f:
            run = json.load(f)
        run["results"] = rejudge(run["results"], expected)
        runs.append(run)
    keys = sorted({(r["boxes"], r["view"]) for run in runs for r in run["results"] if r["boxes"] != "none"})
    header = "{:28s} {}".format("", " ".join("{:>17s}".format("/".join(k)) for k in keys))
    scored = [(run, scores(run["results"])) for run in runs]

    def cell(value):
        return "{:>17s}".format("{:.2f}".format(value) if value is not None else "-")

    out.write("describe: accuracy per box source / view\n{}  {:>9s}\n".format(header, "median"))
    for run, s in scored:
        latencies = [r["measured"]["latency"] for r in run["results"] if r["task"] == "describe" and r.get("measured")]
        out.write("{:28s} {}  {:>8.2f}s\n".format(
            run["label"][:28], " ".join(cell(accuracy(s["describe"][k]) if k in s["describe"] else None) for k in keys),
            statistics.median(latencies) if latencies else 0))  # fmt: skip
    out.write("\ncheck: balanced accuracy per box source / view, and of the whole photo\n")
    out.write("{} {:>17s}  {:>9s}\n".format(header, "none/whole", "median"))
    for run, s in scored:
        latencies = [r["measured"]["latency"] for r in run["results"] if r["task"] == "check" and r.get("measured")]
        out.write("{:28s} {} {}  {:>8.2f}s\n".format(
            run["label"][:28], " ".join(cell(balanced(s["check"][k]) if k in s["check"] else None) for k in keys),
            cell(balanced(s["check"][("none", vlm.WHOLE)]) if ("none", vlm.WHOLE) in s["check"] else None),
            statistics.median(latencies) if latencies else 0))  # fmt: skip


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--folder", default=PHOTOS, help="the photos and {}".format(EXPECTED_FILE))
    parser.add_argument("--photos", nargs="*", help="only the photos whose path contains one of these words")
    parser.add_argument("--views", nargs="+", default=list(vlm.views.SUBJECT_VIEWS), choices=vlm.views.SUBJECT_VIEWS)
    parser.add_argument("--boxes", nargs="+", default=["expected"], choices=["expected", "detector"])
    parser.add_argument("--full-size", action="store_true", help="show the photos at their own size")
    parser.add_argument("--workers", type=int, default=1, help="requests at the same time (HERO's server has 4 slots)")
    parser.add_argument("--label", help="the name of this run (the model), for --report; default the job's model")
    parser.add_argument("--output", help="write every request and answer to this JSON file")
    parser.add_argument("--report", nargs="+", metavar="JSON", help="print the scores of earlier runs; send nothing")
    args = parser.parse_args()

    with open(os.path.join(args.folder, EXPECTED_FILE)) as f:
        expected = yaml.safe_load(f)
    if args.report:
        report(args.report, expected)
        return 0
    detections = {}
    if "detector" in args.boxes:
        with open(os.path.join(args.folder, DETECTIONS_FILE)) as f:
            detections = json.load(f)
    os.environ["ROBOT_ENV"] = expected.get("environment", "impuls")
    from robocup_knowledge import load_knowledge

    knowledge = load_knowledge("common")
    try:
        job, config = for_job("vlm"), vlm.load_vlm_config()  # the robot's model, prompts and settings (the bringup's)
        questions = vlm.load_person_questions(PERSON_ATTRIBUTES)  # the robot's person questions (37w)
    except SettingsError as e:
        print("Cannot start: {}".format(e))
        return 2
    label = args.label or job.describe()
    requests = plan_requests(expected, args, detections, questions)
    print(
        "{}: {} requests, views {}, boxes {}{}".format(
            label, len(requests), ", ".join(args.views), ", ".join(args.boxes), ", full size" if args.full_size else ""
        )
    )
    photos = Photos(args.folder, args.full_size)
    done = [0]

    def run(request):
        result = send(job, config, request, photos, knowledge)
        done[0] += 1
        if done[0] % 25 == 0:
            print("  {} of {}".format(done[0], len(requests)), flush=True)
        return result

    with ThreadPoolExecutor(max_workers=max(1, args.workers)) as pool:
        results = list(pool.map(run, requests))

    print_scores(results)
    failures = [r for r in results if r.get("failure")]
    for r in failures[:10]:
        print("FAILED {} {} {}: {}".format(r["photo"], r["task"], r["view"], r["failure"]))
    if args.output:
        with open(args.output, "w") as f:
            json.dump({"label": label, "job": job.describe(), "full_size": args.full_size, "results": results}, f,
                      indent=1)  # fmt: skip
        print("Written to {}".format(args.output))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
