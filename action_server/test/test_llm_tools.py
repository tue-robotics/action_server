"""The manual model tools of scripts/ (the measurement, the evaluations), without a model, a robot or the photos"""

import glob
import importlib.util
import os
import subprocess
import sys
import tempfile
import unittest
from types import SimpleNamespace

from llm_client import Completion
from robot_skills.test_tools.mock_vlm_config import CHECK_INSTRUCTIONS, DESCRIBE_INSTRUCTIONS, mock_vlm_config


SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts")
MEASURE = os.path.join(SCRIPTS, "llm_measure.py")


class TestToolsStart(unittest.TestCase):
    def test_every_tool_shows_its_help(self):
        """Regression: vlm_compare_networks.py stopped at its start after a name it used moved to robot_skills.vlm"""
        tools = [path for path in sorted(glob.glob(os.path.join(SCRIPTS, "*.py"))) if not path.endswith("main.py")]
        self.assertGreaterEqual(len(tools), 5)
        for path in tools:
            run = subprocess.run([sys.executable, path, "--help"], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                 timeout=60)  # fmt: skip
            self.assertEqual(0, run.returncode, "{}: {}".format(os.path.basename(path), run.stderr.decode()[-500:]))


def load_measure_script():
    spec = importlib.util.spec_from_file_location("llm_measure", MEASURE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeJob(object):
    def __init__(self, name, answer="{}"):
        self.name = name
        self.answer = answer
        self.requests = []

    def describe(self):
        return "fake " + self.name

    def generate(self, system_prompt, messages, schema, schema_name="answer", images=None, timeout=None):
        self.requests.append((system_prompt, messages[-1]["content"], schema_name, bool(images)))
        return Completion(self.answer, 0.1)


class TestMeasure(unittest.TestCase):
    def test_each_measurement_goes_to_its_own_job(self):
        measure = load_measure_script()
        jobs = {"planner": FakeJob("planner"), "vlm": FakeJob("vlm", '{"seen": "a red can", "answer": "yes"}')}
        measure.for_job = jobs.get
        measure.load_instructions = lambda: "instructions"
        measure.load_vocabulary = lambda: None
        measure.LLMPlanner = lambda job, vocabulary, text: SimpleNamespace(system_prompt="planner prompt", schema={})
        measure.describe_request = lambda command: command
        measure.load_knowledge = lambda name: SimpleNamespace(object_names=["coke"], object_categories=["drink"])
        measure.load_vlm_config = mock_vlm_config

        args = SimpleNamespace(command="go to the kitchen", image=None, question="is the door open?", box=None)
        requests = measure.requests_of(["planner", "check", "describe"], args)
        completions = {name: send() for name, (_, send) in requests.items()}

        self.assertEqual([("planner prompt", "go to the kitchen", "plan", False)], jobs["planner"].requests)
        # check and describe are robot_skills.vlm's tools on the vlm job, with the drawn image and the robot's prompts

        (check_prompt, check_text, check_schema, check_image), (describe_prompt, describe_text, describe_schema,
                                                                describe_image) = jobs["vlm"].requests  # fmt: skip
        self.assertEqual((CHECK_INSTRUCTIONS, "check", True), (check_prompt, check_schema, check_image))
        self.assertTrue(check_text.endswith("Question: is the door open?"))
        self.assertEqual((DESCRIBE_INSTRUCTIONS, "description", True),
                         (describe_prompt, describe_schema, describe_image))  # fmt: skip
        self.assertIn("- type (which object of the list it is): coke", describe_text)
        self.assertEqual({0.1}, {c.latency for c in completions.values()})


PHOTO_EVAL = os.path.join(SCRIPTS, "vlm_photo_eval.py")


def load_photo_eval_script():
    spec = importlib.util.spec_from_file_location("vlm_photo_eval", PHOTO_EVAL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class TestVlmPhotoEval(unittest.TestCase):
    """The scoring of vlm_photo_eval.py (LLM_PLANNING_DISCUSSION.md 37m), without a model or the private photos"""

    EXPECTED = {"photos": {
        "table/a.jpeg": {
            "subjects": [
                {"subject": "the object", "kind": "object", "box": [148, 350, 186, 412],
                 "describe": {"type": ["coke"], "color": ["red"]},
                 "checks": [{"question": "is the can red?", "expected": True},
                            {"question": "is the can open?", "expected": None}]},
                {"subject": "the cabinet", "kind": "furniture", "box": [0, 0, 100, 100],
                 "checks": [{"question": "is the cabinet open?", "expected": False}]},
            ],
            "checks": [{"question": "is there a banana?", "expected": False}],
        },
        "person/b.jpeg": {"subjects": [], "checks": [{"question": "is there a person?", "expected": True}]},
    }}  # fmt: skip

    @classmethod
    def setUpClass(cls):
        cls.script = load_photo_eval_script()

    def args(self, **values):
        defaults = {"photos": None, "views": ["crop", "marked"], "boxes": ["expected"]}
        return SimpleNamespace(**dict(defaults, **values))

    def test_photos_are_scaled_to_the_robot_camera_never_up(self):
        import numpy as np

        scaled, factor = self.script.scale_to_robot(np.zeros((2048, 1536, 3), np.uint8))
        self.assertEqual(((640, 480), 0.3125), (scaled.shape[:2], factor))
        small, factor = self.script.scale_to_robot(np.zeros((300, 400, 3), np.uint8))
        self.assertEqual(((300, 400), 1.0), (small.shape[:2], factor))

    def test_every_request_is_planned_once_per_view_and_unknown_truths_are_skipped(self):
        requests = self.script.plan_requests(self.EXPECTED, self.args(), {})
        kinds = sorted((r["photo"], r["task"], r["view"], r.get("question")) for r in requests)
        self.assertEqual(sorted([
            ("table/a.jpeg", "describe", "crop", None), ("table/a.jpeg", "describe", "marked", None),
            ("table/a.jpeg", "check", "crop", "is the can red?"),
            ("table/a.jpeg", "check", "marked", "is the can red?"),
            ("table/a.jpeg", "check", "crop", "is the cabinet open?"),
            ("table/a.jpeg", "check", "marked", "is the cabinet open?"),
            ("table/a.jpeg", "check", "whole", "is there a banana?"),
            ("person/b.jpeg", "check", "whole", "is there a person?"),
        ]), kinds)  # fmt: skip
        only_people = self.script.plan_requests(self.EXPECTED, self.args(photos=["person"]), {})
        self.assertEqual(["person/b.jpeg"], [r["photo"] for r in only_people])

    def test_detector_boxes_as_the_robot_sees(self):
        detections = [{"kind": "object", "label": "bottle", "confidence": 0.9, "box": [248, 300, 285, 412]},
                      {"kind": "object", "label": "cup", "confidence": 0.4, "box": [150, 352, 186, 410]}]  # fmt: skip
        coke, cabinet = self.EXPECTED["photos"]["table/a.jpeg"]["subjects"]
        self.assertEqual(([150, 352, 186, 410], "cup"), self.script.detector_box(coke, detections))
        self.assertIsNone(self.script.detector_box(coke, detections[:1]))  # missed by the detector
        self.assertEqual(([0, 0, 100, 100], "map"), self.script.detector_box(cabinet, []))  # furniture: the map's box
        self.assertAlmostEqual(1 / 3.0, self.script.iou([0, 0, 10, 10], [5, 0, 15, 10]))

    def test_judging_and_scores(self):
        s = self.script
        self.assertEqual(["correct", "wrong", "declined"],
                         [s.judge_value(v, ["blue", "black"]) for v in ("black", "red", "unknown")])  # fmt: skip
        self.assertEqual(["correct", "wrong", "declined", "correct"],
                         [s.judge_check(a, e) for a, e in (("yes", True), ("yes", False), ("unknown", False),
                                                           ("no", False))])  # fmt: skip
        results = [
            {"boxes": "expected", "view": "crop", "task": "check", "expected": True, "correct": "correct"},
            {"boxes": "expected", "view": "crop", "task": "check", "expected": False, "correct": "wrong"},
            {"boxes": "expected", "view": "crop", "task": "check", "expected": False, "correct": "correct"},
            {"boxes": "detector", "view": "crop", "task": "check", "expected": True, "missed": True},
            {"boxes": "expected", "view": "crop", "task": "describe", "accepted": {"type": ["coke"], "color": ["red"]},
             "correct": {"type": "correct", "color": "declined"}},
            {"boxes": "expected", "view": "crop", "task": "describe", "accepted": {"type": ["coke"]},
             "failure": "VlmAnswerError: no JSON"},
        ]  # fmt: skip
        scores = s.scores(results)
        # a model that always says yes would get 0.5: the yes and the no questions count equally
        self.assertAlmostEqual((1.0 + 0.5) / 2, s.balanced(scores["check"][("expected", "crop")]))
        self.assertEqual(1, scores["check"][("detector", "crop")]["missed"])
        describe = scores["describe"][("expected", "crop")]
        self.assertEqual((1, 1, 1), (describe["correct"], describe["declined"], describe["failed"]))
        self.assertAlmostEqual(1 / 3.0, s.accuracy(describe))

    def test_earlier_runs_are_judged_by_the_expected_answers_as_they_are_now(self):
        s = self.script
        ran = [
            {"photo": "table/a.jpeg", "subject": 0, "task": "check", "question": "is the can red?", "expected": False,
             "answer": ["yes", "red"], "correct": "wrong", "boxes": "expected", "view": "crop"},
            {"photo": "table/a.jpeg", "subject": None, "task": "check", "question": "is there a banana?",
             "expected": True, "answer": ["no", ""], "correct": "wrong", "boxes": "none", "view": "whole"},
            {"photo": "table/a.jpeg", "subject": 0, "task": "check", "question": "is the can open?",
             "expected": True, "answer": ["no", ""], "correct": "wrong", "boxes": "expected", "view": "crop"},
            {"photo": "table/a.jpeg", "subject": 0, "task": "describe", "accepted": {"type": ["water"]},
             "answer": {"type": ["coke", ""], "color": ["red", ""]}, "correct": {"type": "wrong"},
             "boxes": "expected", "view": "crop"},
            {"photo": "gone/c.jpeg", "subject": None, "task": "check", "question": "x", "expected": True},
        ]  # fmt: skip
        judged = s.rejudge(ran, self.EXPECTED)
        # corrected expectations decide; a question now expected null (is the can open?) and a removed photo drop out
        self.assertEqual(["correct", "correct", {"type": "correct", "color": "correct"}],
                         [r["correct"] for r in judged])  # fmt: skip
        self.assertEqual("wrong", ran[0]["correct"])  # the run itself is not changed

    PERSON = {"photos": {"person/c.jpeg": {"subjects": [
        {"subject": "the person", "kind": "person", "box": [10, 10, 100, 300],
         "describe": {"pose": ["sitting"], "gesture": ["waving", "raising_left_arm"]}}]}}}  # fmt: skip
    QUESTIONS = {"pose": "Is the person {{value}}?", "gesture": "Is the person {{value}}?"}

    def test_every_person_is_asked_the_robots_questions_for_every_value(self):
        # 37w: what the robot asks, in its own view; yes where the labels accept the value
        requests = self.script.plan_requests(self.PERSON, self.args(views=["crop"]), {}, self.QUESTIONS)
        asked = {(r["attribute"], r["value"]): (r["question"], r["expected"], r["view"])
                 for r in requests if r["task"] == "person_check"}  # fmt: skip
        self.assertEqual(3 + 5, len(asked))  # every pose and every gesture of PERSON_ATTRIBUTES
        self.assertEqual(("Is the person raising their left arm?", True, "robot"), asked[("gesture", "raising_left_arm")])
        self.assertEqual(("Is the person standing?", False, "robot"), asked[("pose", "standing")])
        self.assertEqual([], [r for r in self.script.plan_requests(self.PERSON, self.args(views=["crop"]), {})
                              if r["task"] == "person_check"])  # without the robot's questions: none

    def test_the_robots_questions_are_scored_per_attribute_and_judged_again(self):
        s = self.script
        ran = [{"photo": "person/c.jpeg", "subject": 0, "task": "person_check", "attribute": "pose", "value": v,
                "question": "Is the person {}?".format(v), "expected": None, "answer": [a, ""], "boxes": "expected",
                "view": "robot"} for v, a in (("sitting", "yes"), ("standing", "yes"), ("lying", "no"))]  # fmt: skip
        judged = s.rejudge(ran, self.PERSON)
        self.assertEqual([True, False, False], [r["expected"] for r in judged])
        scores = s.scores(judged)
        self.assertAlmostEqual((1.0 + 0.5) / 2, s.balanced(scores["person_check"][("expected", "pose")]))
        self.assertAlmostEqual((1.0 + 0.5) / 2, s.balanced(scores["check"][("expected", "robot")]))

    def test_an_attribute_added_to_the_expected_answers_after_a_run_is_left_out(self):
        """Regression (review D10): an attribute the run did not ask about raised KeyError in --report"""
        ran = [{"photo": "table/a.jpeg", "subject": 0, "task": "describe", "answer": {"type": ["coke", ""]},
                "boxes": "expected", "view": "crop"}]  # fmt: skip
        judged = self.script.rejudge(ran, self.EXPECTED)  # the file now also accepts a colour, not asked then
        self.assertEqual([{"type": "correct"}], [r["correct"] for r in judged])
        self.assertEqual(1, self.script.scores(judged)["describe"][("expected", "crop")]["correct"])

    def send_check(self, check, full_size=False, box=(148, 350, 186, 412), photo="table/a.jpeg"):
        """send() of one check of the can in a 2048 x 1536 photo, with check standing in for vlm.check"""
        import cv2
        import numpy as np
        from unittest import mock

        request = {"photo": photo, "boxes": "expected", "subject": 0, "kind": "object", "name": "the object",
                   "box": list(box) if box else None, "label": None, "task": "check", "view": "crop",
                   "question": "is the can red?", "expected": True}  # fmt: skip
        with tempfile.TemporaryDirectory() as folder:
            os.makedirs(os.path.join(folder, "table"))
            cv2.imwrite(os.path.join(folder, "table", "a.jpeg"), np.zeros((1536, 2048, 3), np.uint8))
            with mock.patch.object(self.script.vlm, "check", side_effect=check) as fake:
                result = self.script.send(None, None, request, self.script.Photos(folder, full_size), None)
        return result, fake

    def test_full_size_photos_get_the_box_scaled_to_their_size(self):
        """The expected boxes are at the robot camera's size (640 x 480); a full-size photo (2048 x 1536) is 3.2 times
        larger, and so is the box the model is shown"""
        from llm_client import Completion

        answer = lambda job, config, image, question, subject, region, view: SimpleNamespace(  # noqa: E731
            answer="yes", seen="a red can", completion=Completion("{}", 0.5))
        for full_size, shape, box in [(False, (480, 640), (148, 350, 38, 62)),
                                      (True, (1536, 2048), (474, 1120, 121, 198))]:  # fmt: skip
            result, fake = self.send_check(answer, full_size)
            _, _, image, _, _, region, _ = fake.call_args[0]
            self.assertEqual(shape, image.shape[:2])
            self.assertEqual(box, (region.x_offset, region.y_offset, region.width, region.height))
            self.assertEqual(("correct", ["yes", "a red can"]), (result["correct"], result["answer"]))

    def test_a_subject_the_detectors_missed_is_not_asked(self):
        result, fake = self.send_check(None, box=None)
        self.assertTrue(result["missed"])
        fake.assert_not_called()

    def test_any_error_of_a_request_is_its_failure_and_the_run_goes_on(self):
        """Regression (review D10): only the model's own errors were caught; any other ended the run unwritten"""

        def broken(*args):
            raise RuntimeError("cv2 cannot encode")

        self.assertEqual("RuntimeError: cv2 cannot encode", self.send_check(broken)[0]["failure"])
        unreadable, fake = self.send_check(broken, photo="table/gone.jpeg")
        self.assertTrue(unreadable["failure"].startswith("IOError: Cannot read the photo") or
                        unreadable["failure"].startswith("OSError: Cannot read the photo"))  # fmt: skip
        fake.assert_not_called()

    def test_report_shows_each_view_in_its_own_column(self):
        """A view's score is under that view's heading, in separate tables for describe and check (regression: one
        table with two numbers under each heading was read one column off)"""
        import io
        import json
        import tempfile

        ran = [
            {"photo": "table/a.jpeg", "subject": 0, "task": "describe", "answer": {"type": ["coke", ""]},
             "boxes": "expected", "view": view, "measured": {"latency": 2.0}}
            for view in ("crop", "marked")
        ] + [
            {"photo": "table/a.jpeg", "subject": 0, "task": "check", "question": "is the can red?",
             "answer": [answer, ""], "boxes": "expected", "view": view, "measured": {"latency": 1.0}}
            for view, answer in (("crop", "yes"), ("marked", "no"))
        ]  # fmt: skip
        expected = {"photos": {"table/a.jpeg": dict(self.EXPECTED["photos"]["table/a.jpeg"], checks=[])}}
        expected["photos"]["table/a.jpeg"]["subjects"] = [
            dict(self.EXPECTED["photos"]["table/a.jpeg"]["subjects"][0], describe={"type": ["coke"]})
        ]
        with tempfile.NamedTemporaryFile("w", suffix=".json") as f:
            json.dump({"label": "model-x", "results": ran}, f)
            f.flush()
            out = io.StringIO()
            self.script.report([f.name], expected, out)
        describe, check = out.getvalue().split("\n\n")
        headings = describe.splitlines()[1].split()
        self.assertEqual(["expected/crop", "expected/marked", "median"], headings)
        self.assertEqual(["model-x", "1.00", "1.00", "2.00s"], describe.splitlines()[2].split())
        self.assertEqual(["expected/crop", "expected/marked", "none/whole", "median"], check.splitlines()[1].split())
        # is the can red: yes in the crop (right), no in the marked view (wrong); no whole-photo checks
        self.assertEqual(["model-x", "1.00", "0.00", "-", "1.00s"], check.splitlines()[2].split())


if __name__ == "__main__":
    unittest.main()
