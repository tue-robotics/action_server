"""The LLM tools around the planner: the measurement script and the log forwarding (end-of-L1 review, 2026-12-02)"""

import importlib.util
import logging
import os
import tempfile
import unittest
from types import SimpleNamespace

from llm_client import Completion

from action_server.llm.planner import _RospyHandler, forward_llm_client_logs

MEASURE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts", "llm_measure.py")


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
        handle, instructions = tempfile.mkstemp()
        os.close(handle)
        self.addCleanup(os.remove, instructions)
        measure.for_job = jobs.get
        measure.read_values = lambda: ({}, None)
        measure.find_knowledge_file = lambda configured: __import__("pathlib").Path(instructions)
        measure.load_vocabulary = lambda: None
        measure.LLMPlanner = lambda job, vocabulary, text: SimpleNamespace(system_prompt="planner prompt", schema={})
        measure.describe_request = lambda command: command
        measure.load_knowledge = lambda name: SimpleNamespace(object_names=["coke"], object_categories=["drink"])

        args = SimpleNamespace(command="go to the kitchen", image=None, statement="the door is open", box=None)
        requests = measure.requests_of(["planner", "check", "describe"], args)
        completions = {name: send() for name, (_, send) in requests.items()}

        self.assertEqual([("planner prompt", "go to the kitchen", "plan", False)], jobs["planner"].requests)
        # check and describe are robot_skills.vlm's tools on the vlm job, with the drawn image
        from robot_skills.vlm import prompts

        (check_prompt, check_text, check_schema, check_image), (describe_prompt, describe_text, describe_schema,
                                                                describe_image) = jobs["vlm"].requests  # fmt: skip
        self.assertEqual((prompts.CHECK_INSTRUCTIONS, "check", True), (check_prompt, check_schema, check_image))
        self.assertTrue(check_text.endswith("Statement: the door is open"))
        self.assertEqual((prompts.DESCRIBE_INSTRUCTIONS, "description", True),
                         (describe_prompt, describe_schema, describe_image))  # fmt: skip
        self.assertIn("- type (which object of the list it is): coke", describe_text)
        self.assertEqual({0.1}, {c.latency for c in completions.values()})


class TestLogForwarding(unittest.TestCase):
    def test_outside_a_node_llm_client_keeps_python_warnings(self):
        logger = logging.getLogger("llm_client")
        forward_llm_client_logs()  # no rospy.init_node in a unit test
        self.assertFalse(any(isinstance(h, _RospyHandler) for h in logger.handlers))
        self.assertTrue(logger.propagate)


PHOTO_TEST = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts", "vlm_photo_test.py")


def load_photo_test_script():
    spec = importlib.util.spec_from_file_location("vlm_photo_test", PHOTO_TEST)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class TestVlmPhotoTest(unittest.TestCase):
    """The scoring of vlm_photo_test.py (LLM_PLANNING_DISCUSSION.md 37m), without a model or the private photos"""

    EXPECTED = {"photos": {
        "table/a.jpeg": {
            "subjects": [
                {"subject": "the object", "kind": "object", "box": [148, 350, 186, 412],
                 "describe": {"type": ["coke"], "color": ["red"]},
                 "checks": [{"statement": "the can is red", "expected": True},
                            {"statement": "the can is open", "expected": None}]},
                {"subject": "the cabinet", "kind": "furniture", "box": [0, 0, 100, 100],
                 "checks": [{"statement": "the cabinet is open", "expected": False}]},
            ],
            "checks": [{"statement": "there is a banana", "expected": False}],
        },
        "person/b.jpeg": {"subjects": [], "checks": [{"statement": "there is a person", "expected": True}]},
    }}  # fmt: skip

    @classmethod
    def setUpClass(cls):
        cls.script = load_photo_test_script()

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
        kinds = sorted((r["photo"], r["task"], r["view"], r.get("statement")) for r in requests)
        self.assertEqual(sorted([
            ("table/a.jpeg", "describe", "crop", None), ("table/a.jpeg", "describe", "marked", None),
            ("table/a.jpeg", "check", "crop", "the can is red"), ("table/a.jpeg", "check", "marked", "the can is red"),
            ("table/a.jpeg", "check", "crop", "the cabinet is open"),
            ("table/a.jpeg", "check", "marked", "the cabinet is open"),
            ("table/a.jpeg", "check", "whole", "there is a banana"),
            ("person/b.jpeg", "check", "whole", "there is a person"),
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
        # a model that always says yes would get 0.5: the yes and the no statements count equally
        self.assertAlmostEqual((1.0 + 0.5) / 2, s.balanced(scores["check"][("expected", "crop")]))
        self.assertEqual(1, scores["check"][("detector", "crop")]["missed"])
        describe = scores["describe"][("expected", "crop")]
        self.assertEqual((1, 1, 1), (describe["correct"], describe["declined"], describe["failed"]))
        self.assertAlmostEqual(1 / 3.0, s.accuracy(describe))

    def test_earlier_runs_are_judged_by_the_expected_answers_as_they_are_now(self):
        s = self.script
        ran = [
            {"photo": "table/a.jpeg", "subject": 0, "task": "check", "statement": "the can is red", "expected": False,
             "answer": ["yes", "red"], "correct": "wrong", "boxes": "expected", "view": "crop"},
            {"photo": "table/a.jpeg", "subject": None, "task": "check", "statement": "there is a banana",
             "expected": True, "answer": ["no", ""], "correct": "wrong", "boxes": "none", "view": "whole"},
            {"photo": "table/a.jpeg", "subject": 0, "task": "check", "statement": "the can is open",
             "expected": True, "answer": ["no", ""], "correct": "wrong", "boxes": "expected", "view": "crop"},
            {"photo": "table/a.jpeg", "subject": 0, "task": "describe", "accepted": {"type": ["water"]},
             "answer": {"type": ["coke", ""], "color": ["red", ""]}, "correct": {"type": "wrong"},
             "boxes": "expected", "view": "crop"},
            {"photo": "gone/c.jpeg", "subject": None, "task": "check", "statement": "x", "expected": True},
        ]  # fmt: skip
        judged = s.rejudge(ran, self.EXPECTED)
        # corrected expectations decide; a statement now expected null (the can is open) and a removed photo drop out
        self.assertEqual(["correct", "correct", {"type": "correct", "color": "correct"}],
                         [r["correct"] for r in judged])  # fmt: skip
        self.assertEqual("wrong", ran[0]["correct"])  # the run itself is not changed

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
            {"photo": "table/a.jpeg", "subject": 0, "task": "check", "statement": "the can is red",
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
        # the can is red: yes in the crop (right), no in the marked view (wrong); no whole-photo checks
        self.assertEqual(["model-x", "1.00", "0.00", "-", "1.00s"], check.splitlines()[2].split())


if __name__ == "__main__":
    unittest.main()
