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
    def __init__(self, name):
        self.name = name
        self.requests = []

    def describe(self):
        return "fake " + self.name

    def generate(self, system_prompt, messages, schema, schema_name="answer", images=None, timeout=None):
        self.requests.append((system_prompt, messages[-1]["content"], schema_name, bool(images)))
        return Completion("{}", 0.1)


class TestMeasure(unittest.TestCase):
    def test_each_measurement_goes_to_its_own_job(self):
        measure = load_measure_script()
        jobs = {"planner": FakeJob("planner"), "vlm": FakeJob("vlm")}
        handle, instructions = tempfile.mkstemp()
        os.close(handle)
        self.addCleanup(os.remove, instructions)
        measure.for_job = jobs.get
        measure.read_values = lambda: ({}, None)
        measure.find_knowledge_file = lambda configured: __import__("pathlib").Path(instructions)
        measure.load_vocabulary = lambda: None
        measure.LLMPlanner = lambda job, vocabulary, text: SimpleNamespace(system_prompt="planner prompt", schema={})
        measure.describe_request = lambda command: command

        args = SimpleNamespace(command="go to the kitchen", image=None, question="Is the door open?")
        requests = measure.requests_of(["planner", "vlm"], args)
        for name, (_, send) in requests.items():
            send()

        self.assertEqual([("planner prompt", "go to the kitchen", "plan", False)], jobs["planner"].requests)
        self.assertEqual([(measure.VLM_INSTRUCTIONS, "Is the door open?", "answer", True)], jobs["vlm"].requests)


class TestLogForwarding(unittest.TestCase):
    def test_outside_a_node_llm_client_keeps_python_warnings(self):
        logger = logging.getLogger("llm_client")
        forward_llm_client_logs()  # no rospy.init_node in a unit test
        self.assertFalse(any(isinstance(h, _RospyHandler) for h in logger.handlers))
        self.assertTrue(logger.propagate)


if __name__ == "__main__":
    unittest.main()
