"""
The action server stops steps and says why (increment 3b of LLM_PLANNING_DISCUSSION.md 5d, tue_robocup
challenge_gpsr/doc): a step that runs past its time limit ends as `timeout`, a task the client cancels as `cancelled`
(actionlib PREEMPTED), whatever the step itself returns; a step that does not stop leaves the server busy.

The steps are plain functions run by a fake task manager, with time limits of a fraction of a second: no robot, no
roscore.
"""
import os
import threading
import time
import unittest
from types import SimpleNamespace
from unittest import mock

os.environ.setdefault("ROBOT_ENV", "impuls")

from action_server_msgs.msg import TaskResult  # noqa: E402

from action_server import outcomes, server as server_module  # noqa: E402
from action_server.actions.action import ActionResult, ConfigurationResult  # noqa: E402
from action_server.step_limits import DEFAULT_STEP_TIME_LIMIT, step_time_limit  # noqa: E402

GOAL = SimpleNamespace(recipe='{"actions": [{"action": "navigate-to"}]}')
SHORT_LIMITS = {"navigate-to": 0.3, "say": 5.0}


class StepsTaskManager(object):
    """
    A task manager that runs the given steps: (action class name, function(task_manager) -> ActionResult).
    request_preempt, which the server calls to stop a step, sets `stop_requested`.
    """

    def __init__(self, steps):
        self._steps = list(steps)
        self.stop_requested = threading.Event()
        self.unconfigured_action = None
        self.last_action = None  # no action object: no effects to check
        self.unconfigured_step = 0
        self.running_step = 0

    def set_up_state_machine(self, recipe):
        return ConfigurationResult(succeeded=True)

    @property
    def done(self):
        return not self._steps

    def get_next_action_name(self):
        return self._steps[0][0]

    def execute_next_action(self, deadline=None):
        self.deadline = deadline
        _, run_step = self._steps.pop(0)
        return run_step(self)

    def clear(self):
        self._steps = []

    def request_preempt(self):
        self._steps = []
        self.stop_requested.set()


def stops_when_asked(task_manager):
    """A step that runs until it is asked to stop, and then claims it succeeded"""
    task_manager.stop_requested.wait(5.0)
    return ActionResult(succeeded=True, message="I arrived")


def succeeds(task_manager):
    return ActionResult(succeeded=True, message="Done")


@mock.patch("action_server.server.rospy.Service")
@mock.patch("action_server.server.actionlib.SimpleActionServer")
class TestStoppingSteps(unittest.TestCase):

    def _server(self, steps):
        robot = SimpleNamespace(robot_name="hero", _arms={})
        server = server_module.Server(robot, step_time_limits=SHORT_LIMITS)
        server._task_manager = StepsTaskManager(steps)
        return server

    def _ended(self, server, how):
        """The result the server ended the task with, by `how`: set_succeeded, set_preempted or set_aborted"""
        (result,), _ = getattr(server._action_server, how).call_args
        return result

    def test_a_step_past_its_time_limit_is_a_timeout_whatever_it_returns(self, *_):
        server = self._server([("NavigateTo", stops_when_asked), ("Say", succeeds)])
        start = time.monotonic()
        server._add_action_cb(GOAL)
        self.assertLess(time.monotonic() - start, 2.0)
        result = self._ended(server, "set_aborted")
        self.assertEqual(TaskResult.RESULT_TASK_EXECUTION_FAILED, result.result)
        self.assertEqual([("navigate-to", False, outcomes.TIMEOUT)],
                         [(o.action, o.succeeded, o.reason) for o in result.outcomes])

    def test_a_stopped_find_still_tells_the_places_it_searched(self, *_):
        # 37u: the planner retries only what was not searched, also after a timeout
        def find_stopped_after_the_cabinet(task_manager):
            task_manager.stop_requested.wait(5.0)
            result = ActionResult(succeeded=False)
            result.searched = [("cabinet", "not_found")]
            return result

        server = self._server([("Find", find_stopped_after_the_cabinet)])
        server._step_time_limits["find"] = 0.3
        server._add_action_cb(GOAL)
        (outcome,) = self._ended(server, "set_aborted").outcomes
        self.assertEqual((outcomes.TIMEOUT, [("cabinet", "not_found")]),
                         (outcome.reason, [(p.place, p.reason) for p in outcome.searched]))

    def test_a_step_is_told_its_deadline(self, *_):
        # 37y: the step's limit from when it starts, in the server's clock, so that it can end before it is stopped
        server = self._server([("NavigateTo", succeeds)])
        before = server_module.robot_time()
        server._add_action_cb(GOAL)
        deadline = server._task_manager.deadline.at
        self.assertTrue(before + 0.3 <= deadline <= server_module.robot_time() + 0.3, deadline)

    def test_a_cancelled_task_is_preempted_and_its_step_cancelled(self, *_):
        server = self._server([("Say", stops_when_asked)])
        threading.Timer(0.2, server._cancel).start()
        server._add_action_cb(GOAL)
        result = self._ended(server, "set_preempted")
        self.assertEqual([("say", outcomes.CANCELLED)], [(o.action, o.reason) for o in result.outcomes])

    def test_a_cancel_during_a_step_cancels_it_even_if_it_ends_well(self, *_):
        def succeeds_after_cancel(task_manager):
            server._cancel()
            return ActionResult(succeeded=True, message="I told something")

        server = self._server([("Say", succeeds_after_cancel), ("NavigateTo", succeeds)])
        server._add_action_cb(GOAL)
        result = self._ended(server, "set_preempted")
        self.assertEqual([("say", False, outcomes.CANCELLED)],
                         [(o.action, o.succeeded, o.reason) for o in result.outcomes])

    def test_a_cancel_between_steps_keeps_the_steps_that_ran(self, *_):
        server = self._server([("Say", succeeds), ("NavigateTo", succeeds)])
        feedbacks = []

        def cancel_before_the_second_step(feedback):
            feedbacks.append(feedback)
            if len(feedbacks) == 2:
                server._cancel()

        server._action_server.publish_feedback.side_effect = cancel_before_the_second_step
        server._add_action_cb(GOAL)
        result = self._ended(server, "set_preempted")
        self.assertEqual([("say", True, ""), ("", False, outcomes.CANCELLED)],
                         [(o.action, o.succeeded, o.reason) for o in result.outcomes])

    def test_a_step_that_does_not_stop_makes_the_server_busy_until_it_ends(self, *_):
        release = threading.Event()

        def ignores_stop(task_manager):
            release.wait(5.0)
            return ActionResult(succeeded=True)

        server = self._server([("NavigateTo", ignores_stop)])
        with mock.patch.object(server_module, "STOP_GRACE_PERIOD", 0.2):
            server._add_action_cb(GOAL)
        self.assertEqual([outcomes.TIMEOUT], [o.reason for o in self._ended(server, "set_aborted").outcomes])

        server._task_manager = StepsTaskManager([("Say", succeeds)])
        server._add_action_cb(GOAL)  # refused: the stopped step still runs
        refused = self._ended(server, "set_aborted")
        self.assertEqual([outcomes.NOT_POSSIBLE], [o.reason for o in refused.outcomes])
        self.assertIn("navigate to", refused.outcomes[0].message)

        release.set()
        time.sleep(0.3)
        server._add_action_cb(GOAL)  # the step ended: free again
        self.assertEqual(TaskResult.RESULT_SUCCEEDED, self._ended(server, "set_succeeded").result)


class TestStepTimeLimits(unittest.TestCase):
    def test_limits_per_action_with_a_default_and_overrides(self):
        self.assertEqual(180.0, step_time_limit("pick-up"))
        self.assertEqual(DEFAULT_STEP_TIME_LIMIT, step_time_limit("open-door"))
        self.assertEqual(5.0, step_time_limit("say", {"say": 5}))


if __name__ == "__main__":
    unittest.main()
