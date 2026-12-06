import threading
import time

import yaml

import action_server_msgs.msg
import actionlib
import rospy
from action_server_msgs.srv import GetActions, GetActionsResponse
from robot_smach_states.util.attribute_sources import person_attribute_sources

from .action_factory import class_name_camelcase_to_dashes
from .actions.action import ConfigurationResult
from .facts import FALSE, FALSE_EFFECT_SENTENCES, STATE_NAMES, check_fact, correct_records
from .outcomes import CANCELLED, CRASHED, NOT_POSSIBLE, TIMEOUT, failed_outcome, held_by, step_outcome
from .step_limits import STOP_GRACE_PERIOD, step_time_limit
from .task_manager import TaskManager


def robot_time():
    """
    The time steps are measured in, in seconds: ROS time when this runs in a ROS node (simulated time in simulation,
    so a step gets as much robot time when the simulator runs slower than real time), else a monotonic wall clock.
    """
    if rospy.core.is_initialized():
        return rospy.get_time()
    return time.monotonic()


class Server(object):
    """
    The Server wraps the TaskManager to expose a ROS actionlib interface.

    It runs the steps of a task one by one and judges each. The outcome of a step is what its action returned, unless
    the server stopped the step: when the client cancels the task (`cancelled`, reported as actionlib's PREEMPTED) or
    when the step runs past its time limit (`timeout`, see step_limits), whatever the step returned then. A stopped
    step that does not end within STOP_GRACE_PERIOD keeps running in the background: the server is then busy and
    refuses new tasks until that step ends, so that two tasks never drive the robot at once.
    """

    def __init__(self, robot, step_time_limits=None):
        """
        :param robot: robot_skills.Robot
        :param step_time_limits: {action: seconds} replacing default time limits (step_limits.STEP_TIME_LIMITS)
        :raises ValueError: when the robot's person_attribute_sources name an unknown source or attribute
        """
        self._robot = robot
        # Who judges the person attributes is the robot's configuration (skills.yaml): a wrong one stops the server
        # here, at start, instead of the first task that describes a person
        sources = person_attribute_sources(robot)
        rospy.loginfo("Person attributes judged by: {}".format(
            ", ".join("{} {}".format(a, s.name) for a, s in sorted(sources.items()))))
        self._task_manager = TaskManager(self._robot)
        self._step_time_limits = dict(step_time_limits or {})
        #: Why the server stops the running task: CANCELLED or TIMEOUT; None while nobody stopped it
        self._stop_reason = None
        #: (action name, thread) of a stopped step that did not end; None when the server is free
        self._busy_step = None

        # Set up actionlib interface for clients to give a task to the robot.
        self._action_name = "/" + self._robot.robot_name + "/action_server/task"
        self._action_server = actionlib.SimpleActionServer(self._action_name, action_server_msgs.msg.TaskAction,
                                                           execute_cb=self._add_action_cb, auto_start=False)

        self._action_server.register_preempt_callback(cb=self._cancel)
        self._result = action_server_msgs.msg.TaskResult()

        self._action_server.start()

        self._get_actions_srv = rospy.Service("get_actions", GetActions, self._get_actions_cb)

        rospy.logdebug("Started action server with action name {}".format(self._action_name))

    def _get_actions_cb(self, req):
        res = GetActionsResponse()
        res.actions = self._task_manager.get_actions()
        return res

    def _finish(self, succeeded=False, preempted=False):
        """End the task: add what the robot holds now, and report the result (succeeded, preempted or aborted)"""
        try:
            self._result.held = held_by(self._robot)
        except Exception as e:  # what it holds is extra information; it must not hide the result itself
            rospy.logerr("Could not tell what the arms hold: {}".format(e))
        if succeeded:
            self._action_server.set_succeeded(self._result)
        elif preempted:
            self._action_server.set_preempted(self._result)
        else:
            self._action_server.set_aborted(self._result)

    def _is_busy(self):
        """True while a step that was stopped but did not end is still running"""
        if self._busy_step is not None and not self._busy_step[1].is_alive():
            rospy.loginfo("The stopped step {} has ended; free for new tasks".format(self._busy_step[0]))
            self._busy_step = None
        return self._busy_step is not None

    def _judge_effects(self, outcome, action):
        """
        Check the effects the action of a step promises, after the step said it succeeded (adr/0004 in tue_robocup
        challenge_gpsr/doc). A fact found false makes the step fail with the action's reason; a fact the robot cannot
        tell about (unknown) leaves the step's own result standing. Every checked fact goes into the outcome.

        Example: pick-up says it picked up apple-3, but the gripper feels nothing: (holding arm_center apple-3) is
        false, so the outcome becomes failed, reason grasp_failed, "I tried to pick it up, but my gripper is empty."

        :param outcome: StepOutcome of the step, which succeeded so far; changed in place
        :param action: actions.action.Action that ran the step (None when unknown)
        """
        if action is None:
            return
        for fact in action.effects():
            state = check_fact(fact, self._robot, step_time_limit("effect-check", self._step_time_limits))
            rospy.loginfo("Effect {} of {}: {}".format(fact, outcome.action, STATE_NAMES[state]))
            outcome.effects.append(fact.to_msg(state))
            if state == FALSE:
                correct_records(fact, self._robot)  # what was sensed wins: e.g. the arm no longer records the object
            if state == FALSE and outcome.succeeded:
                outcome.succeeded = False
                outcome.reason = action.EFFECT_NOT_REACHED_REASON
                outcome.message = FALSE_EFFECT_SENTENCES.get(fact.predicate, "That did not work.")

    def _stop(self, reason):
        """
        Stop the running task: the running step is asked to stop and no further step runs.

        :param reason: CANCELLED (the client cancelled the task) or TIMEOUT (a step ran past its time limit)
        """
        if self._stop_reason is None:
            self._stop_reason = reason
        self._task_manager.request_preempt()

    def _run_step(self, step_name):
        """
        Run the next step of the task in its own thread and wait for it, at most its time limit.

        When the time is up the step is asked to stop (`timeout`); a cancel of the client does the same (`cancelled`,
        see _cancel). A stopped step gets STOP_GRACE_PERIOD seconds to end; if it does not, the server is busy until
        it does.

        Example: a step that ends by itself -> (its ActionResult, None); a drive that is still blocked after its 120 s
        -> (its ActionResult, "timeout"); a step that ignores the stop -> (None, "timeout").

        :param step_name: name of the action of the step, e.g. "navigate-to"
        :return: (ActionResult, or None when the step did not end; why the server stopped it, or None)
        :raises: what the step raised
        """
        ended = {}

        def run_step():
            try:
                ended["result"] = self._task_manager.execute_next_action()
            except Exception as e:  # handed to the server's thread below
                ended["error"] = e

        worker = threading.Thread(target=run_step, name="step {}".format(step_name), daemon=True)
        worker.start()
        deadline = robot_time() + step_time_limit(step_name, self._step_time_limits)
        stopped_at = None
        while worker.is_alive():
            worker.join(0.1)
            now = robot_time()
            if self._stop_reason is None and now > deadline:
                rospy.logwarn("Step {} ran out of time: stopping it".format(step_name))
                self._stop(TIMEOUT)
            if self._stop_reason is not None and stopped_at is None:
                stopped_at = now
            if stopped_at is not None and worker.is_alive() and now - stopped_at > STOP_GRACE_PERIOD:
                rospy.logerr("Step {} did not stop within {} s: busy until it ends".format(step_name,
                                                                                          STOP_GRACE_PERIOD))
                self._busy_step = (step_name, worker)
                return None, self._stop_reason
        if "error" in ended:
            raise ended["error"]
        return ended.get("result"), self._stop_reason

    def _add_action_cb(self, goal):
        recipe = yaml.safe_load(goal.recipe.lower())
        rospy.logdebug("Received action recipe: {}".format(goal.recipe))
        self._result = action_server_msgs.msg.TaskResult()
        step_name = ""

        if self._is_busy():
            busy_step = self._busy_step[0]
            message = " I am still finishing the {} I had to stop. ".format(busy_step.replace("-", " "))
            rospy.logerr("Refusing a task: the stopped step {} is still running".format(busy_step))
            self._result.result = action_server_msgs.msg.TaskResult.RESULT_TASK_CONFIGURATION_FAILED
            self._result.log_messages.append(message)
            self._result.outcomes.append(failed_outcome("", NOT_POSSIBLE, message))
            self._finish()
            return
        self._stop_reason = None

        try:
            # check if we have a recipe that makes sense, otherwise set result to failed
            # note that python uses lazy evaluation of boolean conditions
            if isinstance(recipe, dict) and 'actions' in recipe and recipe['actions']:
                configuration_result = self._task_manager.set_up_state_machine(recipe['actions'])
            else:
                rospy.logerr("Recipe does not contain actions, setting configuration result to failed")
                configuration_result = ConfigurationResult()
                configuration_result.succeeded = False
                configuration_result.message = "I do not understand your command."
            rospy.logdebug("Result of state machine setup: {}".format(configuration_result))

            self._result.log_messages = []

            if configuration_result.succeeded:
                rospy.logdebug("Setting up state machine succeeded")
            else:
                if configuration_result.missing_field:
                    self._result.result = action_server_msgs.msg.TaskResult.RESULT_MISSING_INFORMATION
                    self._result.missing_field = "actions" + configuration_result.missing_field
                    self._result.log_messages.append(" I don't have enough information to perform that task.")
                    self._result.log_messages.append(configuration_result.message)
                elif configuration_result.message:
                    self._result.result = action_server_msgs.msg.TaskResult.RESULT_TASK_CONFIGURATION_FAILED
                    self._result.log_messages.append(configuration_result.message)
                else:
                    self._result.result = action_server_msgs.msg.TaskResult.RESULT_UNKNOWN
                    self._result.log_messages.append(" It seems that I am unable to perform that task. "
                                                       "Not sure why though.")
                if not configuration_result.missing_field:
                    # A step that cannot be set up: no step runs, the outcome says which one and why
                    self._result.outcomes.append(failed_outcome(
                        self._task_manager.unconfigured_action or "",
                        getattr(configuration_result, "reason", "") or NOT_POSSIBLE,
                        self._result.log_messages[-1], step=self._task_manager.unconfigured_step))
                self._finish()
                self._task_manager.clear()
                rospy.logerr("Setting up state machine failed")
                return

            while not self._task_manager.done and self._stop_reason is None:
                # Pass feedback to client about what type of action is running
                feedback = action_server_msgs.msg.TaskFeedback()
                feedback.current_subtask = self._task_manager.get_next_action_name()
                if self._result.outcomes:
                    feedback.last_outcome = self._result.outcomes[-1]
                self._action_server.publish_feedback(feedback)
                step_name = class_name_camelcase_to_dashes(feedback.current_subtask or "")
                if self._stop_reason is not None or self._task_manager.done:
                    step_name = ""
                    break  # stopped before this step started

                action_result, stop_reason = self._run_step(step_name)
                if stop_reason is not None:
                    # The server stopped this step: its own result does not count
                    entities = action_result.entities if action_result is not None else []
                    self._result.outcomes.append(failed_outcome(step_name, stop_reason, entities=entities,
                                                                step=self._task_manager.running_step))
                    self._result.result = action_server_msgs.msg.TaskResult.RESULT_TASK_EXECUTION_FAILED
                    self._finish(preempted=stop_reason == CANCELLED)
                    self._task_manager.clear()
                    return
                rospy.logdebug("Result of action execution: {}".format(action_result))
                self._result.log_messages.append(action_result.message)
                outcome = step_outcome(step_name, action_result, step=self._task_manager.running_step)
                if outcome.succeeded:
                    self._judge_effects(outcome, self._task_manager.last_action)
                self._result.outcomes.append(outcome)
                step_name = ""
                if not outcome.succeeded:  # the action's own result, or an effect found false
                    if not outcome.reason:
                        rospy.logwarn("Action {} failed without a reason".format(outcome.action))
                    self._result.result = action_server_msgs.msg.TaskResult.RESULT_TASK_EXECUTION_FAILED
                    self._finish()
                    self._task_manager.clear()
                    rospy.logdebug("Execution of state machine aborted because action failed.")
                    return
        except Exception as e:
            rospy.logerr("An error occurred using task recipe: %s\n" % goal.recipe)
            self._result.result = action_server_msgs.msg.TaskResult.RESULT_TASK_EXECUTION_FAILED
            self._result.log_messages = [' I failed to perform the task. ']
            self._result.outcomes.append(failed_outcome(step_name, CRASHED,
                                                        step=self._task_manager.running_step if step_name else 0))
            self._finish()
            raise

        if self._stop_reason is not None:
            # Stopped between two steps: the steps that ran succeeded, the rest did not run
            self._result.outcomes.append(failed_outcome("", self._stop_reason))
            self._result.result = action_server_msgs.msg.TaskResult.RESULT_TASK_EXECUTION_FAILED
            self._finish(preempted=self._stop_reason == CANCELLED)
            return

        rospy.logdebug("Execution of state machine succeeded.")
        self._result.result = action_server_msgs.msg.TaskResult.RESULT_SUCCEEDED
        self._finish(succeeded=True)

    def _cancel(self):
        """The client cancelled the task (or sent a new one, which cancels the running one): stop it"""
        self._stop(CANCELLED)
