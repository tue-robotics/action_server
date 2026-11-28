import yaml

import action_server_msgs.msg
import actionlib
import rospy
from action_server_msgs.srv import GetActions, GetActionsResponse

from .action_factory import class_name_camelcase_to_dashes
from .actions.action import ConfigurationResult
from .outcomes import CRASHED, NOT_POSSIBLE, failed_outcome, held_by, step_outcome
from .task_manager import TaskManager


class Server(object):
    """
    The Server wraps the TaskManager to expose a ROS actionlib interface.
    """

    def __init__(self, robot):
        self._robot = robot
        self._task_manager = TaskManager(self._robot)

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

    def _finish(self, succeeded=False):
        """End the task: add what the robot holds now, and report the result"""
        try:
            self._result.held = held_by(self._robot)
        except Exception as e:  # what it holds is extra information; it must not hide the result itself
            rospy.logerr("Could not tell what the arms hold: {}".format(e))
        if succeeded:
            self._action_server.set_succeeded(self._result)
        else:
            self._action_server.set_aborted(self._result)

    def _add_action_cb(self, goal):
        recipe = yaml.safe_load(goal.recipe.lower())
        rospy.logdebug("Received action recipe: {}".format(goal.recipe))
        self._result = action_server_msgs.msg.TaskResult()
        step_name = ""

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
                        self._task_manager.unconfigured_action or "", NOT_POSSIBLE,
                        self._result.log_messages[-1]))
                self._finish()
                self._task_manager.clear()
                rospy.logerr("Setting up state machine failed")
                return

            while not self._task_manager.done:
                # Pass feedback to client about what type of action is running
                feedback = action_server_msgs.msg.TaskFeedback()
                feedback.current_subtask = self._task_manager.get_next_action_name()
                if self._result.outcomes:
                    feedback.last_outcome = self._result.outcomes[-1]
                self._action_server.publish_feedback(feedback)
                step_name = class_name_camelcase_to_dashes(feedback.current_subtask or "")

                action_result = self._task_manager.execute_next_action()
                rospy.logdebug("Result of action execution: {}".format(action_result))
                self._result.log_messages.append(action_result.message)
                outcome = step_outcome(step_name, action_result)
                self._result.outcomes.append(outcome)
                step_name = ""
                if not action_result.succeeded:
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
            self._result.outcomes.append(failed_outcome(step_name, CRASHED))
            self._finish()
            raise

        rospy.logdebug("Execution of state machine succeeded.")
        self._result.result = action_server_msgs.msg.TaskResult.RESULT_SUCCEEDED
        self._finish(succeeded=True)

    def _cancel(self):
        self._task_manager.request_preempt()
