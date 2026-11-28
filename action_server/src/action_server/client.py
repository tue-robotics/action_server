import traceback
from concurrent.futures import ThreadPoolExecutor

import action_server_msgs.msg
import action_server_msgs.srv
import actionlib
import rospy

from .outcomes import report

_TaskResult = action_server_msgs.msg.TaskResult


class TaskOutcome(object):
    """
    The result of a task as the client sees it.

    :ivar result: one of the RESULT_ values, the same numbers as action_server_msgs/TaskResult
    :ivar messages: what the actions said, one per step
    :ivar outcomes: action_server_msgs/StepOutcome per step that ran (empty from an older server)
    :ivar held: action_server_msgs/Holding per arm that holds something when the task ended
    """
    RESULT_MISSING_INFORMATION = _TaskResult.RESULT_MISSING_INFORMATION
    RESULT_TASK_CONFIGURATION_FAILED = _TaskResult.RESULT_TASK_CONFIGURATION_FAILED
    RESULT_TASK_EXECUTION_FAILED = _TaskResult.RESULT_TASK_EXECUTION_FAILED
    RESULT_SUCCEEDED = _TaskResult.RESULT_SUCCEEDED
    RESULT_UNKNOWN = _TaskResult.RESULT_UNKNOWN

    def __init__(self, result=RESULT_UNKNOWN, messages=None, missing_field="", outcomes=None, held=None):
        if not messages:
            messages = []
        self.result = result
        self.missing_field = missing_field
        self.messages = messages
        self.outcomes = list(outcomes or [])
        self.held = list(held or [])

    @property
    def report(self):
        """
        What to tell the user about the task: built from the outcomes (see outcomes.report), or the messages of the
        actions when there are no outcomes (an older server, or a task that could not be set up)
        """
        return report(self.outcomes, self.held) or " ".join(m.strip() for m in self.messages if m.strip())

    @property
    def succeeded(self):
        return self.result == self.RESULT_SUCCEEDED

    @succeeded.setter
    def succeeded(self, value):
        if value:
            self.result = self.RESULT_SUCCEEDED

    def __repr__(self):
        return "TaskOutcome(result={}, messages={}, missing_field='{}', outcomes={}, held={})".format(
            self.result, self.messages, self.missing_field,
            [(o.action, o.succeeded, o.reason) for o in self.outcomes],
            [(h.arm, h.entity.id) for h in self.held])


def task_outcome_from_result(result):
    """
    Converts action_server_msgs.msg.TaskResult to TaskOutcome class

    :param result: (action_server_msgs.msg.TaskResult) result input
    :return: (TaskOutcome) result output
    """
    known = (TaskOutcome.RESULT_MISSING_INFORMATION, TaskOutcome.RESULT_TASK_CONFIGURATION_FAILED,
             TaskOutcome.RESULT_TASK_EXECUTION_FAILED, TaskOutcome.RESULT_SUCCEEDED, TaskOutcome.RESULT_UNKNOWN)
    to = TaskOutcome(result.result if result.result in known else TaskOutcome.RESULT_UNKNOWN,
                     list(result.log_messages),
                     outcomes=getattr(result, "outcomes", []), held=getattr(result, "held", []))
    if to.result == TaskOutcome.RESULT_MISSING_INFORMATION:
        to.missing_field = result.missing_field
    return to


class Client(object):
    """
    A client for the action server

    Wraps the client side of the actionlib interface so that it can be easily used in client side applications.

    Example:
        client = Client('amigo')
        semantics = "{'actions': [{'action': 'say', 'sentence': 'ROBOT_NAME'}]}"
        client.send_task(semantics)
    """
    def __init__(self, robot_name):
        action_name = "/" + robot_name + "/action_server/task"
        self._action_client = actionlib.SimpleActionClient(action_name,
                                                           action_server_msgs.msg.TaskAction)
        rospy.loginfo("Waiting for task action server to come online...")
        self._action_client.wait_for_server()
        rospy.loginfo("Connected to task action server")

        self.get_actions_proxy = rospy.ServiceProxy('get_actions', action_server_msgs.srv.GetActions)

        self._done_cb_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="action_server_done_cb")

    def get_actions(self):
        """
        Query the available actions from the action server.

        :return: List of action names as registered with the action server, or an empty list if the service call fails.
        """
        try:
            res = self.get_actions_proxy()
        except rospy.ServiceException:
            rospy.logerr("Failed to get actions from the action server.")
            res = []

        return res.actions

    def send_async_task(self, semantics, done_cb=None, feedback_cb=None):
        """
        Send a task to the action server and return immediately. A task is composed of one or multiple actions.

        :param semantics: A json string with a list of dicts, every dict in the list has at least an 'action' field,
            and depending on the type of action, several parameter fields may be required.
        :param done_cb:	(callable) Callback that gets called on transitions to Done. The callback should take one
            parameter: TaskOutCome
        :param feedback_cb: (callable)Callback that gets called whenever feedback for this goal is received. Takes one
            parameter: the feedback.
        """
        # Define the wrapped done callback
        def _wrapped_done_cb(_, result):
            taskoutcome = task_outcome_from_result(result=result)
            # actionlib >= 1.14.0 only marks the goal DONE after this callback returns (ros/actionlib#193). A goal sent
            # from done_cb would then be marked DONE as well and its own done_cb would never be called. So call done_cb
            # from a separate thread, once the SimpleActionClient has marked this goal DONE.
            self._done_cb_executor.submit(_deferred_done_cb, taskoutcome)

        def _deferred_done_cb(taskoutcome):
            if not self._action_client.wait_for_result():
                return  # Shutting down
            try:
                done_cb(taskoutcome)
            except Exception:
                rospy.logerr("Exception in done_cb:\n{}".format(traceback.format_exc()))

        # The wrapped done callback is only used if the provided done callback is callable. Otherwise it's useless
        _done_cb = _wrapped_done_cb if callable(done_cb) else None

        # Create and send the goal
        goal = action_server_msgs.msg.TaskGoal(recipe=semantics)
        self._action_client.send_goal(goal=goal, done_cb=_done_cb, feedback_cb=feedback_cb)

    def send_task(self, semantics) -> TaskOutcome:
        """
        Send a task to the action server. A task is composed of one or multiple actions.

        :param semantics: A json string with a list of dicts, every dict in the list has at least an 'action' field,
            and depending on the type of action, several parameter fields may be required.
        :return: result output, which provides information about success of the task execution and some
            information messages
        """
        goal = action_server_msgs.msg.TaskGoal(recipe=semantics)
        self._action_client.send_goal(goal)

        try:
            self._action_client.wait_for_result()
            result = self._action_client.get_result()

        # if user presses ctrl+C, stop waiting and cancel all goals
        except KeyboardInterrupt:
            self.cancel_all()
            raise KeyboardInterrupt

        if not isinstance(result, action_server_msgs.msg.TaskResult):
            msg = "Result not instance of 'action_server_msgs.msg.TaskResult', but {}".format(type(result))
            if result is None:
                rospy.logerr(msg)
            return TaskOutcome(messages=[msg])

        return task_outcome_from_result(result=result)

    def cancel_all(self):
        """
        Cancels all goals of the action client
        """
        rospy.logdebug("cancelling all goals...")
        self._action_client.cancel_all_goals()
        self._action_client.wait_for_result()
        rospy.logdebug("... all goals cancelled!")

    def cancel_all_async(self):
        """
        Cancels all goals of the action client and returns directly without waiting for the result
        """
        rospy.logdebug("cancelling all goals async...")
        self._action_client.cancel_all_goals()
