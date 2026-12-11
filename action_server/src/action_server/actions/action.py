import rospy

from robocup_knowledge import load_knowledge
from robot_skills.util.deadline import Deadline
from robot_skills.robot import Robot


class ConfigurationData(object):
    """
    The ConfigurationData class defines the input data structure for configuration of an action.
    """

    def __init__(self, semantics, context=None):
        """
        :param semantics: Dictionary of the following structure: {'action': <action-name>, 'param1': <param-value>}.
        :param context: Dictionary of parameter names to context provided by previous actions.
        """
        self.semantics = semantics
        if context:
            self.context = context
        else:
            self.context = {}

    def __repr__(self):
        return "ConfigurationData(semantics={}, context={})".format(self.semantics, self.context)


class ConfigurationResult(object):
    """
    The ConfigurationResult class defines the data structure that is returned by the configure() methods of actions
    """

    def __init__(self, succeeded=False, context=None):
        if context is None:
            context = {}

        self.succeeded = succeeded
        self.context = context
        self.required_context = None
        self.missing_field = ""
        self.missing_skill = None
        self.message = ""
        #: Why the action cannot be set up when it is not a missing field (outcomes.REASONS); empty means not_possible
        self.reason = ""

    def __repr__(self):
        return "ConfigurationResult(succeeded={}, context={}, required_context={}, missing_field={}, " \
               "missing_skill={}, message={})".format(self.succeeded, self.context, self.required_context,
                                                      self.missing_field, self.missing_skill, self.message)


class ActionResult(object):
    """
    The ActionResult class defines the data structure that is returned by the run() methods of actions.
    """

    def __init__(self, succeeded=False, message="", reason=""):
        self.succeeded = succeeded
        self.message = message
        #: Why the action did not succeed, one of action_server.outcomes.REASONS; empty when it succeeded
        self.reason = reason
        #: The entities the action found or handled (action_server_msgs/EntityRef, see outcomes.entity_ref)
        self.entities = []
        #: The places the action searched and what came of each, in order: (place, reason), the reason empty where it
        #: found what it looked for, e.g. [("cabinet", "not_found"), ("dinner_table", "perception_failed")]
        self.searched = []

    def fail(self, reason, message=None):
        """Mark the action as failed for a reason (outcomes.REASONS), with a message for the user if given"""
        self.succeeded = False
        self.reason = reason
        if message is not None:
            self.message = message

    def __repr__(self):
        return "ActionResult(succeeded=%s, reason=%s, message=%s)" % (self.succeeded, self.reason, self.message)


class Action(object):
    """
    The Action class defines the interface of actions that can be configured and started by the task_manager.
    """

    #: Why the step fails when one of its effects turns out false after the action said it succeeded (one of
    #: outcomes.REASONS); empty for an action that declares no effects
    EFFECT_NOT_REACHED_REASON = ""

    def __init__(self):
        #: The number of the recipe's action this action carries out (1 = the first), set by the task manager at
        #: set-up; 0 for an action that is not part of a task
        self.recipe_step = 0
        self._config_result = ConfigurationResult()
        self._execute_result = ActionResult()
        self._required_field_prompts = {}
        self._required_passed_knowledge = {}
        self._required_skills = []
        self._knowledge = load_knowledge('common')
        #: Set when the action is asked to stop (cancel); actions check it between the parts of their work
        self._preempt_requested = False
        #: The facts this action promises after it succeeded (facts.Fact), filled in by the action while it runs
        self._effects = []
        #: The Deadline by which the running step must end, given by the action server; never for an action started
        #: on its own
        self._deadline = Deadline.never()

    def _check_parameters(self, config):
        for k, v in self._required_field_prompts.items():
            if k not in config.semantics:
                rospy.logerr("Missing required parameter {}".format(k))
                self._config_result.missing_field = k
                self._config_result.message = v
                return False

        for k, v in self._required_passed_knowledge.items():
            if k not in config.context:
                rospy.logerr("Missing required context {}".format(k))
                self._config_result.missing_field = k
                self._config_result.message = v
                return False
        return True

    def _check_skills(self, robot):
        for skill in self._required_skills:
            if not hasattr(robot, skill):
                rospy.logerr("Robot {} does not have attribute '{}'".format(robot.robot_name, skill))
                self._config_result.missing_skill = skill
                self._config_result.message = " I am missing the required skill {}. ".format(skill)
                return False
        return True

    def configure(self, robot, config):
        """
        Configure the action with a robot and configuration data

        :param robot: The robot to use for this action
        :type robot: Robot
        :param config: The configuration data. Contains semantics from input and implied context from previous tasks.
        :type config: ConfigurationData
        :return: The result of configuration
        :rtype: ConfigurationResult
        """
        self._config_result = ConfigurationResult()

        if not isinstance(config, ConfigurationData):
            rospy.logerr("Action: the specified config should be ConfigurationData! I received: %s" % str(config))
            self._config_result.message = " Something's wrong with my wiring. I'm so sorry, but I cannot do this. "
            return self._config_result

        rospy.loginfo("Configuring action {} with semantics {} and context {}.".
                      format(self.get_name(), config.semantics, config.context))

        if not isinstance(robot, Robot):
            rospy.logerr("Action: the specified robot should be a Robot! I received: %s" % str(robot))
            self._config_result.message = " I don't know what to say. I'm having an identity crisis. I'm so sorry. "
            return self._config_result

        if self._check_parameters(config) and self._check_skills(robot):
            self._configure(robot, config)

        rospy.loginfo("Resulting context = {}".format(self._config_result.context))

        return self._config_result

    def _configure(self, robot, config):
        raise NotImplementedError("Implement me in {}.".format(self.get_name()))

    def start(self, deadline=None):
        """
        Runs the execution of the action. Blocks until the action is finished or canceled.

        :param deadline: robot_skills.util.deadline.Deadline by which the step must end: the action server stops it
            then (`timeout`), so an action that can end honestly before it does (37y); None without a limit
        :return: ActionResult
        """
        rospy.loginfo("Starting executing of action {}.".format(self.get_name()))
        self._deadline = deadline or Deadline.never()
        self._start()
        return self._execute_result

    def _start(self):
        raise NotImplementedError("Implement me in {}.".format(self.get_name()))

    def cancel(self):
        """
        Cancels the execution of the action.
        """
        rospy.loginfo("Canceling executing of action {}.".format(self.get_name()))
        self._preempt_requested = True
        self._cancel()

    def _cancel(self):
        """
        Ask the running action to stop soon: preempt its state machines, end its loops. The action server waits
        step_limits.STOP_GRACE_PERIOD for it to end.
        """
        raise NotImplementedError("Implement me in {}.".format(self.get_name()))

    @staticmethod
    def _preempt_if_running(state_machine):
        """Ask a smach state machine to stop if it runs (state machines that were not set up are None)"""
        if state_machine is not None and state_machine.is_running():  # a method of smach containers
            state_machine.request_preempt()

    def held_after_setup(self, held):
        """
        What the arms hold after this step, as far as setting up the task can tell (the context entry HELD, see
        actions/util/carrying.py): pick-up adds what it grasps, place and hand-over remove what they let go of, every
        other action leaves it as it is (this default).

        Example: held [] and a pick-up of the apple -> [{"arm-designator": <arm>, "object": {... "type": "apple"}}]

        :param held: list of HELD entries before this step
        :return: list of HELD entries after it
        """
        return list(held)

    def effects(self):
        """
        The facts this action promises after it succeeded, with the arm and the entities it used; the action server
        checks them (facts.check_fact). Empty for an action without physical effects (say, ask).

        Example: after picking up apple-3 with HERO's arm -> [Fact("holding", "arm_center", "apple-3")]

        :return: list of facts.Fact
        """
        return list(self._effects)

    def get_name(self):
        return self.__class__.__name__
