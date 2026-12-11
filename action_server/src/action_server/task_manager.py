import rospy
from robocup_knowledge import load_knowledge

from .action_factory import ActionFactory
from .actions.util.carrying import HELD, held_by_robot
from .actions.action import ActionResult, ConfigurationData, ConfigurationResult
from .outcomes import CANCELLED

"""
The TaskManager sets up a state machine according to a task recipe and executes it.
"""


#: How often one action may ask for a prior action before configuring gives up. A normal task needs a few (place asks
#: for a pick-up, which asks for a find); more means the actions keep asking each other, which would never end.
#: Example that hung the action server before: "find a drink, then hand it over". Hand-over asked for a pick-up of the
#: drink because it did not count the found drink as held; the pick-up said it was already held and gave back the same
#: context; hand-over asked again, forever. The rules now agree (actions/util/carrying.py); this limit turns any such
#: disagreement left into " I could not work out how to do that. " instead of a frozen robot.
MAX_PRIOR_ACTIONS = 10


class TaskManager(object):
    def __init__(self, robot):
        self._task_string = None
        self._robot = robot
        self._action_factory = ActionFactory()
        self._action_sequence = []
        self.done = True
        self._active_action = None
        #: The action of the recipe that could not be set up, e.g. "place" (None while every action could)
        self.unconfigured_action = None
        #: The action that ran last (its effects are checked after it), None before the first
        self.last_action = None
        #: The number of the recipe's action (1 = the first) that the running or last step belongs to; 0 before the
        #: first step. Set-up can add steps before an action (a drive before a hand-over): they get its number.
        self.running_step = 0
        #: The number of the recipe's action that could not be set up; 0 while every action could
        self.unconfigured_step = 0
        self._knowledge = load_knowledge('common')
        #: What the arms hold while the task is set up: starts from the robot's arms, changes with every configured
        #: step (Action.held_after_setup); every step gets it in its context as HELD
        self._held = []

    def get_actions(self):
        return self._action_factory.get_action_names()

    def clear(self):
        self._task_string = None
        self._action_sequence = []
        self.done = True
        self._active_action = None

    def get_action_from_context(self, context):
        # TODO: The content of 'context' should be thought out better.
        action_name = context['action']
        return self._action_factory.get_action(action_name)()

    def recursive_configure(self, action, configuration_data):
        preconditions_met = False
        action_list = []  # List of configured actions
        configuration_result = ConfigurationResult()

        # Try configuring the action until all of its preconditions are met
        prior_actions = 0
        while not preconditions_met:
            configuration_data.context[HELD] = list(self._held)
            configuration_result = action.configure(self._robot, configuration_data)

            if configuration_result.required_context and prior_actions >= MAX_PRIOR_ACTIONS:
                rospy.logerr("{} still asks for a prior action after {}: {}".format(
                    action.get_name(), MAX_PRIOR_ACTIONS, configuration_result.required_context))
                configuration_result = ConfigurationResult()
                configuration_result.message = " I could not work out how to do that. "
                break
            prior_actions += 1

            # If context is required, we will need to configure an action prior to the current one
            if configuration_result.required_context:
                rospy.logwarn("More context required: {}".format(configuration_result.required_context))

                # We derive the required action from the required context
                # TODO: Using postconditions of actions, we could infer what kind of prior action is necessary
                prior_action = self.get_action_from_context(configuration_result.required_context)

                # Configure the prior action using the same recursive strategy
                prior_config_data = ConfigurationData(configuration_result.required_context)
                prior_action_list, prior_action_config_result = self.recursive_configure(prior_action,
                                                                                         prior_config_data)

                # Add all of the resulting actions from this configuration to the action list
                action_list += prior_action_list

                # If configuration did not succeed, we need to stop and report what went wrong there.
                if not prior_action_config_result.succeeded:
                    configuration_result = prior_action_config_result
                    break

                # Add the resulting context to the context of the current action, to get ahead in its configuration
                configuration_data.context.update(prior_action_config_result.context)

            # If configuration succeeded and no more context is required, we can append the current action to the list
            else:
                if configuration_result.succeeded:
                    action_list.append(action)
                    self._held = action.held_after_setup(self._held)
                    rospy.loginfo("Configuration succeeded!\n")
                preconditions_met = True

        # Return the list of configured actions and the current configuration result
        return action_list, configuration_result

    def set_up_state_machine(self, recipe):
        configuration_result = ConfigurationResult()
        self.unconfigured_action = None
        self.unconfigured_step = 0
        self.last_action = None
        self.running_step = 0
        self._held = held_by_robot(self._robot, self._knowledge)

        i = 0

        for instruction in recipe:
            try:
                action_name = instruction['action']
            except KeyError:
                return configuration_result

            # Set up the action
            if action_name not in self._action_factory.get_action_names():
                rospy.logerr("Unknown action '{}'".format(action_name))
                configuration_result = ConfigurationResult()  # not the success of the action before it
                configuration_result.message = " I do not know how to {}. ".format(action_name)
                self.unconfigured_action = action_name
                self.unconfigured_step = i + 1
                return configuration_result
            Action = self._action_factory.get_action(action_name)
            action = Action()

            config_data = ConfigurationData(instruction, configuration_result.context)

            # Try to configure the action
            try:
                action_list, configuration_result = self.recursive_configure(action, config_data)
            except Exception as e:
                # if the action crashes, assume that the other actions in the sequence become invalid,
                # so clear the action sequence before re-raising the exception
                rospy.logerr('Action configuration crashed, requesting preempt of action sequence')
                self.request_preempt()
                raise

            # If action configuration succeeded, append configured action to action sequence
            if configuration_result.succeeded:
                for configured in action_list:
                    configured.recipe_step = i + 1  # also the steps set-up added before this action
                self._action_sequence += action_list
            # If action configuration failed, return the configuration result, specifying what went wrong
            elif configuration_result.missing_field:
                configuration_result.missing_field = "[{}].".format(i) + configuration_result.missing_field
                return configuration_result
            else:
                self.unconfigured_action = action_name
                self.unconfigured_step = i + 1
                return configuration_result
            i += 1

        self.done = False

        return configuration_result

    def get_next_action_name(self):
        if self._action_sequence:
            return self._action_sequence[0].get_name()
        else:
            return None

    def execute_next_action(self, deadline=None):
        """
        Run the next action of the task; when the task was stopped meanwhile, there is none: a cancelled result.

        :param deadline: robot_skills.util.deadline.Deadline by which the step must end; None for no limit
        """
        if not self._action_sequence:
            return ActionResult(succeeded=False, reason=CANCELLED)
        self._active_action = self._action_sequence.pop(0)
        self.last_action = self._active_action
        self.running_step = self._active_action.recipe_step
        try:
            result = self._active_action.start(deadline)
        except Exception as e:
            # if the action crashes, assume that the other actions in the sequence become invalid,
            # so clear the action sequence before re-raising the exception
            rospy.logerr('Action execution crashed, requesting preempt of action sequence')
            self.request_preempt()
            raise

        if not self._action_sequence:
            self.done = True
        return result

    def request_preempt(self):
        self._action_sequence = []
        if self._active_action:
            try:
                self._active_action.cancel()
            except Exception as e:
                rospy.logerr("Cancelling action failed:\n{}".format(e))
        self.clear()
