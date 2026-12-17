import rospy
from robot_smach_states.util.entity_descriptions import spoken_name, spoken_place, with_article

from ..llm.schema import OPERATOR, SOMEONE
from .action import Action, ConfigurationData
from ..facts import Fact, arm_name_of

#: Seconds an arm without a hand-over detector holds the object out before letting go
WAIT_WITHOUT_HANDOVER_DETECTOR = 5.0
from ..outcomes import CANCELLED, NOT_POSSIBLE, entity_ref
from .entity_description import resolve_entity_description
from .util.carrying import object_to_fetch, object_to_let_go, reached, released, REFERENCE


class HandOver(Action):
    """
    The HandOver class implements the action to hand over an object to a person.

    Parameters to pass to the configure() method are 'source-location' (required), 'target-location' (required) and
    an object to bring (required).
    """

    EFFECT_NOT_REACHED_REASON = NOT_POSSIBLE

    def __init__(self):
        Action.__init__(self)
        #: The HELD entry this step lets go of (set up when the step is configured), else None
        self._released = None
        self._required_field_prompts = {'target-location': " Who would you like me to hand the object? ",
                                        'object': " What would you like me to hand over? "}
        self._required_skills = ['base']

    class Semantics:
        def __init__(self):
            self.target_location = None
            self.object = None
            self.source_location = None

    @staticmethod
    def _parse_semantics(semantics_dict):
        semantics = HandOver.Semantics()

        semantics.target_location = resolve_entity_description(semantics_dict['target-location'])
        semantics.object = resolve_entity_description(semantics_dict['object'])

        if 'source-location' in semantics_dict:
            semantics.source_location = resolve_entity_description(semantics_dict['source-location'])

        return semantics

    class Context:
        def __init__(self):
            self.arm_designator = None
            self.object = None
            self.location = None

    @staticmethod
    def _parse_context(context_dict):
        context = HandOver.Context()

        if 'arm-designator' in context_dict:
            context.arm_designator = context_dict['arm-designator']

        if 'object' in context_dict:
            context.object = resolve_entity_description(context_dict['object'])

        if 'location' in context_dict:
            context.location = resolve_entity_description(context_dict['location'])

        return context

    def _configure(self, robot, config):
        self._robot = robot

        # Parse semantics and context to a convenient object
        self.semantics = self._parse_semantics(config.semantics)
        self.context = self._parse_context(config.context)

        # We already got the object if a previous action passed an arm and an object that fits what this step asks
        # for: a pick-up of {'type': 'coke'} provides {'category': 'drink'}, a pick-up of {'category': 'drink'} does
        # not provide {'type': 'coke'} or {'category': 'food'}, and "it" is whatever was picked up.
        # (or an arm holds one since before the task, or after an earlier step of it: context HELD, 3d)
        got_object, self._released = object_to_let_go(self.context, config.context, self.semantics.object,
                                                      self._knowledge)
        # If precondition not met, request prior action from the task manager
        if not got_object:
            # Request pick_up action
            self._config_result.required_context = {'action': 'pick-up'}
            object_to_pick_up = object_to_fetch(config.semantics, config.context)
            if object_to_pick_up:
                self._config_result.required_context['object'] = object_to_pick_up

            if 'source-location' in config.semantics:
                self._config_result.required_context['source-location'] = config.semantics['source-location']
            if 'location' in config.context and 'id' in config.context['location']:
                self._config_result.required_context['source-location'] = config.context['location']['id']
            return

        # Now we can assume we picked up the item!
        # We should have navigated to the place where we should hand over
        if not reached(config.context, config.semantics['target-location']):
            # Request navigation action
            self._config_result.required_context = {'action': 'navigate-to',
                                                    'target-location': config.semantics['target-location']}
            return
        # We can now assume that we are at the destination for handover!

        self._robot.speech.speak("Bring the action!")

        self._config_result.succeeded = True

    def _object_name(self):
        """What to call the object: the name of the held entity ("apple", spoken_name), else the type or the category
        ("drink") of the description, else of the object of "it" """
        held_name = getattr(self, "_held_name", None)
        if held_name:
            return held_name
        for description in (self.semantics.object, self.context.object):
            if description is None:
                continue
            if description.type and description.type != REFERENCE:
                return description.type
            if description.category:
                return description.category
        return "object"

    def _receiver(self):
        """
        Who HERO handed the object to, as said: "you" (the operator), a person's name, "the person" (a described
        person: the find told what it could check of them, the hand-over checks nothing), or the place it went to.

        Example: {"type": "person", "attributes": {"garment": "t_shirt"}} -> "the person"; {"id": "anna"} -> "anna";
            {"id": "dinner_table"} -> "the dinner table"
        """
        target = self.semantics.target_location
        if target.id == OPERATOR:
            return "you"
        if target.type == "person" or target.attributes or target.id in (None, SOMEONE):
            return target.id if target.id not in (None, SOMEONE) else "the person"
        return "the {}".format(spoken_place(target.id, self._knowledge))

    def _handover(self):
        """
        Hand the held object to the person in front of HERO, and empty the gripper.

        Works on any arm: one without the 'handover_to_human' pose hands over where it is, one without a hand-over
        detector holds the object out for WAIT_WITHOUT_HANDOVER_DETECTOR seconds and then lets go.

        :return: True if the person pulled at the object (felt by the gripper), False if nobody did within three tries
            of 10 s, or the arm cannot feel it, and HERO let go of it anyway
        """
        # TODO: Move this code to the handover smach state
        arm = self.context.arm_designator.resolve()
        self._arm = arm
        self._held_entity = getattr(arm, "occupied_by", None) if arm else None
        # Remember what the arm holds, before the hand-over empties it
        held = getattr(arm, "occupied_by", None) if arm else None
        self._held_name = spoken_name(held, self._knowledge) if held is not None else None
        self._robot.speech.speak("I will hand over the {} now".format(self._object_name()))
        if arm.has_joint_goal('handover_to_human'):
            arm.send_joint_goal('handover_to_human')
            arm.wait_for_motion_done()

        self._robot.speech.speak("Please take it from my gripper.", block=False)

        attempt = 0
        if "handover_detector" in getattr(arm._arm, "parts", {}):
            taken = arm.handover_to_human(timeout=10)
        else:  # an arm that cannot feel the person take it
            rospy.sleep(WAIT_WITHOUT_HANDOVER_DETECTOR)
            taken, attempt = False, 2
        while not taken and attempt < 2 and not self._preempt_requested:
            self._robot.speech.speak("Please take it from my gripper.", block=False)
            attempt += 1
            taken = arm.handover_to_human(timeout=10)

        if self._preempt_requested and not taken:
            # Stopped before anybody took it: keep holding the object rather than dropping it
            arm.reset()
            arm.wait_for_motion_done()
            return False

        self._robot.speech.speak("I will open my gripper now.", block=False)

        self._robot.ed.update_entity(uuid=arm.occupied_by.uuid, action='remove')
        arm.send_gripper_goal('open')
        arm.wait_for_motion_done()

        arm.reset()
        arm.wait_for_motion_done()

        arm.occupied_by = None
        return taken

    def held_after_setup(self, held):
        """After a hand-over the arm no longer holds what it let go of"""
        return released(held, self._released)

    def _start(self):
        # Handover
        person_took_it = self._handover()
        self._execute_result.entities = [entity_ref(self._held_entity)]
        if self._preempt_requested and not person_took_it:
            self._execute_result.fail(CANCELLED, " I stopped the hand-over and still hold the {}. ".format(
                self._object_name()))
            return

        # A hand-over succeeds when the gripper is empty in front of the person (its effect: not holding the object).
        # Whether the person pulled at it is only told: nobody does in simulation, and HERO lets go anyway.
        self._execute_result.succeeded = True
        arm_name = arm_name_of(self._robot, self._arm)
        if arm_name:
            self._effects = [Fact("hand-empty", arm_name)]
        source = self.semantics.source_location
        self._execute_result.message += " I brought {}{} to {}. ".format(
            with_article(self._object_name()),
            " from the {}".format(spoken_place(source.id, self._knowledge)) if source and source.id else "",
            self._receiver())
        if not person_took_it:
            self._execute_result.message += " Nobody took it from my gripper, so I let go of it. "

    def _cancel(self):
        pass  # _handover checks _preempt_requested between its waits; its arm motions end within seconds


if __name__ == "__main__":
    rospy.init_node('bring_test')

    from robot_skills import get_robot_from_argv

    robot = get_robot_from_argv(1)

    action = HandOver()

    config = ConfigurationData({'action': 'hand-over',
                                'object': {'location': 'cabinet'},
                                'source-location': {'id': 'cabinet'},
                                'target-location': {'id': 'dinner_table'}})

    action.configure(robot, config)
    action.start()
