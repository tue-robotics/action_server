import rospy

from robot_skills.arm.arms import GripperTypes
from robot_smach_states.manipulation import Grab
from robot_smach_states.util.designators import UnoccupiedArmDesignator
from robot_smach_states.util.entity_descriptions import description_satisfies
from .action import Action, ConfigurationData
from ..facts import Fact, arm_name_of
from ..outcomes import GRASP_FAILED, GRIPPER_FULL, NOT_FOUND, entity_ref
from .util.carrying import HELD, grasping_arms, held_entry_fitting
from .entity_description import resolve_entity_description


class PickUp(Action):
    """
    The PickUp class implements the action to grasp an object.

    Parameters to pass to the configure() method are:
     - `object` (required): the id of the object to grab
     - `object-designator` (required): a designator resolving to the object to grab
    """

    EFFECT_NOT_REACHED_REASON = GRASP_FAILED

    def __init__(self):
        Action.__init__(self)
        self._required_skills = ['arms']
        #: The HELD entry this step asks for when an arm holds it already (no grasp needed), else None
        self._already_held = None
        #: The HELD entry this step adds once it grasped (set up when the step is configured), else None
        self._grasped = None
        self._required_field_prompts = {'object': " What would you like me to pick up? ",
                                        'source-location': " Where would you like me to pick that up? "}  # TODO: handle source location from context?

    class Semantics:
        def __init__(self):
            self.object = None
            self.source_location = None

    @staticmethod
    def _parse_semantics(semantics_dict):
        semantics = PickUp.Semantics()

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
        context = PickUp.Context()

        if 'arm-designator' in context_dict:
            context.arm_designator = context_dict['arm-designator']

        if 'object' in context_dict:
            context.object = resolve_entity_description(context_dict['object'])

        if 'location' in context_dict:
            context.location = resolve_entity_description(context_dict['location'])

        return context

    def _configure(self, robot, config):
        self._robot = robot

        semantics = PickUp._parse_semantics(config.semantics)
        context = PickUp._parse_context(config.context)
        held = config.context.get(HELD, [])

        # Already holding what this step asks for ("pick up the apple" while holding an apple): nothing to grasp
        self._already_held = held_entry_fitting(config.context, semantics.object, self._knowledge, it_is_held=False)
        if self._already_held is not None:
            self._config_result.context['object'] = self._already_held['object']
            self._config_result.context['arm-designator'] = self._already_held['arm-designator']
            self._config_result.succeeded = True
            return

        # Every arm that can grasp already holds something (now, or after earlier steps of this task): refuse before
        # driving anywhere; what to do with the held objects is for the planner or the user to decide
        if len(held) >= len(grasping_arms(self._robot)):
            # The report adds what the arms hold ("I am holding the apple.")
            self._config_result.reason = GRIPPER_FULL
            self._config_result.message = " My gripper is full. "
            return

        # Check if a previous action had us find the object already: a find of {'type': 'coke'} provides what a
        # pick-up of {'type': 'coke'} or {'category': 'drink'} asks for; a find of {'category': 'drink'} provides a
        # drink, but not necessarily a coke (see robot_smach_states.util.entity_descriptions.description_satisfies)
        object_found = False
        if context.object:  # we got some object from a previous action
            if semantics.object.type == 'reference':  # "it": whatever the previous action found
                object_found = True
            else:
                object_found = description_satisfies(context.object, semantics.object, self._knowledge)

        if not object_found:
            self._config_result.required_context = {
                'action': 'find',
                'object': config.semantics['object']
            }
            if semantics.source_location:
                self._config_result.required_context['source-location'] = config.semantics['source-location']
            return

        # Add the found object to the context that is passed to the next task
        self._config_result.context['object'] = config.context['object']

        # Next to the arm_properties of the Pick_up action this ArmDesignator also needs the properties of the Place and
        # Hand_over actions since these actions (can) rely on the Pick_up action for the context.
        arm_des = UnoccupiedArmDesignator(self._robot, {"required_trajectories": ["prepare_grasp", "prepare_place"],
                                                        "required_goals": ["carrying_pose", "handover_to_human"],
                                                        "required_gripper_types": [GripperTypes.GRASPING]}
                                          ).lockable()
        arm_des.lock()

        self._fsm = Grab(self._robot, item=context.object.designator, arm=arm_des)

        self._config_result.context['arm-designator'] = arm_des
        self._config_result.succeeded = True
        self._grasped = {"arm-designator": arm_des, "object": config.context['object']}

    def held_after_setup(self, held):
        """After a pick-up the arm holds what it grasped; an object it already held stays as it is"""
        if self._already_held is not None or self._grasped is None:
            return list(held)
        return list(held) + [self._grasped]

    def _start(self):
        if self._already_held is not None:
            entity = self._already_held["object"]["designator"].resolve()
            self._execute_result.succeeded = True
            self._execute_result.message = " I already hold the {}. ".format(
                self._already_held["object"].get("type") or "object")
            self._execute_result.entities = [entity_ref(entity)]
            return
        fsm_result = self._fsm.execute()
        entity = self._config_result.context['object']['designator'].resolve()

        if not entity:
            # Nothing that fits was there to grab, whatever the grab says
            self._execute_result.fail(NOT_FOUND)
            self._execute_result.message += " I could not pick anything up. "
            return

        self._execute_result.entities = [entity_ref(entity)]
        if fsm_result == "done":
            self._execute_result.succeeded = True
            self._execute_result.message += " I picked up the {}. ".format(entity.etype)
            arm_designator = self._config_result.context.get('arm-designator')
            arm_name = arm_name_of(self._robot, arm_designator.resolve()) if arm_designator else None
            if arm_name:
                self._effects = [Fact("holding", arm_name, entity.uuid)]
        else:
            self._execute_result.fail(GRASP_FAILED)
            self._execute_result.message += " I could not pick up the {}. ".format(entity.etype)

    def _cancel(self):
        self._preempt_if_running(self._fsm)


if __name__ == "__main__":
    rospy.init_node('pickup_test')

    from robot_skills import get_robot_from_argv

    robot = get_robot_from_argv(1)

    action = PickUp()

    config = ConfigurationData({'action': 'pick_up',
                                'entity': {'id': 'cabinet'},
                                'height': 0.8})

    action.configure(robot, config)
    action.start()
