import threading

import rospy

import robot_smach_states
from .action import Action, ConfigurationData
from .util import entities_from_description
from ..outcomes import NOT_POSSIBLE, UNREACHABLE, entity_ref


class Inspect(Action):
    """
    The Inspect class implements the action to inspect an area.

    Parameters to pass to the configure() method are:
     - `entity` (required): an entity with a segmentation area to inspect
    """

    def __init__(self):
        Action.__init__(self)
        self._required_field_prompts = {'entity': " What would you like me to inspect? "}
        self._required_skills = ['head', 'ed', 'base']

    def _configure(self, robot, config):
        self._robot = robot
        self._entity_description = config.semantics["entity"]

        self._config_result.succeeded = True
        return

    def _start(self):
        (entities, error_msg) = entities_from_description(self._entity_description, self._robot)
        if not entities:
            self._execute_result.fail(NOT_POSSIBLE, error_msg)
            return

        entity = entities[0]

        if entity.is_a('furniture'):
            area = 'in_front_of'
        else:
            area = ''

        self._fsm = robot_smach_states.world_model.Inspect(self._robot,
                                                           entityDes=robot_smach_states.util.designators.EdEntityDesignator(
                                                               self._robot, uuid=entity.uuid),
                                                           navigation_area=area)

        self._execute_result.entities = [entity_ref(entity)]
        results = []
        self._thread = threading.Thread(name='inspect', target=lambda: results.append(self._fsm.execute()))
        self._thread.start()

        self._thread.join()
        if results != ['done']:
            # Inspect fails when it cannot get to the entity; an empty table is a success
            self._execute_result.fail(UNREACHABLE, " I could not inspect the {}. ".format(entity.uuid))
            return
        self._execute_result.succeeded = True
        self._execute_result.message = " I inspected the {}. ".format(entity.uuid)

    def _cancel(self):
        if self._fsm.is_running:
            self._fsm.request_preempt()

        # # Wait until canceled
        # self._thread.join()


if __name__ == "__main__":
    rospy.init_node('inspect_test')

    from robot_skills import get_robot_from_argv

    robot = get_robot_from_argv(1)

    action = Inspect()

    config = ConfigurationData({'action': 'inspect',
                                'entity': {'id': 'cabinet'}})

    action.configure(robot, config)
    action.start()
