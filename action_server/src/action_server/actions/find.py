import math

import rospy

from ed.entity import Entity
from robot_smach_states.human_interaction import FindPersonInRoom
from robot_smach_states.navigation import Find as StatesFind, NavigateToWaypoint
from robot_smach_states.util.designators import EdEntityDesignator, VariableDesignator
from robot_smach_states.util.entity_descriptions import spoken_name
from robot_smach_states.util.attribute_sources import person_attribute_sources, unjudgeable_attributes
from .action import Action, ConfigurationData
from ..facts import Fact
from ..outcomes import NOT_FOUND, UNREACHABLE, entity_ref
from .entity_description import resolve_entity_description
from .util.unchecked import cannot_check_sentence, not_checked_sentence


class Find(Action):
    """
    The Find class implements the action to find an object or person at a specified location.

    Parameters to pass to the configure() method are:
     - `location` (required): location to find the object (room or pre-existing world model entity)
     - `object` (required): the object to find.
    """

    EFFECT_NOT_REACHED_REASON = NOT_FOUND

    def __init__(self):
        Action.__init__(self)
        # TODO: change this to a python dictionary schema
        self._required_field_prompts = {'object': " What exactly would you like me to find? "}
        self._required_skills = ['head', 'base', 'speech']  # ToDO: Still calls rightArm directly

    def _point_at_person(self, person):
        pose_base_link = self._robot.tf_buffer.transform(person.pose, self._robot.base_link_frame)

        x = pose_base_link.frame.p.x()
        y = pose_base_link.frame.p.y()

        th = math.atan2(y, x)
        vth = 0.5

        self._robot.head.cancel_goal()
        self._robot.base.force_drive(0, 0, math.copysign(1, th) * vth, abs(th / vth))

        # Only AMIGO has a rightArm with this pointing trajectory; HERO turns towards the person and says so. Before,
        # this raised AttributeError on HERO, so finding a person never succeeded there.
        right_arm = getattr(self._robot, "rightArm", None)
        if right_arm is None:
            self._robot.speech.speak("You're right there!")
            return

        self._robot.speech.speak("I will point at you now.")

        self._robot.head.look_at_ground_in_front_of_robot(distance=100)
        right_arm._send_joint_trajectory([[-0.2, -0.5, 0.2, 2.0, 0, 0.1, 0.0]])

        self._robot.speech.speak("You're right there!")

        right_arm.send_joint_goal('reset')

    class Semantics:
        def __init__(self):
            self.object = None
            self.source_location = None

        def __repr__(self):
            return str(self.__dict__)

    @staticmethod
    def _parse_semantics(semantics_dict):
        semantics = Find.Semantics()

        semantics.object = resolve_entity_description(semantics_dict['object'])

        if 'source-location' in semantics_dict:
            semantics.source_location = resolve_entity_description(semantics_dict['source-location'])

        return semantics

    class Context:
        def __init__(self):
            self.location = None

    @staticmethod
    def _parse_context(context_dict):
        context = Find.Context()

        if 'location' in context_dict:
            context.location = resolve_entity_description(context_dict['location'])

        return context

    def _configure(self, robot, config):
        self._robot = robot

        self._semantics = Find._parse_semantics(config.semantics)
        self._context = Find._parse_context(config.context)

        # Check if we know the source location
        if self._semantics.source_location:
            pass
        elif self._context.location:
            e = self._context.location.designator.resolve()
            if e:
                self._semantics.source_location = self._context.location
            else:
                if self._semantics.object.id:
                    self._config_result.message = " Where should I look for the {}?".format(self._semantics.object.id)
                else:
                    self._config_result.message = " Where should I look for the {}?".format(self._semantics.object.type)
                self._config_result.missing_field = 'source-location'
                return
        else:
            self._config_result.message = " Where should I look for the {}?".format(self._semantics.object.type)
            self._config_result.missing_field = 'source-location'
            return

        # We can now assume we know the source location
        # Set up context about the found entity
        self._config_result.context['object'] = config.semantics['object']

        # Check if we need to find a person or an object
        if self._semantics.object.type == 'person':
            # If no source-location is specified, check if a location is specified in the object spec
            if not self._semantics.source_location:
                if self._semantics.object.location:
                    self._semantics.source_location = self._semantics.object.location
                elif self._context.location:
                    self._semantics.source_location = self._context.location
                else:
                    self._config_result.message = " Where should I look for {}?".format(self._semantics.object.id)
                    self._config_result.missing_field = "source-location"
                    return

            # if we need to find the person near a furniture object, get the room where it is located
            if self._semantics.source_location.id not in self._knowledge.location_rooms:
                self._semantics.source_location.id = self._knowledge.get_room(self._semantics.source_location.id)

            # person in room: by name, by attributes ("the waving person": the nearest one who fits), or the closest
            attributes = None if self._semantics.object.id else self._semantics.object.attributes
            if not self._semantics.object.id:
                self._semantics.object.id = 'someone'
                discard_other_labels = False
            else:
                discard_other_labels = True
            self._unchecked_attributes = unjudgeable_attributes(attributes, person_attribute_sources(robot))
            self._found_entity_designator = VariableDesignator(resolve_type=Entity)
            # Per found person, the attributes the search could not check (the VLM could not tell), to say so
            self._unchecked_while_searching = VariableDesignator({}, resolve_type=dict)
            self._find_state_machines = [
                FindPersonInRoom(robot, self._semantics.source_location.id, self._semantics.object.id,
                                 discard_other_labels, self._found_entity_designator.writeable,
                                 attributes=attributes,
                                 unchecked_attributes_designator=self._unchecked_while_searching.writeable)]
            self._config_result.context['location'] = {
                'designator': EdEntityDesignator(self._robot, uuid=self._semantics.source_location.id)
            }
            if self._semantics.source_location.id:
                self._config_result.context['location']['id'] = self._semantics.source_location.id

            # The person that was found, for the next steps (navigate-to, guide, hand-over). Before, this was
            # EdEntityDesignator(uuid=<id>), which never resolves for 'someone', so HERO could not go to the person.
            self._config_result.context['object']['designator'] = self._found_entity_designator
            self._config_result.succeeded = True

            # TODO: Robocup hack to make sure the robot moves to the found person
            self._navigation_state_machine = NavigateToWaypoint(
                self._robot,
                waypoint_designator=self._found_entity_designator,
                radius=1.0,
                look_at_designator=self._found_entity_designator
            )
            return

        # We need to find an object
        # we need to navigate to all pieces of furniture and inspect all of their inspection areas
        self._areas = {}
        self._nav_areas = {}
        if self._semantics.source_location.id in self._knowledge.location_rooms:
            locations = self._knowledge.get_locations(self._semantics.source_location.id, True)
            for location in locations:
                self._areas[location] = self._knowledge.get_inspect_areas(location)
                self._nav_areas[location] = self._knowledge.get_inspect_position(location)
        else:
            self._areas[self._semantics.source_location.id] = self._knowledge.get_inspect_areas(
                self._semantics.source_location.id)
            self._nav_areas[self._semantics.source_location.id] = self._knowledge.get_inspect_position(
                self._semantics.source_location.id)

        # Set up the designator with the object description. An object seen before is named by its world-model id (an
        # anchor of the planner, LLM_PLANNING_DISCUSSION.md 34l): that object when this look sees it again, otherwise
        # another one that fits the type
        entity_description = {'type': self._semantics.object.type, 'category': self._semantics.object.category}
        if self._seen_before_id():
            entity_description['id'] = self._seen_before_id()
        description_designator = VariableDesignator(entity_description)

        location_designator = None
        self._find_state_machines = []
        self._found_entity_designator = VariableDesignator(resolve_type=Entity)
        for loc, areas in self._areas.items():
            location_designator = EdEntityDesignator(self._robot, uuid=loc)
            nav_area = self._nav_areas[loc]
            for area in areas:
                area_designator = VariableDesignator(area)

                navigation_area_designator = VariableDesignator(nav_area)

                # Set up the Find state machine
                rospy.loginfo("Setting up state machine with loc = {}, area = {}, nav_area = {}".format(loc, area,
                                                                                                        nav_area))
                self._find_state_machines.append(StatesFind(robot=self._robot, knowledge=self._knowledge,
                                                            source_entity_designator=location_designator,
                                                            description_designator=description_designator,
                                                            area_name=area_designator,
                                                            navigation_area=navigation_area_designator,
                                                            found_entity_designator=self._found_entity_designator))

        self._config_result.context['object'] = {'designator': self._found_entity_designator,
                                                 'type': self._semantics.object.type,
                                                 'category': self._semantics.object.category}
        if self._seen_before_id():
            self._config_result.context['object']['id'] = self._seen_before_id()
        self._config_result.context['location'] = {'designator': location_designator}
        if self._semantics.source_location.id:
            self._config_result.context['location']['id'] = self._semantics.source_location.id
        self._config_result.succeeded = True

    def _seen_before_id(self):
        """The world-model id of the object to find when it is one HERO saw before (an anchor); None otherwise"""
        if self._semantics.object.type == 'person':
            return None
        return self._semantics.object.id or None

    def _found_name(self):
        """What HERO found: the name of the found entity ("apple", spoken_name), else the description ("food")"""
        found = self._found_entity_designator.resolve() if self._found_entity_designator else None
        name = spoken_name(found, self._knowledge) if found is not None else None
        return name or self._semantics.object.type or self._semantics.object.category

    def _not_checked_sentence(self):
        """
        What the search could not check of the person it found, for the result: every such attribute, also those no
        source can judge (said before the search, so not spoken again); "" when it checked all.

        Example: the VLM could not tell the garment -> " I could not check their garment. "
        """
        found = self._found_entity_designator.resolve() if self._found_entity_designator else None
        designator = getattr(self, "_unchecked_while_searching", None)
        unchecked = (designator.resolve() or {}).get(found.uuid, []) if found is not None and designator else []
        if not unchecked:
            return ""
        not_said = [name for name in unchecked if name not in getattr(self, "_unchecked_attributes", [])]
        if not_said:
            self._robot.speech.speak(not_checked_sentence(not_said))
        return " {} ".format(not_checked_sentence(unchecked))

    def _start(self):
        unchecked = getattr(self, "_unchecked_attributes", [])
        if unchecked:
            self._robot.speech.speak(cannot_check_sentence(unchecked))
        for fsm in self._find_state_machines:
            if self._preempt_requested:
                return
            res = fsm.execute()

            location = None
            if self._semantics.source_location.id:
                location = self._semantics.source_location.id

            if res in ['succeeded', 'found']:
                if self._semantics.object.type == 'person':
                    if self._semantics.object.id:
                        if location:
                            self._execute_result.message = " I found {} at the {}. ".format(self._semantics.object.id,
                                                                                            location)
                        else:
                            self._execute_result.message = " I found {}. ".format(self._semantics.object.id)
                    else:
                        if location:
                            self._execute_result.message = " I found a person at the {}. ".format(location)
                        else:
                            self._execute_result.message = " I found a person. "
                        self._execute_result.message += self._not_checked_sentence()
                    self._point_at_person(self._found_entity_designator.resolve())
                    self._navigation_state_machine.execute()
                    self._robot.speech.speak("Hi there!")
                elif self._seen_before_id():
                    # The world model kept the id only when this look saw that same object again
                    found = self._found_entity_designator.resolve()
                    same = found is not None and found.uuid == self._seen_before_id()
                    sentence = "I found the {} I saw before".format(self._found_name()) if same else \
                        "The {} I saw before is not there, but I found another {}".format(self._found_name(),
                                                                                         self._found_name())
                    self._robot.speech.speak(sentence)
                    self._execute_result.message = " {}. ".format(sentence)
                else:
                    self._robot.speech.speak("Hey, I found a {}!".format(self._found_name()))
                    self._execute_result.message = " I found a {} ".format(self._found_name())
                self._execute_result.succeeded = True
                self._execute_result.reason = ""  # an earlier place of the search may have failed
                found = self._found_entity_designator.resolve()
                self._execute_result.entities = [entity_ref(found)]
                if found is not None and location:
                    self._effects = [Fact("at", found.uuid, location)]
                return
            elif res == 'not_found':
                self._execute_result.fail(NOT_FOUND)  # the message follows below
                if self._semantics.object.type == "person":
                    self._robot.speech.speak(" I don't see anyone here. ")
                else:
                    self._robot.speech.speak("I don't see what I am looking for here.")

                self._execute_result.message = " I couldn't find {} {} the {} ".format(
                    self._semantics.object.id if self._semantics.object.id and not self._semantics.object.id == "None"
                    else "a " + self._semantics.object.type if self._semantics.object.type else
                    "a " + self._semantics.object.category,
                    "in" if self._semantics.source_location.id in self._knowledge.location_rooms else "at",
                    self._semantics.source_location.id
                )
            else:
                # The search did not get to look: mostly the drive there failed
                self._execute_result.fail(UNREACHABLE)
                self._robot.speech.speak(" I'm unable to inspect the {} ".format(self._semantics.source_location.id))
                self._execute_result.message = " I was unable to inspect the {} to find {}. ".format(
                    self._semantics.source_location.id,
                    self._semantics.object.id if self._semantics.object.id else "a " + self._semantics.object.type if
                    self._semantics.object.type else "a " + self._semantics.object.category
                )

    def _cancel(self):
        for fsm in self._find_state_machines:
            self._preempt_if_running(fsm)
        self._preempt_if_running(getattr(self, "_navigation_state_machine", None))


if __name__ == "__main__":
    rospy.init_node('find_test')

    from robot_skills import get_robot_from_argv

    robot = get_robot_from_argv(1)

    action = Find()

    config = ConfigurationData({'action': 'find',
                                'source-location': {'id': 'cabinet',
                                                    'area': 'on_top_of'},
                                'object': {'type': 'coke'}})

    action.configure(robot, config)
    action.start()

    config = ConfigurationData({'action': 'find',
                                'source-location': {'id': 'livingroom',
                                                    'area': 'in'},
                                'object': {'type': 'person'}})

    action.configure(robot, config)
    action.start()
