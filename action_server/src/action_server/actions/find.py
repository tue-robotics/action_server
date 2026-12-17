import math

import rospy

from ed.entity import Entity
from robot_smach_states.human_interaction import AskYesNo, FindPersonInRoom, PeopleSearchReport
from robot_smach_states.navigation import Find as StatesFind, NavigateToWaypoint
from robot_smach_states.util.designators import EdEntityDesignator, VariableDesignator
from robot_smach_states.util.entity_descriptions import described_person, spoken_name, spoken_place, with_article
from robot_smach_states.util.attribute_sources import person_attribute_sources, unjudgeable_attributes
from robot_skills.util.deadline import Deadline
from ..llm.schema import SOMEONE
from .action import Action, ConfigurationData
from ..facts import Fact
from ..outcomes import NOT_FOUND, PERCEPTION_FAILED, TIMEOUT, UNREACHABLE, entity_ref
from .entity_description import resolve_entity_description
from .util.unchecked import cannot_check_sentence, not_checked_sentence



#: The reasons of a search that found nothing, the one that decides what to do next first: a place HERO could not look
#: at, or not get to, may still hold the thing, so it outranks a place where it looked and did not see it (37u)
FAILED_SEARCH_REASONS = (PERCEPTION_FAILED, UNREACHABLE, NOT_FOUND)


def failed_search_reason(reasons):
    """
    The reason of a search that found nothing, from the reasons of the places it searched (FAILED_SEARCH_REASONS).

    Example: ["not_found", "perception_failed"] -> "perception_failed"
    """
    return min(reasons, key=FAILED_SEARCH_REASONS.index)


def searched_places(searches):
    """
    What came of each place, from what came of each search there (a place can have several areas, e.g. two shelves),
    in the order searched: "" where the thing was found, else the reason of its searches (failed_search_reason).

    Example: [("cabinet", "not_found"), ("cabinet", "perception_failed"), ("dinner_table", "not_found")]
    -> [("cabinet", "perception_failed"), ("dinner_table", "not_found")]

    :param searches: list of (place, reason): one per search, the reason "" where it found the thing
    :return: list of (place, reason)
    """
    reasons = {}
    for place, reason in searches:
        reasons.setdefault(place, []).append(reason)
    return [(place, "" if "" in found else failed_search_reason(found)) for place, found in reasons.items()]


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
        # Set for a person search in _configure; none for an object search
        self._attributes = None
        self._unchecked_attributes = []
        self._search_report = None
        self._search_deadline = None
        self._navigation_state_machine = None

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
            self._required_skills = self._required_skills + ['hmi']  # to ask "is that you?" (37v)
            if not self._check_skills(robot):
                return
            # an unnamed person keeps no id (what HERO tells says "a person" or the description); the search takes
            # the label SOMEONE and then judges no face labels
            discard_other_labels = bool(self._semantics.object.id)
            self._attributes = attributes
            self._unchecked_attributes = unjudgeable_attributes(attributes, person_attribute_sources(robot))
            self._found_entity_designator = VariableDesignator(resolve_type=Entity)
            # The people found with what the search could not check of them, and what failed in the perception: to
            # ask them (37v) and to tell (37t)
            self._search_report = VariableDesignator(PeopleSearchReport([], []), resolve_type=PeopleSearchReport)
            # When the search must end, written at the start (37y): before the step's deadline, keeping time to ask
            self._search_deadline = VariableDesignator(Deadline.never(), resolve_type=Deadline)
            self._find_state_machines = [
                FindPersonInRoom(robot, self._semantics.source_location.id, self._semantics.object.id or SOMEONE,
                                 discard_other_labels, self._found_entity_designator.writeable,
                                 attributes=attributes,
                                 search_report_designator=self._search_report.writeable,
                                 deadline_designator=self._search_deadline,
                                 search_timeout=float("inf"))]  # by description: the step's deadline bounds it (37z)
            self._search_places = [(self._semantics.source_location.id, None)]
            self._config_result.context['location'] = {
                'designator': EdEntityDesignator(self._robot, uuid=self._semantics.source_location.id)
            }
            if self._semantics.source_location.id:
                self._config_result.context['location']['id'] = self._semantics.source_location.id

            # The person that was found, for the next steps (navigate-to, guide, hand-over). Before, this was
            # EdEntityDesignator(uuid=<id>), which never resolves for 'someone', so HERO could not go to the person.
            self._config_result.context['object']['designator'] = self._found_entity_designator
            self._config_result.succeeded = True

            # To the person found, or to each person it asks (37v), within the robot's approach distance
            self._navigation_state_machine = NavigateToWaypoint(
                self._robot,
                waypoint_designator=self._found_entity_designator,
                radius=self._robot.base.approach_distance,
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
        #: Per state machine, the place it searches and the designator of what failed in the perception there (37u)
        self._search_places = []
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
                perception_failure = VariableDesignator("", resolve_type=str)
                self._find_state_machines.append(StatesFind(robot=self._robot, knowledge=self._knowledge,
                                                            source_entity_designator=location_designator,
                                                            description_designator=description_designator,
                                                            area_name=area_designator,
                                                            navigation_area=navigation_area_designator,
                                                            found_entity_designator=self._found_entity_designator,
                                                            perception_failure_designator=perception_failure.writeable))
                self._search_places.append((loc, perception_failure))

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

    def _found_person_said(self):
        """
        How the person found is told: by what the robot checked of them ("the person wearing a jacket"); "a person"
        when it checked nothing of them, or when they said yes (then what they told follows).

        Example: {"garment": "jacket", "gesture": "waving"}, the garment unchecked -> "the person who is waving"
        """
        if not self._attributes or self._asked:
            return "a person"
        found = self._found_entity_designator.resolve()
        found_id = found.uuid if found is not None else None
        unchecked = set(self._unchecked_attributes).union(*[
            set(not_seen) for person, not_seen in self._people_searched() if person.uuid == found_id])  # fmt: skip
        checked = {name: value for name, value in self._attributes.items() if value and name not in unchecked}
        return described_person(checked) if checked else "a person"

    def _people_searched(self):
        """The people the person search found, each with what it could not check of them ([] for an object)"""
        report = self._search_report.resolve() if self._search_report else None
        return report.people if report else []

    def _perception_failures(self):
        """What failed in the perception during the person search ([] for an object: its search tells per place)"""
        report = self._search_report.resolve() if self._search_report else None
        return report.perception_failures if report else []

    def _time_to_ask(self):
        """
        Seconds kept at the end of the step to ask the people who might fit (37y): each person HERO may ask; none for a
        person by name.

        Example: asking at most 2 people of 20 s each -> 40.0: with 120 s left the search ends after 80 s
        """
        perception = self._robot.perception
        return perception.people_to_ask_at_most * perception.seconds_to_ask_a_person if self._attributes else 0.0

    def _no_time_to_ask(self):
        """Whether the step has too little time left to ask one more person (37y)"""
        return self._deadline.left() < self._robot.perception.seconds_to_ask_a_person

    def _someone_said_yes(self):
        """
        37v: when the search could not check everything of the people it found, HERO goes to them, nearest first, and
        asks whether they are the person it looks for; at most as many as the robot asks (perception
        people_to_ask_at_most). Who says yes is the found person.

        Example: "the person wearing a jacket", the VLM could not tell anyone's garment -> HERO asks bob ("no"), then
        carl ("yes"): True, carl found; self._asked == 2

        :return: whether someone said yes; True without asking when everything of the first found was checked
        """
        cannot_see = set(self._unchecked_attributes)
        might_fit = [person for person, unchecked in self._people_searched() if set(unchecked) - cannot_see]
        self._asked, self._unanswered = 0, 0
        if not might_fit or might_fit[0] is not self._people_searched()[0][0]:
            return True
        for person in might_fit[:self._robot.perception.people_to_ask_at_most]:
            if self._preempt_requested:
                return False
            if self._no_time_to_ask():
                self._out_of_time = True
                return False
            self._found_entity_designator.writeable.write(person)
            self._navigation_state_machine.execute()
            if self._preempt_requested:  # stopped while driving to them: ask nobody (the server waits only so long)
                return False
            self._robot.speech.speak("I am looking for {}. Is that you?".format(described_person(self._attributes)))
            self._asked += 1
            answer = AskYesNo(self._robot).execute()
            if answer == "yes":
                return True
            self._unanswered += answer != "no"
        return False

    def _start(self):
        self._asked, self._unanswered = 0, 0
        self._out_of_time = False
        if self._search_deadline:
            self._search_deadline.writeable.write(self._deadline.earlier(self._time_to_ask()))
        unchecked = self._unchecked_attributes
        if unchecked:
            self._robot.speech.speak(cannot_check_sentence(unchecked))
        failed_searches = []  # (place, reason) of every search that found nothing, 37u
        for i, (fsm, (place, perception_failure)) in enumerate(zip(self._find_state_machines, self._search_places)):
            if self._preempt_requested:
                return
            if self._deadline.passed():  # a malfunction (37z): say what was not looked at
                self._fail_out_of_time(failed_searches, self._search_places[i:])
                return
            res = fsm.execute()

            location = None
            if self._semantics.source_location.id:
                location = self._semantics.source_location.id

            if res == 'found' and self._semantics.object.type == 'person' and not self._someone_said_yes():
                res = 'not_confirmed'  # 37v: nobody of those who might fit said yes
            if self._preempt_requested:
                return

            if res in ['succeeded', 'found']:
                if self._semantics.object.type == 'person':
                    if self._semantics.object.id:
                        if location:
                            self._execute_result.message = " I found {} {} the {}. ".format(self._semantics.object.id,
                                                                                            self._in_or_at(),
                                                                                            self._spoken(location))
                        else:
                            self._execute_result.message = " I found {}. ".format(self._semantics.object.id)
                    else:
                        found = self._found_person_said()
                        if location:
                            self._execute_result.message = " I found {} {} the {}. ".format(found, self._in_or_at(),
                                                                                            self._spoken(location))
                        else:
                            self._execute_result.message = " I found {}. ".format(found)
                        if self._asked:
                            self._execute_result.message += " They told me they are {}. ".format(
                                described_person(self._attributes))
                        elif self._unchecked_attributes:
                            self._execute_result.message += " {} ".format(
                                not_checked_sentence(self._unchecked_attributes))
                    self._point_at_person(self._found_entity_designator.resolve())
                    if not self._asked:  # HERO already went to who it asked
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
                    self._robot.speech.speak("Hey, I found {}!".format(with_article(self._found_name())))
                    self._execute_result.message = " I found {} ".format(with_article(self._found_name()))
                self._execute_result.succeeded = True
                self._execute_result.reason = ""  # an earlier place of the search may have failed
                found = self._found_entity_designator.resolve()
                self._execute_result.entities = [entity_ref(found)]
                if found is not None and location:
                    self._effects = [Fact("at", found.uuid, location)]
                self._execute_result.searched = searched_places(failed_searches + [(place, "")])
                return
            elif res == 'perception_failed' or (res in ('not_found', 'not_confirmed') and self._perception_failures()):
                failed_searches.append((place, PERCEPTION_FAILED))
                rospy.logwarn("Find: could not look at the {}: {}".format(
                    place, perception_failure.resolve() if perception_failure else ", ".join(self._perception_failures())))
                self._robot.speech.speak("I could not look properly at the {}.".format(self._spoken(place)))
            elif res in ('not_found', 'not_confirmed'):
                failed_searches.append((place, NOT_FOUND))
                if res == 'not_confirmed':
                    pass  # the people asked heard it
                elif self._semantics.object.type == "person":
                    self._robot.speech.speak(" I don't see anyone here. ")
                else:
                    self._robot.speech.speak("I don't see what I am looking for here.")
            else:
                # The search did not get to look: mostly the drive there failed
                failed_searches.append((place, UNREACHABLE))
                self._robot.speech.speak(" I'm unable to inspect the {} ".format(self._spoken(place)))
            # what came of each place so far, also for a step stopped later (the server reports it, 37u)
            self._execute_result.searched = self._finished_places(failed_searches, self._search_places[i + 1:])
        if not self._find_state_machines:  # 37z: a room with no place the robot knows to search
            self._execute_result.searched = []
            self._execute_result.fail(NOT_FOUND, " I know no place {} the {} to look for {}. ".format(
                self._in_or_at(), self._spoken(self._semantics.source_location.id), self._searched_for()))
            return
        if self._search_out_of_time():  # the person search did not look everywhere in the room
            self._fail_out_of_time(failed_searches, self._search_places)
        elif failed_searches:
            places = searched_places(failed_searches)
            self._execute_result.searched = places
            self._execute_result.fail(failed_search_reason([reason for _, reason in places]),
                                      self._failed_search_message(places))

    def _search_out_of_time(self):
        """Whether the person search ended before it had looked everywhere (its report, 37z)"""
        report = self._search_report.resolve() if self._search_report else None
        return bool(report and report.out_of_time)

    def _fail_out_of_time(self, failed_searches, left):
        """
        The step ran out of time, a malfunction (37z): `timeout`, what came of the places it looked at everywhere, and
        what it did not look at (all of).

        Example: a coke in the kitchen, the cabinet searched, no time for the dinner table -> timeout, searched
            [("cabinet", "not_found")], " I couldn't find a coke at the cabinet. I ran out of time before I looked at
            the dinner table. "

        :param failed_searches: (place, reason) of the searches made
        :param left: (place, perception failure) of the searches not made, or not to the end (search_places)
        """
        places = self._finished_places(failed_searches, left)
        self._execute_result.searched = places
        started = {place for place, _ in failed_searches}
        not_finished = list(dict.fromkeys(place for place, _ in left))  # in order, each place once
        if self._people_searched():
            said = self._nobody_confirmed_message().strip()
        else:
            said = self._place_sentences(places)
        before = [("everywhere {} the {}" if place in started else "{} the {}").format(self._in_or_at(place),
                                                                                     self._spoken(place))
                  for place in not_finished]  # fmt: skip
        self._execute_result.fail(TIMEOUT, " {} ".format(" ".join(filter(None, [
            said, "I ran out of time before I looked {}.".format(" and ".join(before))]))))

    @staticmethod
    def _finished_places(failed_searches, left):
        """
        What came of each place searched to the end: searched_places, without the places with searches left (a
        place can have several areas, e.g. two shelves), which were not searched everywhere.

        Example: [("cabinet", "not_found"), ("table", "not_found")], with a shelf of the table left ->
            [("cabinet", "not_found")]
        """
        not_finished = {place for place, _ in left}
        return [(place, reason) for place, reason in searched_places(failed_searches) if place not in not_finished]

    def _spoken(self, place):
        """A place as HERO says it (entity_descriptions.spoken_place): "dinner table" """
        return spoken_place(place, self._knowledge)

    def _in_or_at(self, place=None):
        """ "in" for a room, "at" for furniture; default the place the find looks for it"""
        place = self._semantics.source_location.id if place is None else place
        return "in" if place in self._knowledge.location_rooms else "at"

    def _nobody_confirmed_message(self):
        """
        What HERO tells when it saw people who might fit but nobody said yes (37v), and whether it could not see because
        the perception failed (37t).

        Example: " I saw 3 people in the kitchen, but I could not see whether any of them is the person wearing a
        jacket, and the 2 I asked said no. "
        """
        people, place = len(self._people_searched()), self._spoken(self._semantics.source_location.id)
        if self._out_of_time:
            asked = (", {}, and I ran out of time to ask more".format(self._answers()) if self._asked
                     else ", and I ran out of time to ask them")
        else:
            asked = ", and {}".format(self._answers()) if self._asked else ", so I did not take anyone"
        # what failed is in the log and the step's reason; spoken, a short sentence (the area 11 simulation)
        failed = ", because part of my perception failed" if self._perception_failures() else ""
        return " I saw {} {} in the {}, but I could not see whether {} {}{}{}. ".format(
            people, "person" if people == 1 else "people", place, "they are" if people == 1 else "any of them is",
            described_person(self._attributes), failed, asked)

    def _answers(self):
        """
        What the people HERO asked answered, as said.

        Example: asked 2, 1 did not answer -> "of the 2 I asked, 1 said no and 1 did not answer"
        """
        no = self._asked - self._unanswered
        if not self._unanswered:
            return "the {} I asked said no".format(self._asked)
        if not no:
            return "the {} I asked did not answer".format(self._asked)
        return "of the {} I asked, {} said no and {} did not answer".format(self._asked, no, self._unanswered)

    def _searched_for(self):
        """What the search looked for, as said: "anna", "a coke", "a drink" """
        if self._semantics.object.id and self._semantics.object.id != "None":
            return self._semantics.object.id
        return with_article(self._semantics.object.type or self._semantics.object.category)

    def _failed_search_message(self, places):
        """
        What HERO tells about a search that found nothing (37u): where it looked and did not see it, where it could not
        look and where it could not get to. When it looked everywhere: that it could not find it at the search's place.

        Example: a coke in the kitchen, [("cabinet", "not_found"), ("dinner_table", "perception_failed")]
        -> " I couldn't find a coke at the cabinet. I could not look at the dinner_table. "
        Example: a coke in the kitchen, [("cabinet", "not_found"), ("dinner_table", "not_found")]
        -> " I couldn't find a coke in the kitchen "

        :param places: list of (place, reason), searched_places
        """
        if self._people_searched():
            return self._nobody_confirmed_message()
        if all(reason == NOT_FOUND for _, reason in places):
            source = self._semantics.source_location.id
            return " I couldn't find {} {} the {} ".format(self._searched_for(), self._in_or_at(), self._spoken(source))
        return " {} ".format(self._place_sentences(places))

    def _place_sentences(self, places):
        """
        What came of each place, one sentence per reason.

        Example: [("cabinet", "not_found"), ("dinner_table", "perception_failed")] -> "I couldn't find a coke at the
            cabinet. I could not look at the dinner table."
        """
        sentences = {NOT_FOUND: "I couldn't find " + self._searched_for() + " at the {}.",
                     PERCEPTION_FAILED: "I could not look at the {}.",
                     UNREACHABLE: "I could not get to the {}."}
        said = [sentences[reason].format(" and the ".join(self._spoken(place) for place, r in places if r == reason))
                for reason in (NOT_FOUND, PERCEPTION_FAILED, UNREACHABLE) if reason in [r for _, r in places]]
        return " ".join(said)

    def _cancel(self):
        for fsm in self._find_state_machines:
            self._preempt_if_running(fsm)
        self._preempt_if_running(self._navigation_state_machine)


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
