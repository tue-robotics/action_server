"""
Outcomes of the steps of a task (increment 3a of LLM_PLANNING_DISCUSSION.md 5d in tue_robocup challenge_gpsr/doc).

- Every action the planner uses says why it failed, with a reason from the closed list, and stops claiming success
  when it failed (place, hand-over, guide, inspect did).
- The action server records an outcome per step, a crash, a step that cannot be set up, and what the arms hold.
- The client maps every result of the message, and builds the report the robot says from the outcomes.

The actions run with their state machines and the robot replaced by mocks: no robot, no roscore.
"""
import os
import unittest
from types import SimpleNamespace
from unittest import mock

os.environ.setdefault("ROBOT_ENV", "impuls")

import hmi  # noqa: E402
from action_server_msgs.msg import EntityRef, Holding, StepOutcome, TaskResult  # noqa: E402

from action_server import outcomes  # noqa: E402
from robot_skills.util import deadline as deadline_module  # noqa: E402
from robot_skills.util.deadline import Deadline  # noqa: E402
from action_server.actions.action import ActionResult, ConfigurationResult  # noqa: E402
from action_server.actions import (answer_question, ask_for_help, count_and_tell, find, follow, guide,  # noqa: E402
                                   hand_over, inspect_action, navigate_to, pick_up, place, tell_name_of_person)
from action_server.client import TaskOutcome, task_outcome_from_result  # noqa: E402
from robot_skills import get_robot  # noqa: E402
from robot_skills.arm.arms import GripperTypes  # noqa: E402

APPLE = SimpleNamespace(uuid="apple-3", etype="apple")


def arm_holding(entity):
    """An arm of robot_skills as held_by sees it: what it holds is in its gripper"""
    return SimpleNamespace(gripper=SimpleNamespace(occupied_by=entity))


def _machine(result):
    return mock.Mock(execute=mock.Mock(return_value=result))


def _searching(action, *results, places=None):
    """Give the find action searches with these results, at these places (default: the action's source location), as
    configure sets them up: per search a state machine, its place and what failed in the perception there"""
    places = places or [action._semantics.source_location.id] * len(results)
    action._find_state_machines = [_machine(result) for result in results]
    action._search_places = [(place, mock.Mock(resolve=mock.Mock(return_value="no camera image"))) for place in places]


class TestReasons(unittest.TestCase):
    def test_the_reasons_are_the_closed_list_of_the_message(self):
        in_message = {v for k, v in vars(StepOutcome).items() if k.startswith("REASON_")}
        self.assertEqual(in_message, set(outcomes.REASONS))
        self.assertEqual(len(outcomes.REASONS), len(set(outcomes.REASONS)))
        self.assertEqual(set(outcomes.REASONS), set(outcomes.REASON_SENTENCES))

    def test_a_succeeded_step_has_no_reason_and_keeps_its_entities(self):
        result = ActionResult(succeeded=True, message=" I found a apple ", reason="not_found")
        result.entities = [outcomes.entity_ref(APPLE), outcomes.entity_ref(None)]
        outcome = outcomes.step_outcome("find", result)
        self.assertEqual(("find", True, "", "I found a apple"),
                         (outcome.action, outcome.succeeded, outcome.reason, outcome.message))
        self.assertEqual([("apple-3", "apple")], [(e.id, e.type) for e in outcome.entities])

    def test_a_step_keeps_what_came_of_each_place_it_searched(self):
        result = ActionResult(succeeded=False, reason=outcomes.PERCEPTION_FAILED)
        result.searched = [("cabinet", outcomes.NOT_FOUND), ("dinner_table", outcomes.PERCEPTION_FAILED)]
        outcome = outcomes.step_outcome("find", result)
        self.assertEqual([("cabinet", "not_found"), ("dinner_table", "perception_failed")],
                         [(p.place, p.reason) for p in outcome.searched])

    def test_held_lists_the_arms_that_hold_something(self):
        robot = SimpleNamespace(_arms={"left": arm_holding(APPLE), "right": arm_holding(None)})
        self.assertEqual([("left", "apple-3", "apple")],
                         [(h.arm, h.entity.id, h.entity.type) for h in outcomes.held_by(robot)])

    def test_held_reads_the_gripper_of_the_robot_skills_arms(self):
        robot = get_robot("mockbot")
        self.assertEqual([], outcomes.held_by(robot))
        arm = robot.get_arm(required_gripper_types=[GripperTypes.GRASPING])
        arm.occupied_by = APPLE  # what pick-up does (PublicArm.occupied_by sets the gripper's)
        self.assertEqual(["apple-3"], [h.entity.id for h in outcomes.held_by(robot)])


def _outcome(action, succeeded, reason="", message=""):
    return StepOutcome(action=action, succeeded=succeeded, reason=reason, message=message)


HOLDING_APPLE = [Holding(arm="left", entity=EntityRef(id="apple-3", type="apple"))]


class TestReport(unittest.TestCase):
    def test_success_says_what_the_steps_did(self):
        self.assertEqual("I found a apple. I picked up the apple.", outcomes.report(
            [_outcome("find", True, message=" I found a apple "),
             _outcome("pick-up", True, message=" I picked up the apple. ")], HOLDING_APPLE))

    def test_failure_says_what_was_done_what_failed_and_what_is_held(self):
        self.assertEqual("I found a apple. I could not pick up the apple. I am not holding anything.", outcomes.report(
            [_outcome("find", True, message="I found a apple"),
             _outcome("pick-up", False, outcomes.GRASP_FAILED, "I could not pick up the apple.")], []))

    def test_a_failure_without_a_message_is_told_by_its_reason(self):
        self.assertEqual("I could not get there. I am holding the apple.", outcomes.report(
            [_outcome("navigate-to", False, outcomes.UNREACHABLE)], HOLDING_APPLE))

    def test_no_steps_no_report(self):
        self.assertEqual("", outcomes.report([], []))


class TestClient(unittest.TestCase):
    def test_every_result_of_the_message_keeps_its_meaning(self):
        for result in (TaskResult.RESULT_MISSING_INFORMATION, TaskResult.RESULT_TASK_CONFIGURATION_FAILED,
                       TaskResult.RESULT_TASK_EXECUTION_FAILED, TaskResult.RESULT_SUCCEEDED,
                       TaskResult.RESULT_UNKNOWN):
            self.assertEqual(result, task_outcome_from_result(TaskResult(result=result)).result)
        self.assertEqual(TaskOutcome.RESULT_UNKNOWN, task_outcome_from_result(TaskResult(result=42)).result)

    def test_the_outcomes_reach_the_client_and_make_the_report(self):
        result = TaskResult(result=TaskResult.RESULT_TASK_EXECUTION_FAILED, log_messages=[" I found a apple "],
                            outcomes=[_outcome("find", False, outcomes.NOT_FOUND, "I couldn't find a apple")])
        task_outcome = task_outcome_from_result(result)
        self.assertEqual([outcomes.NOT_FOUND], [o.reason for o in task_outcome.outcomes])
        self.assertEqual("I couldn't find a apple. I am not holding anything.", task_outcome.report)

    def test_without_outcomes_the_report_is_the_messages(self):
        self.assertEqual("I am here. Bye.", TaskOutcome(TaskOutcome.RESULT_SUCCEEDED, [" I am here. ", "Bye."]).report)


class TestActionReasons(unittest.TestCase):
    """What each action the planner uses reports when its state machine fails"""

    def setUp(self):
        self.robot = mock.MagicMock()

    def _run(self, action):
        action._robot = self.robot
        action._start()
        return action._execute_result

    def assertFailed(self, reason, result):
        self.assertEqual((False, reason), (result.succeeded, result.reason), result)

    def test_find(self):
        action = find.Find()
        action._semantics = SimpleNamespace(object=SimpleNamespace(type="apple", id=None, category=None),
                                            source_location=SimpleNamespace(id="dinner_table"))
        action._found_entity_designator = mock.Mock(resolve=mock.Mock(return_value=APPLE))
        _searching(action, "not_found")
        self.assertFailed(outcomes.NOT_FOUND, self._run(action))

        action._execute_result = ActionResult()
        _searching(action, "failed")  # it did not get to look
        self.assertFailed(outcomes.UNREACHABLE, self._run(action))

        action._execute_result = ActionResult()
        _searching(action, "found")
        result = self._run(action)
        self.assertTrue(result.succeeded)
        self.assertEqual(["apple-3"], [e.id for e in result.entities])

    def _find_coke_in_the_kitchen(self, results, places):
        action = find.Find()
        action._semantics = SimpleNamespace(object=SimpleNamespace(type="coke", id=None, category=None),
                                            source_location=SimpleNamespace(id="kitchen"))
        action._knowledge = SimpleNamespace(location_rooms=["kitchen"], object_names=["coke"], object_categories=[],
                                            location_names=["cabinet", "dinner_table"])
        action._found_entity_designator = mock.Mock(resolve=mock.Mock(return_value=APPLE))
        _searching(action, *results, places=places)
        return self._run(action)

    def test_find_tells_what_came_of_each_place(self):
        """37u: no coke on the cabinet, the dinner table's segmentation failed: the coke may be there"""
        result = self._find_coke_in_the_kitchen(["not_found", "perception_failed"], ["cabinet", "dinner_table"])
        self.assertFailed(outcomes.PERCEPTION_FAILED, result)
        self.assertEqual([("cabinet", "not_found"), ("dinner_table", "perception_failed")], result.searched)
        self.assertEqual(" I couldn't find a coke at the cabinet. I could not look at the dinner_table. ",
                         result.message)

    def test_a_place_with_several_areas_counts_its_worst(self):
        result = self._find_coke_in_the_kitchen(["not_found", "failed", "not_found"],
                                                ["cabinet", "cabinet", "dinner_table"])
        self.assertFailed(outcomes.UNREACHABLE, result)
        self.assertEqual([("cabinet", "unreachable"), ("dinner_table", "not_found")], result.searched)

    def test_looked_everywhere_and_saw_none_is_not_found_as_before(self):
        result = self._find_coke_in_the_kitchen(["not_found", "not_found"], ["cabinet", "dinner_table"])
        self.assertFailed(outcomes.NOT_FOUND, result)
        self.assertEqual(" I couldn't find a coke in the kitchen ", result.message)

    def test_found_after_a_place_that_failed(self):
        result = self._find_coke_in_the_kitchen(["perception_failed", "succeeded"], ["cabinet", "dinner_table"])
        self.assertTrue(result.succeeded)
        self.assertEqual("", result.reason)
        self.assertEqual([("cabinet", "perception_failed"), ("dinner_table", "")], result.searched)

    def _find_the_person_in_a_jacket(self, people, answers, failures=(), ask_at_most=2, deadline=None):
        """
        37v: the search found these people (uuid, unchecked attributes), nearest first; HERO asks those who might fit,
        who answer in turn
        """
        from robot_smach_states.human_interaction.find_people_in_room import PeopleSearchReport
        from robot_smach_states.util.designators import VariableDesignator

        action = find.Find()
        action._semantics = SimpleNamespace(object=SimpleNamespace(type="person", id=None, category=None),
                                            source_location=SimpleNamespace(id="kitchen"))
        action._knowledge = SimpleNamespace(location_rooms=["kitchen"])
        action._attributes = {"garment": "jacket"}
        entities = {uuid: SimpleNamespace(uuid=uuid, etype="person") for uuid, _ in people}
        action._search_report = VariableDesignator(
            PeopleSearchReport([(entities[uuid], unchecked) for uuid, unchecked in people], list(failures)),
            resolve_type=PeopleSearchReport)  # fmt: skip
        action._found_entity_designator = VariableDesignator(entities[people[0][0]], resolve_type=SimpleNamespace)
        action._point_at_person = mock.Mock()
        action._navigation_state_machine = _machine("arrived")
        _searching(action, "found")
        self.robot.perception.people_to_ask_at_most = ask_at_most
        self.robot.perception.seconds_to_ask_a_person = 20.0
        action._deadline = deadline or Deadline.never()  # as Action.start sets it
        action._search_deadline = VariableDesignator(Deadline.never(), resolve_type=Deadline)
        with mock.patch.object(find, "AskYesNo") as ask:
            ask.return_value.execute.side_effect = list(answers)
            result = self._run(action)
        self.asked = [c[0][0] for c in self.robot.speech.speak.call_args_list if "Is that you?" in c[0][0]]
        return action, result

    def test_a_person_of_whom_everything_was_checked_is_not_asked(self):
        action, result = self._find_the_person_in_a_jacket([("anna", []), ("bob", ["garment"])], [])
        self.assertTrue(result.succeeded)
        self.assertEqual([], self.asked)
        self.assertEqual("anna", action._found_entity_designator.resolve().uuid)

    def test_who_might_fit_is_asked_nearest_first_and_who_says_yes_is_found(self):
        action, result = self._find_the_person_in_a_jacket([("bob", ["garment"]), ("carl", ["garment"])], ["no", "yes"])
        self.assertTrue(result.succeeded)
        self.assertEqual("carl", action._found_entity_designator.resolve().uuid)
        self.assertEqual(["I am looking for the person wearing a jacket. Is that you?"] * 2, self.asked)
        self.assertIn("They told me they are the person wearing a jacket.", result.message)

    def test_nobody_says_yes_is_not_found_and_says_why(self):
        _, result = self._find_the_person_in_a_jacket(
            [("bob", ["garment"]), ("carl", ["garment"]), ("anna", ["garment"])], ["no", "no_result"])
        self.assertFailed(outcomes.NOT_FOUND, result)
        self.assertEqual(2, len(self.asked))  # the robot's limit
        self.assertEqual(" I saw 3 people in the kitchen, but I could not see whether any of them is the person "
                         "wearing a jacket, and the 2 I asked said no. ", result.message)

    def test_nobody_says_yes_while_the_vlm_failed_is_a_perception_failure(self):
        _, result = self._find_the_person_in_a_jacket([("bob", ["garment"])], ["no"],
                                                      failures=["the VLM: no model server"])
        self.assertFailed(outcomes.PERCEPTION_FAILED, result)
        self.assertEqual([("kitchen", "perception_failed")], result.searched)
        self.assertIn("(the VLM: no model server)", result.message)

    def test_a_robot_that_asks_nobody_takes_nobody_on_a_guess(self):
        _, result = self._find_the_person_in_a_jacket([("bob", ["garment"])], [], ask_at_most=0)
        self.assertFailed(outcomes.NOT_FOUND, result)
        self.assertEqual([], self.asked)
        self.assertIn("so I did not take anyone", result.message)

    def test_who_there_is_no_time_left_to_ask_is_not_asked(self):
        # 37y: deadline at 30 s, 20 s per person: HERO asks bob at 0 s; at 15 s it has no time left for carl
        clock = iter([0.0, 15.0])
        with mock.patch.object(deadline_module, "robot_time", lambda: next(clock)):
            action, result = self._find_the_person_in_a_jacket([("bob", ["garment"]), ("carl", ["garment"])], ["no"],
                                                               deadline=Deadline(30.0))  # fmt: skip
        self.assertFailed(outcomes.NOT_FOUND, result)
        self.assertEqual(Deadline(30.0 - 2 * 20.0), action._search_deadline.resolve())  # the search kept time to ask
        self.assertEqual(1, len(self.asked))
        self.assertIn("the 1 I asked said no, and I ran out of time to ask more", result.message)

    def test_the_time_kept_to_ask(self):
        # 37y: the time to ask each person HERO may ask (2 of 20 s); none for a person by name
        action = find.Find()
        action._robot, action._attributes = self.robot, {"garment": "jacket"}
        self.robot.perception.people_to_ask_at_most, self.robot.perception.seconds_to_ask_a_person = 2, 20.0
        self.assertEqual(40.0, action._time_to_ask())
        action._attributes = None
        self.assertEqual(0.0, action._time_to_ask())

    def test_find_a_described_person_nobody_fits(self):
        """Pinned before area 10: a person search that fails is not_found, said and in the result"""
        action = find.Find()
        action._semantics = SimpleNamespace(object=SimpleNamespace(type="person", id=None, category=None),
                                            source_location=SimpleNamespace(id="kitchen"))
        action._knowledge = SimpleNamespace(location_rooms=["kitchen"])
        action._found_entity_designator = mock.Mock(resolve=mock.Mock(return_value=None))
        _searching(action, "not_found")
        result = self._run(action)
        self.assertFailed(outcomes.NOT_FOUND, result)
        self.assertEqual(" I couldn't find a person in the kitchen ", result.message)
        self.robot.speech.speak.assert_called_once_with(" I don't see anyone here. ")

    def test_find_says_whether_it_found_the_object_seen_before(self):
        """An anchor (3f): the world model kept the id only when this look saw that object again"""
        for found_id, said in [("apple-3", "I found the apple I saw before"),
                               ("apple-9", "The apple I saw before is not there, but I found another apple")]:
            action = find.Find()
            action._robot = mock.Mock()
            action._semantics = SimpleNamespace(object=SimpleNamespace(type="apple", id="apple-3", category=None),
                                                source_location=SimpleNamespace(id="dinner_table"))
            found = SimpleNamespace(uuid=found_id, etype="apple")
            action._found_entity_designator = mock.Mock(resolve=mock.Mock(return_value=found))
            _searching(action, "found")
            result = self._run(action)
            self.assertTrue(result.succeeded)
            self.assertIn(said, result.message)

    def _pick_up(self, machine_result, entity):
        action = pick_up.PickUp()
        action._fsm = _machine(machine_result)
        action._config_result.context = {"object": {"designator": mock.Mock(resolve=mock.Mock(return_value=entity))}}
        return self._run(action)

    def test_pick_up(self):
        self.assertFailed(outcomes.GRASP_FAILED, self._pick_up("failed", APPLE))
        self.assertFailed(outcomes.NOT_FOUND, self._pick_up("failed", None))
        self.assertFailed(outcomes.NOT_FOUND, self._pick_up("done", None))  # said success before
        self.assertTrue(self._pick_up("done", APPLE).succeeded)

    def test_place_no_longer_succeeds_when_it_failed(self):
        action = place.Place()
        arm = mock.Mock(occupied_by=APPLE)
        action.semantics = SimpleNamespace(arm=None, object=SimpleNamespace(type="apple"))
        action.context = SimpleNamespace(arm_designator=mock.Mock(resolve=mock.Mock(return_value=arm)),
                                         location=SimpleNamespace(id="cabinet"))
        with mock.patch.object(place, "PlaceSmachState", return_value=_machine("failed")), \
                mock.patch.object(place.robot_smach_states.util.designators, "Designator",
                                  return_value=mock.Mock(resolve=mock.Mock(return_value=APPLE))), \
                mock.patch.object(place.robot_smach_states.util.designators, "EdEntityDesignator"):
            self.assertFailed(outcomes.PLACE_FAILED, self._run(action))

    def _hand_over(self, taken, arm_parts=("handover_detector",), has_pose=True):
        action = hand_over.HandOver()
        arm = mock.Mock(occupied_by=APPLE, _arm=SimpleNamespace(parts={part: object() for part in arm_parts}))
        arm.handover_to_human.return_value = taken
        arm.has_joint_goal.return_value = has_pose
        self.hand_over_arm = arm
        action.semantics = SimpleNamespace(object=None, source_location=None,
                                           target_location=SimpleNamespace(id="operator"))
        action.context = SimpleNamespace(object=None, arm_designator=mock.Mock(resolve=mock.Mock(return_value=arm)))
        return self._run(action)

    def test_an_arm_without_hand_over_detector_or_pose_lets_go_after_a_wait(self):
        # another robot's arm (3d, Q5): it cannot feel the person take the object, and has no hand-over pose
        with mock.patch.object(hand_over, "WAIT_WITHOUT_HANDOVER_DETECTOR", 0.0), \
                mock.patch.object(hand_over.rospy, "sleep") as sleep:
            result = self._hand_over(taken=True, arm_parts=(), has_pose=False)
        self.assertTrue(result.succeeded)
        self.assertIn("Nobody took it", result.message)  # nothing could feel it
        self.hand_over_arm.handover_to_human.assert_not_called()
        self.hand_over_arm.send_joint_goal.assert_not_called()
        sleep.assert_called_once()

    def test_hand_over_succeeds_when_the_gripper_is_empty_and_says_when_nobody_took_it(self):
        result = self._hand_over(taken=False)  # always so in simulation: nobody pulls at the object
        self.assertTrue(result.succeeded)
        self.assertIn("Nobody took it", result.message)
        self.assertEqual(["apple-3"], [e.id for e in result.entities])
        self.assertNotIn("Nobody", self._hand_over(taken=True).message)

    def test_guide(self):
        action = guide.Guide()
        action._semantics = SimpleNamespace(target_location=SimpleNamespace(id="kitchen"))
        action._guide_state_machine = _machine("unreachable")
        self.assertFailed(outcomes.UNREACHABLE, self._run(action))

    def test_follow(self):
        action = follow.Follow()
        action._follow_sm = _machine("failed")
        action._goal = None
        action._target = SimpleNamespace(id="john")
        self.assertFailed(outcomes.PERSON_LOST, self._run(action))

    def test_navigate_to(self):
        action = navigate_to.NavigateTo()
        action._navigation_state_machine = _machine("unreachable")
        self.assertFailed(outcomes.UNREACHABLE, self._run(action))
        action._execute_result = ActionResult()
        action._navigation_state_machine = _machine("goal_not_defined")
        self.assertFailed(outcomes.UNREACHABLE, self._run(action))

    def test_questions_without_an_answer(self):
        self.robot.hmi.query.side_effect = hmi.TimeoutException("nothing heard")
        action = answer_question.AnswerQuestion()
        action._speech_data = SimpleNamespace(grammar="", grammar_target="T")
        self.assertFailed(outcomes.NO_ANSWER, self._run(action))
        action = tell_name_of_person.TellNameOfPerson()
        action._grammar = ""
        self.assertFailed(outcomes.NO_ANSWER, self._run(action))

    def _help(self, *heard):
        """A help request where the person answers `heard` in turn (None: silence)"""
        self.robot.hmi.query.reset_mock()
        self.robot.hmi.query.side_effect = [hmi.TimeoutException("nothing") if h is None else SimpleNamespace(sentence=h)
                                            for h in heard]
        action = ask_for_help.AskForHelp()
        action._sentence = "Could you open the dishwasher for me?"
        return self._run(action)

    def test_a_help_request_that_is_done_succeeds(self):
        for answer in ["done", "I did it!", "Okay.", "it is done"]:
            result = self._help(answer)
            self.assertTrue(result.succeeded, answer)
            self.assertEqual([], ask_for_help.AskForHelp().effects())  # the next step checks whether it happened

    def test_a_refused_help_request_is_not_possible(self):
        for answer in ["no", "I can't.", "I cannot do that"]:
            self.assertFailed(outcomes.NOT_POSSIBLE, self._help(answer))

    def test_a_help_request_nobody_answers_is_no_answer_after_two_windows_of_30_s(self):
        self.assertFailed(outcomes.NO_ANSWER, self._help(None, None))
        self.assertEqual([30.0, 30.0], [c[1]["timeout"] for c in self.robot.hmi.query.call_args_list])

    def test_an_answer_heard_in_the_second_window_counts(self):
        self.assertTrue(self._help(None, "done").succeeded)
        self.assertTrue(self._help("maybe", "yes").succeeded)  # not understood: HERO asks again
        self.assertFailed(outcomes.NO_ANSWER, self._help("maybe", "perhaps"))

    def test_the_help_grammar_holds_every_phrase(self):
        grammar = ask_for_help.grammar()
        for phrase in ask_for_help.DONE_PHRASES + ask_for_help.REFUSED_PHRASES:
            self.assertIn(phrase, grammar)

    def test_count_and_tell(self):
        action = count_and_tell.CountAndTell()
        action._count_state_machine = _machine("Aborted")
        self.assertFailed(outcomes.NOT_FOUND, self._run(action))

    def test_inspect(self):
        action = inspect_action.Inspect()
        action._entity_description = {"id": "cabinet"}
        with mock.patch.object(inspect_action, "entities_from_description", return_value=([], " No cabinet. ")):
            self.assertFailed(outcomes.NOT_POSSIBLE, self._run(action))

        action._execute_result = ActionResult()
        cabinet = mock.Mock(uuid="cabinet")
        with mock.patch.object(inspect_action, "entities_from_description", return_value=([cabinet], "")), \
                mock.patch.object(inspect_action.robot_smach_states.world_model, "Inspect",
                                  return_value=_machine("failed")), \
                mock.patch.object(inspect_action.robot_smach_states.util.designators, "EdEntityDesignator"):
            self.assertFailed(outcomes.UNREACHABLE, self._run(action))


def _description(type=None, category=None):
    return SimpleNamespace(type=type, category=category, id=None)


class TestNamesInSentences(unittest.TestCase):
    """How find and hand-over name an object in what they say (pinned before P4f gives them one naming function)"""

    def test_find_names_the_found_entity_by_its_type_else_the_description(self):
        for found, wanted, name in [(APPLE, _description("apple"), "apple"),
                                    (SimpleNamespace(uuid="x", etype=""), _description("apple"), "apple"),
                                    (None, _description(category="drink"), "drink"),
                                    (SimpleNamespace(uuid="x", etype="coke"), _description(category="drink"), "coke")]:
            action = find.Find()
            action._semantics = SimpleNamespace(object=wanted)
            action._found_entity_designator = mock.Mock(resolve=mock.Mock(return_value=found))
            self.assertEqual(name, action._found_name())

    def test_hand_over_names_the_held_entity_else_the_description_else_it(self):
        for held, wanted, earlier, name in [("apple", _description("coke"), None, "apple"),
                                            (None, _description("coke"), None, "coke"),
                                            (None, _description(category="drink"), None, "drink"),
                                            (None, _description("reference"), _description("banana"), "banana"),
                                            (None, _description("reference"), None, "object")]:
            action = hand_over.HandOver()
            action._held_name = held
            action.semantics = SimpleNamespace(object=wanted)
            action.context = SimpleNamespace(object=earlier)
            self.assertEqual(name, action._object_name())


class FakeTaskManager(object):
    """
    Runs given action results in order; an exception in the list is raised by its step. A step is (action class name,
    result) or (action class name, result, number of its recipe action).
    """

    def __init__(self, steps, configuration=None, unconfigured_action=None, unconfigured_step=0):
        self._steps = list(steps)
        self._configuration = configuration or ConfigurationResult(succeeded=True)
        self.unconfigured_action = unconfigured_action
        self.unconfigured_step = unconfigured_step
        self.last_action = None  # no action object: no effects to check
        self.running_step = 0

    def set_up_state_machine(self, recipe):
        return self._configuration

    @property
    def done(self):
        return not self._steps

    def get_next_action_name(self):
        return self._steps[0][0]

    def execute_next_action(self, deadline=None):
        step = self._steps.pop(0)
        result = step[1]
        self.running_step = step[2] if len(step) > 2 else 0
        if isinstance(result, Exception):
            raise result
        return result

    def clear(self):
        self._steps = []

    def request_preempt(self):
        self.clear()


@mock.patch("action_server.server.rospy.Service")
@mock.patch("action_server.server.actionlib.SimpleActionServer")
class TestServer(unittest.TestCase):
    GOAL = SimpleNamespace(recipe='{"actions": [{"action": "find"}]}')

    def test_a_wrong_attribute_source_configuration_stops_the_server_at_start(self, *_):
        from action_server.server import Server

        perception = SimpleNamespace(person_attribute_sources={"garment": "clip"})
        robot = SimpleNamespace(robot_name="hero", _arms={}, perception=perception)
        with self.assertRaisesRegex(ValueError, "Unknown attribute source 'clip'"):
            Server(robot)

    def _server(self, task_manager, held=None):
        from action_server.server import Server
        robot = SimpleNamespace(robot_name="hero", _arms={"left": arm_holding(held)})
        server = Server(robot)
        server._task_manager = task_manager
        return server

    def _result(self, server, how):
        (result,), _ = getattr(server._action_server, how).call_args
        return result

    def test_every_step_that_ran_has_an_outcome_and_the_task_ends_at_the_failed_one(self, *_):
        failed = ActionResult(message=" I could not pick up the apple. ", reason=outcomes.GRASP_FAILED)
        server = self._server(FakeTaskManager([("Find", ActionResult(succeeded=True, message="I found a apple")),
                                               ("PickUp", failed),
                                               ("HandOver", ActionResult(succeeded=True))]))
        server._add_action_cb(self.GOAL)
        result = self._result(server, "set_aborted")
        self.assertEqual(TaskResult.RESULT_TASK_EXECUTION_FAILED, result.result)
        self.assertEqual([("find", True, ""), ("pick-up", False, outcomes.GRASP_FAILED)],
                         [(o.action, o.succeeded, o.reason) for o in result.outcomes])
        self.assertEqual([], result.held)

    def test_every_outcome_names_its_recipe_action(self, *_):
        # Recipe: pick-up (set-up added a find before it), then hand-over (a drive added before it)
        server = self._server(FakeTaskManager([("Find", ActionResult(succeeded=True), 1),
                                               ("PickUp", ActionResult(succeeded=True), 1),
                                               ("NavigateTo", ActionResult(reason=outcomes.UNREACHABLE), 2),
                                               ("HandOver", ActionResult(succeeded=True), 2)]))
        server._add_action_cb(self.GOAL)
        result = self._result(server, "set_aborted")
        self.assertEqual([("find", 1), ("pick-up", 1), ("navigate-to", 2)],
                         [(o.action, o.step) for o in result.outcomes])

    def test_a_task_that_succeeds_reports_what_the_robot_holds(self, *_):
        server = self._server(FakeTaskManager([("PickUp", ActionResult(succeeded=True))]), held=APPLE)
        server._add_action_cb(self.GOAL)
        result = self._result(server, "set_succeeded")
        self.assertEqual(TaskResult.RESULT_SUCCEEDED, result.result)
        self.assertEqual([("left", "apple-3")], [(h.arm, h.entity.id) for h in result.held])

    def test_a_crash_is_an_outcome(self, *_):
        server = self._server(FakeTaskManager([("Place", RuntimeError("bug"))]))
        with self.assertRaises(RuntimeError):
            server._add_action_cb(self.GOAL)
        result = self._result(server, "set_aborted")
        self.assertEqual([("place", outcomes.CRASHED)], [(o.action, o.reason) for o in result.outcomes])

    def test_a_step_that_cannot_be_set_up_is_not_possible(self, *_):
        configuration = ConfigurationResult()
        configuration.message = " I do not know how to fly. "
        server = self._server(FakeTaskManager([], configuration, unconfigured_action="fly"))
        server._add_action_cb(self.GOAL)
        result = self._result(server, "set_aborted")
        self.assertEqual(TaskResult.RESULT_TASK_CONFIGURATION_FAILED, result.result)
        self.assertEqual([("fly", outcomes.NOT_POSSIBLE)], [(o.action, o.reason) for o in result.outcomes])

    def test_a_step_refused_at_set_up_keeps_its_reason(self, *_):
        configuration = ConfigurationResult()
        configuration.message = " My gripper is full. "
        configuration.reason = outcomes.GRIPPER_FULL
        server = self._server(FakeTaskManager([], configuration, unconfigured_action="pick-up", unconfigured_step=2))
        server._add_action_cb(self.GOAL)
        result = self._result(server, "set_aborted")
        self.assertEqual([("pick-up", outcomes.GRIPPER_FULL, 2)],
                         [(o.action, o.reason, o.step) for o in result.outcomes])
        held = [Holding(arm="left", entity=EntityRef(id="coke-1", type="coke"))]
        self.assertEqual("My gripper is full. I am holding the coke.", outcomes.report(result.outcomes, held))

    def test_missing_information_is_a_question_not_an_outcome(self, *_):
        configuration = ConfigurationResult()
        configuration.missing_field = "[0].object"
        configuration.message = " What should I find? "
        server = self._server(FakeTaskManager([], configuration))
        server._add_action_cb(self.GOAL)
        result = self._result(server, "set_aborted")
        self.assertEqual(TaskResult.RESULT_MISSING_INFORMATION, result.result)
        self.assertEqual([], result.outcomes)


if __name__ == "__main__":
    unittest.main()
