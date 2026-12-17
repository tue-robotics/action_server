"""
Facts and effects (increment 3c of LLM_PLANNING_DISCUSSION.md 5d, adr/0004, in tue_robocup challenge_gpsr/doc).

- A fact is a PDDL predicate with arguments; each predicate has a check against the robot and the world model.
- The actions declare their effects after they succeeded.
- The action server judges a step by its effects: false fails the step with the action's reason, unknown does not.

No robot and no roscore: the robot is a fake or the mock robot. How an arm senses a grasp is robot_skills' business
(Arm.sensed_holding, tested there); here the fake arm just answers.
"""
import os
import unittest
from types import SimpleNamespace
from unittest import mock

os.environ.setdefault("ROBOT_ENV", "impuls")

from action_server_msgs.msg import Fact as FactMsg  # noqa: E402
from robot_skills import get_robot  # noqa: E402
from robot_skills.arm.arms import GripperTypes  # noqa: E402
from robot_skills.arm.grasp_sensor import GripperMeasurement  # noqa: E402
from robot_skills import vlm  # noqa: E402

from action_server import facts, outcomes, step_limits  # noqa: E402
from action_server import server as server_module  # noqa: E402
from action_server.actions import find, hand_over, navigate_to, pick_up, place  # noqa: E402
from action_server.actions.action import ActionResult, ConfigurationResult  # noqa: E402
from action_server.facts import FALSE, TRUE, UNKNOWN, Fact, check_fact  # noqa: E402

APPLE = SimpleNamespace(uuid="apple-3", etype="apple")


def furniture(uuid, etype="furniture"):
    """A furniture entity 1 m in front of the map origin, 0.8 m high, as ED gives it"""
    import PyKDL as kdl
    import rospy
    from ed.entity import Entity
    from ed.shape import RightPrism

    hull = [kdl.Vector(-0.3, -0.3, 0), kdl.Vector(0.3, -0.3, 0), kdl.Vector(0.3, 0.3, 0), kdl.Vector(-0.3, 0.3, 0)]
    return Entity(uuid, etype, "map", kdl.Frame(kdl.Vector(1, 0, 0)), RightPrism(hull, 0.0, 0.8), {}, ["furniture"],
                  rospy.Time(0))  # fmt: skip


def robot_with_arm(holds=None, senses=GripperMeasurement.HOLDING, entity_in_world_model=True, vlm_checks=None):
    """
    A fake robot "hero" with one arm "arm_center" that records `holds` and whose sensors tell `senses`
    (GripperMeasurement.HOLDING, EMPTY or UNKNOWN; None for an arm that cannot sense a grasp at all). With vlm_checks
    ({question: "yes" | "no"}) it also has a head and Mockbot's VLM, and a fridge in its world model.
    """
    arm = SimpleNamespace(gripper=SimpleNamespace(occupied_by=holds))
    if senses is not None:
        arm.sensed_holding = lambda: senses
    public_arm = SimpleNamespace(_arm=arm)
    entities = {"apple-3": APPLE, "fridge": furniture("fridge", "fridge")}
    robot = SimpleNamespace(robot_name="hero", _arms={"arm_center": arm}, get_arm=mock.Mock(return_value=public_arm),
                            ed=SimpleNamespace(get_entity=lambda uuid: entities.get(uuid) if entity_in_world_model
                                               else None),
                            move_to_inspect_pose=mock.Mock(return_value=True))  # every robot (robot.Robot)  # fmt: skip
    if vlm_checks is not None:
        from robot_skills.mockbot import Vlm

        robot.head = mock.Mock()
        robot.vlm = Vlm("hero", None)
        robot.vlm.checks = dict(vlm_checks)
    return robot


class TestFact(unittest.TestCase):
    def test_a_fact_is_written_as_in_pddl(self):
        self.assertEqual("(holding arm_center apple-3)", str(Fact("holding", "arm_center", "apple-3")))
        self.assertEqual("(hand-empty arm_center)", str(Fact("hand-empty", "arm_center")))

    def test_a_fact_as_a_message(self):
        message = Fact("at", "apple-3", "dinner_table").to_msg(TRUE)
        self.assertEqual(("at", ["apple-3", "dinner_table"], FactMsg.STATE_TRUE),
                         (message.predicate, list(message.arguments), message.state))


class TestChecks(unittest.TestCase):
    HOLDING = Fact("holding", "arm_center", "apple-3")

    def test_holding_is_what_the_arm_senses_for_the_recorded_entity(self):
        self.assertEqual(TRUE, check_fact(self.HOLDING, robot_with_arm(holds=APPLE, senses=GripperMeasurement.HOLDING)))
        self.assertEqual(FALSE, check_fact(self.HOLDING, robot_with_arm(holds=APPLE, senses=GripperMeasurement.EMPTY)))
        self.assertEqual(UNKNOWN, check_fact(self.HOLDING,
                                             robot_with_arm(holds=APPLE, senses=GripperMeasurement.UNKNOWN)))

    def test_an_arm_that_cannot_sense_a_grasp_gives_unknown(self):
        self.assertEqual(UNKNOWN, check_fact(self.HOLDING, robot_with_arm(holds=APPLE, senses=None)))

    def test_not_recorded_is_not_holding(self):
        self.assertEqual(FALSE, check_fact(self.HOLDING, robot_with_arm(holds=None)))

    def test_a_false_holding_clears_the_arms_record(self):
        robot = robot_with_arm(holds=APPLE)
        facts.correct_records(self.HOLDING, robot)
        self.assertIsNone(robot._arms["arm_center"].gripper.occupied_by)
        robot = robot_with_arm(holds=APPLE)
        facts.correct_records(Fact("at", "apple-3", "dinner_table"), robot)  # no correction for this predicate
        self.assertIs(APPLE, robot._arms["arm_center"].gripper.occupied_by)

    def test_hand_empty(self):
        self.assertEqual(TRUE, check_fact(Fact("hand-empty", "arm_center"), robot_with_arm(holds=None)))
        self.assertEqual(FALSE, check_fact(Fact("hand-empty", "arm_center"), robot_with_arm(holds=APPLE)))
        self.assertEqual(UNKNOWN, check_fact(Fact("hand-empty", "left_arm"), robot_with_arm()))

    def test_at_and_robot_at(self):
        self.assertEqual(TRUE, check_fact(Fact("at", "apple-3", "dinner_table"), robot_with_arm()))
        self.assertEqual(FALSE, check_fact(Fact("at", "apple-3", "dinner_table"),
                                           robot_with_arm(entity_in_world_model=False)))
        self.assertEqual(TRUE, check_fact(Fact("robot-at", "dinner_table"), robot_with_arm()))

    def test_a_fact_without_a_check_or_a_check_that_fails_is_unknown(self):
        self.assertEqual(UNKNOWN, check_fact(Fact("on", "apple-3", "dinner_table"), robot_with_arm()))
        broken = SimpleNamespace(_arms={}, ed=SimpleNamespace(get_entity=mock.Mock(side_effect=IOError("no ED"))))
        self.assertEqual(UNKNOWN, check_fact(Fact("at", "apple-3", "dinner_table"), broken))

    def test_on_the_mock_robot(self):
        robot = get_robot("mockbot")
        arm = robot.get_arm(required_gripper_types=[GripperTypes.GRASPING])
        name = facts.arm_name_of(robot, arm)
        self.assertIn(name, robot._arms)
        arm.occupied_by = APPLE
        self.assertEqual(FALSE, check_fact(Fact("hand-empty", name), robot))
        # mockbot's arm has no sensors for a grasp: unknown
        self.assertEqual(UNKNOWN, check_fact(Fact("holding", name, "apple-3"), robot))


class TestDeclaredEffects(unittest.TestCase):
    """What each action promises after it succeeded"""

    def setUp(self):
        self.robot = robot_with_arm()
        self.public_arm = self.robot.get_arm()

    def test_pick_up(self):
        action = pick_up.PickUp()
        action._robot = self.robot
        action._fsm = mock.Mock(execute=mock.Mock(return_value="done"))
        action._config_result.context = {"object": {"designator": mock.Mock(resolve=mock.Mock(return_value=APPLE))},
                                         "arm-designator": mock.Mock(resolve=mock.Mock(return_value=self.public_arm))}
        action._start()
        self.assertEqual([Fact("holding", "arm_center", "apple-3")], action.effects())
        self.assertEqual(outcomes.GRASP_FAILED, action.EFFECT_NOT_REACHED_REASON)

    def test_place(self):
        action = place.Place()
        action._robot = self.robot
        self.public_arm.occupied_by = APPLE
        action.semantics = SimpleNamespace(arm=None, object=SimpleNamespace(type="apple"))
        action.context = SimpleNamespace(arm_designator=mock.Mock(resolve=mock.Mock(return_value=self.public_arm)),
                                         location=SimpleNamespace(id="cabinet"))
        with mock.patch.object(place, "PlaceSmachState",
                               return_value=mock.Mock(execute=mock.Mock(return_value="done"))), \
                mock.patch.object(place.robot_smach_states.util.designators, "Designator",
                                  return_value=mock.Mock(resolve=mock.Mock(return_value=APPLE))), \
                mock.patch.object(place.robot_smach_states.util.designators, "EdEntityDesignator"):
            action._start()
        self.assertEqual([Fact("hand-empty", "arm_center")], action.effects())
        self.assertEqual(outcomes.PLACE_FAILED, action.EFFECT_NOT_REACHED_REASON)

    def test_hand_over(self):
        action = hand_over.HandOver()
        action._robot = mock.MagicMock()
        action._robot._arms = self.robot._arms
        self.public_arm.occupied_by = APPLE
        self.public_arm.handover_to_human = mock.Mock(return_value=True)
        self.public_arm.has_joint_goal = mock.Mock(return_value=True)
        self.public_arm._arm.parts = {"handover_detector": object()}
        for method in ("send_joint_goal", "wait_for_motion_done", "send_gripper_goal", "reset"):
            setattr(self.public_arm, method, mock.Mock())
        action.semantics = SimpleNamespace(object=None, source_location=None,
                                           target_location=SimpleNamespace(id="operator"))
        action.context = SimpleNamespace(object=None,
                                         arm_designator=mock.Mock(resolve=mock.Mock(return_value=self.public_arm)))
        action._start()
        self.assertEqual([Fact("hand-empty", "arm_center")], action.effects())

    def test_navigate_to(self):
        action = navigate_to.NavigateTo()
        action._robot = mock.MagicMock()
        action._target_name = "dinner_table"
        action._navigation_state_machine = mock.Mock(execute=mock.Mock(return_value="arrived"))
        action._start()
        self.assertEqual([Fact("robot-at", "dinner_table")], action.effects())

    def test_find(self):
        action = find.Find()
        action._robot = mock.MagicMock()
        action._semantics = SimpleNamespace(object=SimpleNamespace(type="apple", id=None, category=None),
                                            source_location=SimpleNamespace(id="dinner_table"))
        action._found_entity_designator = mock.Mock(resolve=mock.Mock(return_value=APPLE))
        action._find_state_machines = [mock.Mock(execute=mock.Mock(return_value="found"))]
        action._search_places = [("dinner_table", None)]
        action._start()
        self.assertEqual([Fact("at", "apple-3", "dinner_table")], action.effects())

    def test_a_failed_step_promises_nothing(self):
        action = navigate_to.NavigateTo()
        action._robot = mock.MagicMock()
        action._target_name = "dinner_table"
        action._navigation_state_machine = mock.Mock(execute=mock.Mock(return_value="unreachable"))
        action._start()
        self.assertEqual([], action.effects())


class OneStepTaskManager(object):
    """Runs one step: an action whose result and effects are given"""

    def __init__(self, action_name, result, effects, reason=outcomes.GRASP_FAILED):
        self._steps = [(action_name, result)]
        self.last_action = SimpleNamespace(effects=lambda: list(effects), EFFECT_NOT_REACHED_REASON=reason)
        self.unconfigured_action = None
        self.unconfigured_step = 0
        self.running_step = 0

    def set_up_state_machine(self, recipe):
        return ConfigurationResult(succeeded=True)

    @property
    def done(self):
        return not self._steps

    def get_next_action_name(self):
        return self._steps[0][0]

    def execute_next_action(self, deadline=None):
        return self._steps.pop(0)[1]

    def clear(self):
        self._steps = []

    def request_preempt(self):
        self.clear()


class TestVlmFacts(unittest.TestCase):
    """Facts the robot's VLM judges (LLM_PLANNING_DISCUSSION.md 37l): (open ?entity)"""

    OPEN = Fact("open", "fridge")

    def test_the_vlms_answer_is_the_facts_state(self):
        for answer, state in [("yes", TRUE), ("no", FALSE)]:
            robot = robot_with_arm(vlm_checks={"is the fridge open?": answer})
            self.assertEqual(state, check_fact(self.OPEN, robot))
        self.assertEqual(UNKNOWN, check_fact(self.OPEN, robot_with_arm(vlm_checks={})))  # the VLM cannot tell

    def test_the_robot_looks_at_the_entity_then_asks_about_it(self):
        robot = robot_with_arm(vlm_checks={"is the fridge open?": "yes"})
        order, answer = [], robot.vlm.check.side_effect
        robot.move_to_inspect_pose.side_effect = lambda *args, **kwargs: order.append("pose") or True
        robot.head.look_at_point.side_effect = lambda *args, **kwargs: order.append("look")
        robot.head.wait_for_motion_done.side_effect = lambda *args, **kwargs: order.append("wait")
        robot.vlm.check.side_effect = lambda *args, **kwargs: order.append("check") or answer(*args, **kwargs)
        self.assertEqual(TRUE, check_fact(self.OPEN, robot))
        self.assertEqual(["pose", "look", "wait", "check"], order)  # area 11: the robot's own pose for a high area
        looked_at = robot.head.look_at_point.call_args[0][0]
        self.assertEqual(((1.0, 0.0, 0.4), "map"), (tuple(looked_at.vector), looked_at.header.frame_id))  # its middle
        (question, entity), options = robot.vlm.check.call_args
        self.assertEqual(("is the fridge open?", "fridge"), (question, entity.uuid))
        self.assertEqual("the fridge", options["subject"])  # D2: the prompt's subject has the question's name

    def test_an_entity_the_world_model_lacks_or_without_a_name_is_unknown_without_asking(self):
        # D1: an answer about whatever the camera sees would be about something else
        robot = robot_with_arm(entity_in_world_model=False, vlm_checks={"is the fridge open?": "no"})
        self.assertEqual(UNKNOWN, check_fact(self.OPEN, robot))
        # D3: a door typed waypoint, or a segmented object with a generated id and no type, has no name
        for uuid, etype in [("entry_door", "waypoint"), ("4235a1c9e0f94c2a", "")]:
            robot = robot_with_arm(vlm_checks={})
            robot.ed = SimpleNamespace(get_entity=lambda uuid, u=uuid, t=etype: furniture(u, t))
            self.assertEqual(UNKNOWN, check_fact(Fact("open", uuid), robot), uuid)
            robot.vlm.check.assert_not_called()
            robot.head.look_at_point.assert_not_called()

    def test_a_look_that_does_not_arrive_leaves_the_answer_to_what_the_camera_shows(self):
        """D7: the head did not get there in time; the question is still asked, about the entity where the camera
        sees it now (robot.vlm projects it into the picture; out of view is unknown there, test_vlm_part)"""
        robot = robot_with_arm(vlm_checks={"is the fridge open?": "no"})
        robot.head.wait_for_motion_done.return_value = False
        self.assertEqual(FALSE, check_fact(self.OPEN, robot))
        robot.vlm.check.return_value = None
        robot.vlm.check.side_effect = lambda *args, **kwargs: vlm.CheckResult.unknown("fridge is not in view")
        self.assertEqual(UNKNOWN, check_fact(self.OPEN, robot))

    def test_a_fact_with_another_number_of_arguments_than_its_question_is_not_asked(self):
        """D7: (open fridge kitchen) asked about the fridge and dropped the kitchen; (open) raised"""
        for fact in (Fact("open"), Fact("open", "fridge", "kitchen")):
            robot = robot_with_arm(vlm_checks={"is the fridge open?": "yes"})
            with mock.patch("action_server.facts.rospy.logerr") as logerr:
                self.assertEqual(UNKNOWN, facts.check_by_vlm(robot, fact.predicate, *fact.arguments), str(fact))
            robot.vlm.check.assert_not_called()
            logerr.assert_called_once()

    def test_a_robot_without_a_head_asks_about_what_it_sees(self):
        robot = robot_with_arm(vlm_checks={"is the fridge open?": "yes"})
        del robot.head
        self.assertEqual(TRUE, check_fact(self.OPEN, robot))

    def test_the_look_and_the_question_share_the_time_limit(self):
        robot = robot_with_arm(vlm_checks={"is the fridge open?": "yes"})
        check_fact(self.OPEN, robot, timeout=20.0)
        self.assertLessEqual(robot.vlm.check.call_args[1]["timeout"], 20.0)
        robot = robot_with_arm(vlm_checks={"is the fridge open?": "yes"})
        with mock.patch("robot_skills.util.deadline.robot_time", side_effect=[0.0, 25.0]):  # the look took it all
            self.assertEqual(UNKNOWN, check_fact(self.OPEN, robot, timeout=20.0))
        robot.vlm.check.assert_not_called()

    def test_furniture_is_named_by_its_id(self):
        robot = robot_with_arm(vlm_checks={"is the kitchen cabinet open?": "yes"})
        robot.ed = SimpleNamespace(get_entity=lambda uuid: furniture("kitchen_cabinet"))
        self.assertEqual(TRUE, check_fact(Fact("open", "kitchen_cabinet"), robot))

    def test_a_robot_without_a_vlm_cannot_tell(self):
        self.assertEqual(UNKNOWN, check_fact(self.OPEN, robot_with_arm()))

    def test_every_vlm_fact_has_a_check_and_a_sentence_when_false(self):
        for predicate in facts.VLM_QUESTIONS:
            self.assertIn(predicate, facts.CHECKS)
            self.assertIn(predicate, facts.FALSE_EFFECT_SENTENCES)
        self.assertEqual(set(facts.CHECKS), set(facts.FALSE_EFFECT_SENTENCES))


@mock.patch("action_server.server.rospy.Service")
@mock.patch("action_server.server.actionlib.SimpleActionServer")
class TestJudgingByEffects(unittest.TestCase):
    GOAL = SimpleNamespace(recipe='{"actions": [{"action": "pick-up"}]}')
    HOLDING = Fact("holding", "arm_center", "apple-3")

    def _run(self, effects, how, **robot_readings):
        """Run one pick-up step that says it succeeded; returns (its outcome, what the task result says is held)"""
        self.robot = robot_with_arm(holds=APPLE, **robot_readings)
        server = server_module.Server(self.robot)
        server._task_manager = OneStepTaskManager(
            "PickUp", ActionResult(succeeded=True, message="I picked up the apple."), effects)
        server._add_action_cb(self.GOAL)
        (result,), _ = getattr(server._action_server, how).call_args
        return result.outcomes[0], result.held

    def test_a_false_effect_fails_the_step_and_corrects_the_record(self, *_):
        outcome, held = self._run([self.HOLDING], "set_aborted", senses=GripperMeasurement.EMPTY)
        self.assertEqual((False, outcomes.GRASP_FAILED), (outcome.succeeded, outcome.reason))
        self.assertEqual(facts.FALSE_EFFECT_SENTENCES["holding"], outcome.message)
        self.assertEqual([("holding", FALSE)], [(e.predicate, e.state) for e in outcome.effects])
        # what was sensed wins: the report no longer says the robot holds the apple
        self.assertEqual([], held)
        self.assertIn("I am not holding anything", outcomes.report([outcome], held))

    def test_an_unknown_effect_leaves_the_success_and_the_record(self, *_):
        outcome, held = self._run([self.HOLDING], "set_succeeded", senses=GripperMeasurement.UNKNOWN)
        self.assertTrue(outcome.succeeded)
        self.assertEqual([("holding", UNKNOWN)], [(e.predicate, e.state) for e in outcome.effects])
        self.assertEqual(["apple-3"], [h.entity.id for h in held])

    def test_a_vlm_fact_found_false_fails_the_step(self, *_):
        """A step that promised (open fridge) fails when the VLM sees it closed; unknown leaves it standing"""
        opened = Fact("open", "fridge")
        outcome, _ = self._run([opened], "set_aborted", vlm_checks={"is the fridge open?": "no"})
        self.assertEqual((False, facts.FALSE_EFFECT_SENTENCES["open"]), (outcome.succeeded, outcome.message))
        self.assertEqual([("open", FALSE)], [(e.predicate, e.state) for e in outcome.effects])
        outcome, _ = self._run([opened], "set_succeeded", vlm_checks={})
        self.assertEqual([("open", UNKNOWN)], [(e.predicate, e.state) for e in outcome.effects])

    def test_each_effect_is_checked_within_the_effect_check_limit(self, *_):
        # review r3 F9: the server gives every check of an effect the "effect-check" step limit (a VLM fact: look, ask)
        with mock.patch.object(server_module, "check_fact", return_value=TRUE) as check:
            self._run([self.HOLDING], "set_succeeded")
        self.assertEqual(step_limits.step_time_limit("effect-check"), check.call_args[0][2])

    def test_a_cancel_during_an_effect_check_ends_the_task_cancelled_and_the_server_takes_the_next(self, *_):
        # area 11: the check runs in the server's thread within its limit; a cancel then stops the task after it
        self.robot = robot_with_arm(holds=APPLE)
        server = server_module.Server(self.robot)

        def checked_while_cancelled(fact, robot, limit):
            server._cancel()
            return TRUE

        server._task_manager = OneStepTaskManager("PickUp", ActionResult(succeeded=True, message="Picked up."),
                                                  [self.HOLDING])  # fmt: skip
        with mock.patch.object(server_module, "check_fact", side_effect=checked_while_cancelled):
            server._add_action_cb(self.GOAL)
        (result,), _ = server._action_server.set_preempted.call_args
        self.assertEqual(outcomes.CANCELLED, result.outcomes[-1].reason)
        self.assertFalse(server._is_busy())
        server._task_manager = OneStepTaskManager("PickUp", ActionResult(succeeded=True, message="Picked up."), [])
        server._add_action_cb(self.GOAL)  # the next task runs
        server._action_server.set_succeeded.assert_called()

    def test_true_effects_are_listed(self, *_):
        outcome, _ = self._run([self.HOLDING], "set_succeeded")
        self.assertEqual([(["arm_center", "apple-3"], TRUE)], [(list(e.arguments), e.state) for e in outcome.effects])


if __name__ == "__main__":
    unittest.main()
