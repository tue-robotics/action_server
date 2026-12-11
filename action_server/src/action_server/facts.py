"""
Facts about the world, and how the robot checks them (LLM_PLANNING_DISCUSSION.md 5d, decision 25, and adr/0004 in
tue_robocup challenge_gpsr/doc).

A fact is a PDDL predicate with its arguments, written as in PDDL: `(holding arm_center apple-3)`. Every action
declares its effects: the facts that must hold after it succeeded. After a step that says it succeeded, the action
server checks those facts against the robot and the world model; a fact found false makes the step fail, a fact the
robot cannot tell about is unknown and leaves the step's own result standing.

Predicates and the evidence each is checked with:

    (holding ?arm ?entity)  the arm records the entity, and the arm's own sensors tell it holds something
                            (robot_skills Arm.sensed_holding: HERO the finger opening and the grasp's weight, AMIGO its
                            grasp sensor, an arm without sensors unknown)
    (hand-empty ?arm)       the arm records no object; a physical check comes with perception, as (on ?entity ?place)
    (robot-at ?place)       the navigation arrived, which since increment 3b means the local planner reached its goal;
                            not checked a second time
    (at ?entity ?place)     the entity is in the world model
    (open ?entity)          the robot looks at the middle of the entity and asks its vision-language model "is the
                            <entity> open?" (robot.vlm.check; LLM_PLANNING_DISCUSSION.md 37l): yes TRUE, no FALSE;
                            unknown, a robot without a VLM, an entity the world model lacks or that cannot be named
                            UNKNOWN. Facts the VLM judges are listed in VLM_QUESTIONS.

The names follow PDDL (`hand-empty` as in the classic blocks world), so that a PDDL planner can use the same facts
later (order of work, item 7). Nothing here depends on a particular robot: what a robot can sense comes from its
robot_skills parts, and a robot that cannot tell gives UNKNOWN.
"""
from collections import namedtuple

import functools
import string

import rospy
from action_server_msgs.msg import Fact as FactMsg
from robocup_knowledge import load_knowledge
from robot_skills import vlm
from robot_skills.arm.grasp_sensor import GripperMeasurement
from robot_skills.util.deadline import Deadline
from robot_smach_states.util.entity_descriptions import spoken_name
from robot_smach_states.world_model.world_model import look_at_segmentation_area

UNKNOWN = FactMsg.STATE_UNKNOWN
TRUE = FactMsg.STATE_TRUE
FALSE = FactMsg.STATE_FALSE
#: The states as words, for logs
STATE_NAMES = {UNKNOWN: "unknown", TRUE: "true", FALSE: "false"}

#: What the robot says when an effect of a step turned out false, per predicate
FALSE_EFFECT_SENTENCES = {
    "holding": "I tried to pick it up, but my gripper is empty.",
    "hand-empty": "I tried to let go of it, but I am still holding it.",
    "robot-at": "I did not get there.",
    "at": "What I found is no longer there.",
    "open": "I see that it is not open.",
}

#: The facts a vision-language model judges, as the yes-or-no question it is asked: predicate -> question, with {0},
#: {1}, ... the names of the fact's arguments (entity_descriptions.spoken_name); yes means the fact holds. A new
#: predicate the VLM can judge is one line here. The first argument is the entity the robot looks at and the question
#: is about.
VLM_QUESTIONS = {
    "open": "is the {0} open?",
}


class Fact(namedtuple("Fact", ["predicate", "arguments"])):
    """
    One statement about the world: a PDDL predicate and its arguments.

    Example: Fact("holding", "arm_center", "apple-3") is written "(holding arm_center apple-3)"
    """

    def __new__(cls, predicate, *arguments):
        return super(Fact, cls).__new__(cls, predicate, tuple(str(a) for a in arguments))

    def __str__(self):
        return "({})".format(" ".join((self.predicate,) + self.arguments))

    def to_msg(self, state):
        """
        This fact as a message, with what the check found.

        Example: Fact("hand-empty", "arm_center").to_msg(TRUE) -> Fact(predicate="hand-empty",
        arguments=["arm_center"], state=STATE_TRUE)
        """
        return FactMsg(predicate=self.predicate, arguments=list(self.arguments), state=state)


def arm_name_of(robot, public_arm):
    """
    The name of an arm of the robot, from the arm a skill uses.

    Example: HERO's only arm -> "arm_center"; None when the arm is not one of the robot's

    :param robot: robot_skills.Robot
    :param public_arm: robot_skills.arm.arms.PublicArm (what get_arm and arm designators return)
    :return: str or None
    """
    inner_arm = getattr(public_arm, "_arm", public_arm)
    # robot_skills lists all arms only in the private `_arms` (`arms` is deprecated, get_arm picks one arm)
    for name, arm in robot._arms.items():
        if arm is inner_arm:
            return name
    return None


def check_holding(robot, arm_name, entity_id):
    """
    (holding ?arm ?entity): the arm records the entity, and the arm's sensors tell it holds something
    (robot_skills Arm.sensed_holding, which knows the robot's sensors and calibration).

    Example: HERO after picking up apple-3 -> TRUE; its gripper closed on nothing -> FALSE; an arm that cannot sense a
    grasp -> UNKNOWN

    :return: TRUE, FALSE or UNKNOWN
    """
    arm = robot._arms.get(arm_name)
    if arm is None:
        return UNKNOWN
    recorded = getattr(arm.gripper, "occupied_by", None)
    if recorded is None or recorded.uuid != entity_id:
        return FALSE
    sensed_holding = getattr(arm, "sensed_holding", None)
    if sensed_holding is None:
        return UNKNOWN
    return {GripperMeasurement.HOLDING: TRUE, GripperMeasurement.EMPTY: FALSE}.get(sensed_holding(), UNKNOWN)


def check_hand_empty(robot, arm_name):
    """(hand-empty ?arm): the arm records no object. :return: TRUE, FALSE or UNKNOWN"""
    arm = robot._arms.get(arm_name)
    if arm is None:
        return UNKNOWN
    return TRUE if getattr(arm.gripper, "occupied_by", None) is None else FALSE


def check_robot_at(robot, place):
    """
    (robot-at ?place): the evidence is the navigation itself, which reports arriving only when the local planner
    reached its goal (since increment 3b); a second, geometric test would need the meaning of every kind of goal area.

    :return: TRUE
    """
    return TRUE


def check_at(robot, entity_id, place):
    """(at ?entity ?place): the entity is still in the world model. :return: TRUE or FALSE"""
    return TRUE if robot.ed.get_entity(uuid=entity_id) is not None else FALSE


def check_by_vlm(robot, predicate, *entity_ids, timeout=None):
    """
    A fact of VLM_QUESTIONS: the robot looks at the middle of the first entity and asks its vision-language model
    whether the fact holds (robot.vlm.check, the entity's region shown with its surroundings; an entity it cannot show
    is unknown).

    Example: check_by_vlm(hero, "open", "fridge") asks "is the fridge open?" -> TRUE when the VLM answers yes

    :param timeout: seconds for the look and the question together; None for the head's and the model's own limits
    :return: TRUE (yes), FALSE (no), or UNKNOWN: the VLM cannot tell or could not be asked, the robot has no VLM, or an
        entity is not in the world model or has no name
    """
    vlm_part = getattr(robot, "vlm", None)
    if vlm_part is None:
        return UNKNOWN
    wanted = _argument_count(VLM_QUESTIONS[predicate])
    if len(entity_ids) != wanted:
        rospy.logerr("Fact ({} {}): not checked, '{}' takes {} argument(s), not {}".format(
            predicate, " ".join(entity_ids), predicate, wanted, len(entity_ids)))  # fmt: skip
        return UNKNOWN
    entities = [robot.ed.get_entity(uuid=entity_id) for entity_id in entity_ids]
    names = [spoken_name(entity, _knowledge()) if entity is not None else None for entity in entities]
    if None in names:
        rospy.logwarn("Fact ({} {}): not checked, {} not in the world model or without a name".format(
            predicate, " ".join(entity_ids), entity_ids[names.index(None)]))  # fmt: skip
        return UNKNOWN
    question = VLM_QUESTIONS[predicate].format(*names)
    deadline = Deadline.never() if timeout is None else Deadline.in_seconds(timeout)
    if hasattr(robot, "head"):  # a robot without a head asks about what its camera sees
        look_at_segmentation_area(robot, entities[0], height=0.5)
    if deadline.passed():
        rospy.logwarn("Fact ({} {}): no time left to ask after looking".format(predicate, " ".join(entity_ids)))
        return UNKNOWN
    result = vlm_part.check(question, entities[0], subject="the {}".format(names[0]), timeout=deadline.timeout())
    rospy.loginfo("Fact ({} {}): the VLM answers {} to '{}'{}".format(
        predicate, " ".join(entity_ids), result.answer, question,
        " ({})".format(result.failure) if result.failure else ""))  # fmt: skip
    return {True: TRUE, False: FALSE}.get(vlm.truth(result.answer), UNKNOWN)


def _argument_count(question):
    """
    How many arguments a question of VLM_QUESTIONS takes: its numbered places {0}, {1}, ...

    >>> _argument_count("is the {0} on the {1}?")
    2
    """
    return len({int(field) for _, field, _, _ in string.Formatter().parse(question) if field})


# lru_cache keeps what the function returned and gives it back on every later call: the knowledge is read from file
# once, at the first VLM fact, not at import (a module that only checks other facts never needs it)
@functools.lru_cache(maxsize=1)
def _knowledge():
    """The environment's knowledge (ROBOT_ENV), which names the entities in the questions"""
    return load_knowledge("common")


def _vlm_check(predicate):
    def check(robot, *entity_ids, timeout=None):
        return check_by_vlm(robot, predicate, *entity_ids, timeout=timeout)

    check.__doc__ = "({} ...): {}".format(predicate, check_by_vlm.__doc__.strip().splitlines()[0])
    return check


#: The check of each predicate: function(robot, *arguments) -> TRUE, FALSE or UNKNOWN
CHECKS = {
    "holding": check_holding,
    "hand-empty": check_hand_empty,
    "robot-at": check_robot_at,
    "at": check_at,
}
CHECKS.update({predicate: _vlm_check(predicate) for predicate in VLM_QUESTIONS})


def forget_held_entity(robot, arm_name, entity_id):
    """The arm records an entity that it does not hold: clear the record, so that it counts as empty again"""
    arm = robot._arms.get(arm_name)
    if arm is not None and getattr(arm.gripper, "occupied_by", None) is not None:
        rospy.logwarn("{} does not hold {} after all: clearing its record".format(arm_name, entity_id))
        arm.gripper.occupied_by = None


#: What the robot's records must change when a fact is found false: function(robot, *arguments). Sensing wins over
#: what was recorded, but only for a false fact; an unknown fact changes nothing.
CORRECTIONS_WHEN_FALSE = {
    "holding": forget_held_entity,
}


def correct_records(fact, robot):
    """
    Make the robot's records agree with a fact that was found false.

    Example: (holding arm_center apple-3) false -> the arm no longer records apple-3

    :param fact: Fact that was checked and found FALSE
    :param robot: robot_skills.Robot
    """
    correction = CORRECTIONS_WHEN_FALSE.get(fact.predicate)
    if correction is not None:
        correction(robot, *fact.arguments)


def check_fact(fact, robot, timeout=None):
    """
    Check one fact against the robot and the world model.

    Example: check_fact(Fact("hand-empty", "arm_center"), hero) -> TRUE after a place that let go of the object

    :param fact: Fact
    :param robot: robot_skills.Robot
    :param timeout: seconds a check that takes time may use (a VLM fact: the look and the question); None for no limit
    :return: TRUE, FALSE or UNKNOWN (also for a predicate without a check, or a check that failed)
    """
    check = CHECKS.get(fact.predicate)
    if check is None:
        rospy.logwarn("No check for the fact {}".format(fact))
        return UNKNOWN
    try:
        if fact.predicate in VLM_QUESTIONS:
            return check(robot, *fact.arguments, timeout=timeout)
        return check(robot, *fact.arguments)
    except Exception as e:  # a check that cannot run says nothing about the world
        rospy.logerr("Checking {} failed: {}".format(fact, e))
        return UNKNOWN
