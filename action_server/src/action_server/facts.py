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

The names follow PDDL (`hand-empty` as in the classic blocks world), so that a PDDL planner can use the same facts
later (order of work, item 7). Nothing here depends on a particular robot: what a robot can sense comes from its
robot_skills parts, and a robot that cannot tell gives UNKNOWN.
"""
from collections import namedtuple

import rospy
from action_server_msgs.msg import Fact as FactMsg
from robot_skills.arm.grasp_sensor import GripperMeasurement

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


#: The check of each predicate: function(robot, *arguments) -> TRUE, FALSE or UNKNOWN
CHECKS = {
    "holding": check_holding,
    "hand-empty": check_hand_empty,
    "robot-at": check_robot_at,
    "at": check_at,
}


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


def check_fact(fact, robot):
    """
    Check one fact against the robot and the world model.

    Example: check_fact(Fact("hand-empty", "arm_center"), hero) -> TRUE after a place that let go of the object

    :param fact: Fact
    :param robot: robot_skills.Robot
    :return: TRUE, FALSE or UNKNOWN (also for a predicate without a check, or a check that failed)
    """
    check = CHECKS.get(fact.predicate)
    if check is None:
        rospy.logwarn("No check for the fact {}".format(fact))
        return UNKNOWN
    try:
        return check(robot, *fact.arguments)
    except Exception as e:  # a check that cannot run says nothing about the world
        rospy.logerr("Checking {} failed: {}".format(fact, e))
        return UNKNOWN
