"""
What came of the steps of a task, and what the robot says about it afterwards.

Every step that runs gets an outcome (`action_server_msgs/StepOutcome`): whether it succeeded, the reason when it did
not, and the entities it found or handled. The reasons are a closed list, defined once in the message, so that a
planner can act on them ("not found": look somewhere else; "cancelled": stop). Terms: challenge_gpsr/doc/GLOSSARY.md in
tue_robocup (Outcome, Reason).

Example: "bring me an apple from the dinner table" runs find, pick-up, navigate-to and hand-over. When the grasp fails,
the task ends with two outcomes

    find     succeeded                  entities [apple-3 (apple)]   "I found an apple"
    pick-up  failed, grasp_failed       entities [apple-3 (apple)]   "I could not pick up the apple."

and the report is "I found an apple. I could not pick up the apple. I am not holding anything."

The shape follows the ROS convention for the result of an action: a terminal status plus an error code from a fixed
list in the message, as actionlib's GoalStatus (SUCCEEDED, ABORTED, PREEMPTED) with the result codes of move_base_flex
(e.g. NO_PATH_FOUND, PAT_EXCEEDED, CANCELED) or MoveIt's MoveItErrorCodes. Those lists are per skill (driving,
planning a motion); there is no standard list for the steps of a task, so the reasons are ours, kept at the level a
task planner can act on. In actionlib terms: `cancelled` is PREEMPTED, every other reason is ABORTED.
"""
from action_server_msgs.msg import EntityRef, Holding, SearchedPlace, StepOutcome

NOT_FOUND = StepOutcome.REASON_NOT_FOUND
PERCEPTION_FAILED = StepOutcome.REASON_PERCEPTION_FAILED
UNREACHABLE = StepOutcome.REASON_UNREACHABLE
GRASP_FAILED = StepOutcome.REASON_GRASP_FAILED
PLACE_FAILED = StepOutcome.REASON_PLACE_FAILED
GRIPPER_FULL = StepOutcome.REASON_GRIPPER_FULL
PERSON_LOST = StepOutcome.REASON_PERSON_LOST
NO_ANSWER = StepOutcome.REASON_NO_ANSWER
NOT_POSSIBLE = StepOutcome.REASON_NOT_POSSIBLE
TIMEOUT = StepOutcome.REASON_TIMEOUT
CANCELLED = StepOutcome.REASON_CANCELLED
CRASHED = StepOutcome.REASON_CRASHED

#: Every reason, in the order of the message
REASONS = (NOT_FOUND, PERCEPTION_FAILED, UNREACHABLE, GRASP_FAILED, PLACE_FAILED, GRIPPER_FULL, PERSON_LOST, NO_ANSWER, NOT_POSSIBLE,
           TIMEOUT, CANCELLED, CRASHED)

#: What the robot says about a failed step when the action itself said nothing about it
REASON_SENTENCES = {
    NOT_FOUND: "I could not find what I was looking for.",
    PERCEPTION_FAILED: "I could not see properly: my camera or my recognition failed.",
    UNREACHABLE: "I could not get there.",
    GRASP_FAILED: "I could not grasp it.",
    PLACE_FAILED: "I could not put it down.",
    GRIPPER_FULL: "My gripper is full.",
    PERSON_LOST: "I lost the person.",
    NO_ANSWER: "I did not get an answer.",
    NOT_POSSIBLE: "I cannot do that.",
    TIMEOUT: "That took too long, so I stopped.",
    CANCELLED: "I stopped, as asked.",
    CRASHED: "Something went wrong in my software.",
}


def entity_ref(entity):
    """
    The reference to an ED entity that an outcome keeps.

    :param entity: ed.entity.Entity (or anything with `uuid` and `etype`), or None
    :return: EntityRef, or None for no entity
    """
    if entity is None:
        return None
    return EntityRef(id=entity.uuid or "", type=entity.etype or "")


def held_by(robot):
    """
    What the arms of the robot hold. Each arm keeps it in its gripper (`arm.gripper.occupied_by`): pick-up puts the
    entity there, place and hand-over take it out.

    Example: after picking up apple-3 with the left arm -> [Holding(arm="left", entity=EntityRef(id="apple-3",
    type="apple"))]

    :param robot: robot_skills.Robot
    :return: list of Holding, one per arm that holds something
    """
    held = []
    # robot_skills lists all arms only in the private `_arms` (`arms` is deprecated, get_arm picks one arm)
    for name, arm in robot._arms.items():
        entity = getattr(getattr(arm, "gripper", None), "occupied_by", None)
        if entity is not None:
            held.append(Holding(arm=name, entity=entity_ref(entity)))
    return held


def step_outcome(action, result, step=0):
    """
    The outcome of a step from what its action returned.

    :param action: name of the action as in the recipe, e.g. "pick-up"
    :param result: actions.action.ActionResult
    :param step: number of the recipe's action the step belongs to (1 = the first), 0 when none
    :return: StepOutcome
    """
    return StepOutcome(action=action, step=step, succeeded=bool(result.succeeded),
                       reason="" if result.succeeded else result.reason,
                       entities=[e for e in result.entities if e is not None],
                       message=(result.message or "").strip(),
                       searched=[SearchedPlace(place=place, reason=reason) for place, reason in result.searched])


def failed_outcome(action, reason, message="", entities=(), step=0, searched=()):
    """
    An outcome of a step that failed for a reason found outside the action (set-up, crash, cancel, timeout).

    Example: failed_outcome("navigate-to", TIMEOUT) -> StepOutcome(action="navigate-to", succeeded=False,
    reason="timeout")

    :param action: name of the action as in the recipe; empty when no step was running
    :param reason: one of REASONS
    :param message: what the robot says about it; empty to use REASON_SENTENCES
    :param entities: EntityRef of what the step had found or handled
    :param step: number of the recipe's action the step belongs to (1 = the first), 0 when none
    :param searched: (place, reason) of the places a find had searched (37u), so that a stopped find still tells them
    """
    return StepOutcome(action=action, step=step, succeeded=False, reason=reason, message=message.strip(),
                       entities=[e for e in entities if e is not None],
                       searched=[SearchedPlace(place=place, reason=r) for place, r in searched])


def _as_sentence(text):
    """
    A message of an action as one sentence: spaces tidied, a full stop added when it has none.

    Example: " I found an apple " -> "I found an apple."
    """
    text = " ".join(text.split())
    if text and text[-1] not in ".!?":
        text += "."
    return text


def _holding_sentence(held):
    """
    What the robot says it holds.

    Example: [Holding(arm="left", entity=EntityRef(id="apple-3", type="apple"))] -> "I am holding the apple.";
    [] -> "I am not holding anything."
    """
    names = ["the {}".format(h.entity.type) if h.entity.type else "something" for h in held]
    if not names:
        return "I am not holding anything."
    return "I am holding {}.".format(" and ".join(names))


def report(outcomes, held):
    """
    What the robot says when a task ends, built from the outcomes (never by a language model, so it cannot claim more
    than happened).

    - Every step succeeded: what the steps said, e.g. "I found an apple. I picked up the apple."
    - A step failed: what the step before it did, what failed and why, and what the robot holds now, e.g.
      "I found an apple. I could not pick up the apple. I am not holding anything."

    :param outcomes: StepOutcome per step that ran, in order
    :param held: Holding per arm that holds something
    :return: the report (str); empty when no step ran
    """
    if not outcomes:
        return ""
    failed = [o for o in outcomes if not o.succeeded]
    if not failed:
        return " ".join(s for s in (_as_sentence(o.message) for o in outcomes) if s) or "Done."

    failure = failed[0]
    before = [o for o in outcomes[:outcomes.index(failure)] if o.message]
    sentences = []
    if before:
        sentences.append(_as_sentence(before[-1].message))
    sentences.append(_as_sentence(failure.message) or REASON_SENTENCES.get(failure.reason, "I could not do that."))
    sentences.append(_holding_sentence(held))
    return " ".join(sentences)
