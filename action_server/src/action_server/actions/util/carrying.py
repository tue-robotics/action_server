"""
The rules that pick-up, hand-over and place share while a task is set up: does HERO already hold the object a step
asks for, which object must be fetched otherwise, and has the task already driven to where the step must happen.

Pick-up, hand-over and place must decide "already holding it" by the same rule: when they disagreed, a task such as
"find a drink, then hand it over" made them ask each other for a fetch forever.
"""
from robot_skills.arm.arms import GripperTypes
from robot_smach_states.util.designators import ArmDesignator, EdEntityDesignator
from robot_smach_states.util.entity_descriptions import description_satisfies
from ..entity_description import resolve_entity_description

REFERENCE = "reference"  # the object of "it": whatever the previous steps provide

#: The context entry that says what the arms hold while a task is set up (LLM_PLANNING_DISCUSSION.md 5d, 3d): a list of
#: {"arm-designator": <designator of the arm>, "object": {"designator": ..., "type": ..., "category": ...}}. The task
#: manager starts it from what the robot's arms hold and passes it to every step; pick-up adds to it, place and
#: hand-over remove from it, every other step leaves it as it is (Action.held_after_setup). It is kept apart from
#: "object", which is the object the previous step was about (found, or picked up).
HELD = "held"

#: What an arm must offer to place or hand over the object it holds: asked for when they are there (desired), so that
#: an arm without one of them still counts (robot_skills get_arm)
_ARM_ABILITIES_FOR_HELD = {"desired_trajectories": ["prepare_place"],
                           "desired_goals": ["carrying_pose", "handover_to_human"]}


def held_by_robot(robot, knowledge):
    """
    What the robot's arms hold when a task is set up, from the arms' records (kept honest by the step checks of 3c),
    as HELD entries.

    Example: HERO holding apple-3 -> [{"arm-designator": <arm_center>, "object": {"designator": <apple-3>,
    "id": "apple-3", "type": "apple", "category": "food"}}]; empty arms -> []. The id lets a step that names this very
    object (an anchor of the planner) find it among what is held.

    :param robot: robot_skills.Robot
    :param knowledge: the 'common' knowledge of the environment (for the category of the held object)
    :return: list of HELD entries
    """
    held = []
    # robot_skills lists all arms only in the private `_arms` (`arms` is deprecated, get_arm picks one arm)
    for arm_name, arm in robot._arms.items():
        entity = getattr(getattr(arm, "gripper", None), "occupied_by", None)
        if entity is None:
            continue
        # Lockable and locked like the arm designator of a pick-up: place and hand-over need to lock it
        arm_designator = ArmDesignator(robot, dict(_ARM_ABILITIES_FOR_HELD, required_arm_name=arm_name,
                                                   required_gripper_types=[GripperTypes.GRASPING])).lockable()
        arm_designator.lock()
        held.append({"arm-designator": arm_designator,
                     "object": {"designator": EdEntityDesignator(robot, uuid=entity.uuid), "id": entity.uuid,
                                "type": entity.etype,
                                "category": knowledge.get_object_category(entity.etype)
                                if entity.etype in knowledge.object_names else None}})
    return held


def held_entry_fitting(context, wanted, knowledge, it_is_held=True):
    """
    The entry of what the arms hold (context HELD) that fits what a step asks for, or None.

    Examples, with HERO holding an apple: wanted {'type': 'apple'}, {'category': 'food'} and {'type': 'reference'}
    ("it") give its entry; {'type': 'coke'} gives None; with nothing held, None.

    :param context: the context dict of the step
    :param wanted: EntityDescription of the object this step asks for; None or type 'reference' means "it"
    :param knowledge: the 'common' knowledge of the environment
    :param it_is_held: whether "it" can mean a held object: True for place and hand-over ("put it down"), False for
        pick-up, where "it" is the object the previous step found
    """
    for entry in context.get(HELD, []):
        if wanted is None or wanted.type == REFERENCE:
            if it_is_held:
                return entry
            continue
        if description_satisfies(resolve_entity_description(entry["object"]), wanted, knowledge):
            return entry
    return None


def held_entry_of_arm(context, arm_designator):
    """
    The entry of what the arms hold (context HELD) for an arm designator, or None: the entry a pick-up of this task
    added holds that very designator.
    """
    for entry in context.get(HELD, []):
        if entry["arm-designator"] is arm_designator:
            return entry
    return None


def object_to_let_go(step_context, context, wanted, knowledge):
    """
    For a step that lets go of an object (place, hand-over): whether an arm holds what the step asks for, and which
    entry of what the arms hold (HELD) the step lets go of.

    1. The previous step passed an arm and an object that fits (pick-up of the coke, then "hand it over"): that arm's
       entry.
    2. Otherwise an arm holds a fitting object, since before the task or after an earlier step of it (context HELD):
       that entry, and the step's context gets its arm and object, so that the step uses them.

    Example: HERO holding an apple since before the task, "put the fruit on the table" -> (True, the apple's entry), and
    step_context.arm_designator is the arm holding it; nothing held -> (False, None), the step asks for a pick-up.

    :param step_context: the step's parsed context (arm_designator, object); changed in place in case 2
    :param context: the step's context dict (with HELD)
    :param wanted: EntityDescription of the object the step asks for; None or type 'reference' means "it"
    :param knowledge: the 'common' knowledge of the environment
    :return: (whether an arm holds it, the HELD entry let go of or None)
    """
    if holds_wanted_object(step_context, wanted, knowledge):
        return True, held_entry_of_arm(context, step_context.arm_designator)
    entry = held_entry_fitting(context, wanted, knowledge)
    if entry is None:
        return False, None
    step_context.arm_designator = entry["arm-designator"]
    step_context.object = resolve_entity_description(entry["object"])
    return True, entry


def released(held, entry):
    """
    What the arms hold after letting go of one entry (place, hand-over).

    Example: released([apple_entry, cup_entry], apple_entry) -> [cup_entry]; released(held, None) -> held
    """
    return [other for other in held if other is not entry]


def grasping_arms(robot):
    """
    The names of the robot's arms with a grasping gripper: how many objects it can hold at once.

    Example: HERO -> ["arm_center"]; a robot with two hands -> both
    """
    return [name for name in robot._arms
            if robot.get_arm(required_arm_name=name, required_gripper_types=[GripperTypes.GRASPING]) is not None]


def _plain(description):
    """Only the type and the category of an object description (dict), without designators; None when it has neither

    Example: {'designator': <...>, 'type': None, 'category': 'drink'} -> {'category': 'drink'}
    """
    if not description:
        return None
    plain = {key: description[key] for key in ("type", "category") if description.get(key)}
    return plain or None


def holds_wanted_object(context, wanted, knowledge):
    """
    Whether the previous steps leave HERO holding an object that fits what this step asks for.

    Examples, with a context of a pick-up of {'type': 'coke'} (an arm and that object):
    wanted {'type': 'coke'}, {'category': 'drink'} and {'type': 'reference'} give True; {'category': 'food'} and
    {'type': 'water'} give False. Without an arm in the context it is always False.

    :param context: the parsed context of the step (arm_designator and object, an EntityDescription or None)
    :param wanted: EntityDescription of the object this step asks for; None or type 'reference' means "it"
    :param knowledge: the 'common' knowledge of the environment
    """
    if context.arm_designator is None or context.object is None:
        return False
    if wanted is None or wanted.type == REFERENCE:
        return True
    return description_satisfies(context.object, wanted, knowledge)


def object_to_fetch(semantics, context):
    """
    The object description a pick-up must fetch for this step, or None when it is not known (HERO then asks).

    - An object of the step itself is fetched as it is described: {'category': 'drink'} -> {'category': 'drink'}.
    - "It" ({'type': 'reference'}) is the object of the previous steps, by its type and category:
      after "find a drink", "it" -> {'category': 'drink'}. Without a previous object -> None.

    :param semantics: the semantics dict of the step
    :param context: the context dict of the step
    """
    wanted = semantics.get("object")
    if not wanted:
        return None
    if wanted.get("type") == REFERENCE:
        return _plain(context.get("object"))
    if not (wanted.get("type") or wanted.get("category")):
        return None
    return wanted


def _place_identity(location):
    """
    What makes two location dicts the same place for reached(): the id, the type, and for a person the id of where
    they are. Other fields (a designator, an area, 'navigated-to') are left out, so they do not make two dicts of the
    same place differ.

    Examples: {'id': 'cabinet', 'type': 'furniture', 'designator': <...>} -> ('cabinet', 'furniture', None);
    {'type': 'person', 'id': 'anna', 'location': {'id': 'kitchen'}} -> ('anna', 'person', 'kitchen'), which is another
    place than Anna in the bedroom.
    """
    nested = location.get("location")
    return (location.get("id"), location.get("type"), nested.get("id") if isinstance(nested, dict) else None)


def reached(context, target):
    """
    Whether the previous step drove to this target, so the step can happen without driving again.

    Navigate-to marks the location it leaves in the context with 'navigated-to'; the target matches it by id, type and
    the location of a person. Example: after navigate-to {'id': 'cabinet'}, reached(context, {'id': 'cabinet'}) is
    True and reached(context, {'id': 'dinner_table'}) is False. A target of type 'reference' is reached by any
    location in the context.

    :param context: the context dict of the step
    :param target: the target-location dict of the step
    """
    location = context.get("location")
    if not location:
        return False
    if target.get("type") == REFERENCE:
        return True
    return bool(location.get("navigated-to")) and _place_identity(location) == _place_identity(target)
