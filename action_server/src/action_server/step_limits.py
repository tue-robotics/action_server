"""
How long a step of a task may take before the action server stops it (LLM_PLANNING_DISCUSSION.md 5d, decision 11, in
tue_robocup challenge_gpsr/doc).

The action server keeps the time itself, whatever the step does: a navigation that never arrives or a skill that waits
forever is stopped when its time is up, and its outcome is `timeout`. A plan cannot change the limits; the robot's
configuration can, with the ROS parameter `~step_time_limits` of the action server ({action: seconds}). The limits are
seconds of ROS time: simulated time in simulation, so a slow simulator does not cut steps short.
"""

#: Seconds a step of each action may take, by the action's name in the recipe. Starting values, to tune from logs.
STEP_TIME_LIMITS = {
    "navigate-to": 120.0,
    "find": 300.0,  # a room of 3 places took 159 s in simulation (area 11), + asking 2 people (2 x 45 s, 37y)
    "pick-up": 180.0,  # includes driving to the object
    "place": 120.0,
    "hand-over": 90.0,  # three waits of 10 s for the person to take the object, and three arm motions
    "say": 20.0,
    "ask-for-help": 90.0,  # the request, two listening windows of 30 s and a reminder (35g)
    "answer-question": 60.0,
    "tell-name-of-person": 60.0,
    "inspect": 90.0,
    "count-and-tell": 90.0,
    "guide": 180.0,
    "follow": 300.0,
    # Not an action: checking the effects a step promises, after it said it succeeded (facts.check_fact), e.g. looking
    # at the fridge and asking the VLM whether it is open; a check out of time gives unknown
    "effect-check": 20.0,
}

#: Seconds for an action without its own limit
DEFAULT_STEP_TIME_LIMIT = 120.0

#: Seconds a step gets to end after the action server asked it to stop (cancel or timeout). A step still running after
#: that cannot be stopped; the action server is then busy until it ends.
STOP_GRACE_PERIOD = 15.0


def step_time_limit(action, overrides=None):
    """
    The time limit of a step.

    Example: step_time_limit("pick-up") -> 180.0; step_time_limit("open-door") -> 120.0 (the default);
    step_time_limit("say", {"say": 5}) -> 5.0

    :param action: name of the action as in the recipe
    :param overrides: {action: seconds} replacing the defaults, e.g. from the ROS parameter `~step_time_limits`
    :return: seconds
    """
    limits = dict(STEP_TIME_LIMITS, **(overrides or {}))
    return float(limits.get(action, DEFAULT_STEP_TIME_LIMIT))
