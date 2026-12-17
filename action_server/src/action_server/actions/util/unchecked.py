"""
What a step that looks for a person says about the attributes of its description it could not check
(LLM_PLANNING_DISCUSSION.md 37r): every action that finds people by attributes says it the same way. Which attributes
were not checked comes from the judging (robot_smach_states.util.attribute_sources); this module only words it.
"""


def _listed(attributes):
    return " or ".join(name.replace("_", " ") for name in attributes)


def cannot_check_sentence(attributes):
    """
    What the robot says before it searches, about the attributes no source of the robot can judge.

    >>> cannot_check_sentence(["garment"])
    'I cannot see the garment of people yet, so I will not look at that.'
    """
    return "I cannot see the {} of people yet, so I will not look at that.".format(_listed(attributes))


def not_checked_sentence(attributes):
    """
    What the robot tells after a search, about the attributes of the person found that it did not check.

    >>> not_checked_sentence(["garment", "clothing_color"])
    'I could not check their garment or clothing color.'
    """
    return "I could not check their {}.".format(_listed(attributes))
