# One statement about the world, as a PDDL predicate with its arguments, and whether the robot found it to hold
# (see challenge_gpsr/doc/GLOSSARY.md in tue_robocup: Fact, Effect). Example: (holding arm_center apple-3) true.
# Shaped like ROSPlan's rosplan_knowledge_msgs/KnowledgeItem (attribute_name + values), the ROS form of PDDL
# knowledge, with a third state for "the robot could not tell".

uint8 STATE_UNKNOWN=0  # the check could not tell (no sensor, an object too thin to feel, a timeout)
uint8 STATE_TRUE=1
uint8 STATE_FALSE=2

string predicate     # e.g. "holding", "hand-empty", "robot-at", "at"
string[] arguments   # e.g. ["arm_center", "apple-3"]
uint8 state
