# What came of one step of a task: whether it succeeded, the reason when it did not, and the entities it found or
# handled (see challenge_gpsr/doc/GLOSSARY.md in tue_robocup: Outcome, Reason).
# Like the result of a ROS action: a status plus a code from a fixed list (actionlib GoalStatus with the result codes of
# move_base_flex or MoveIt), at the level of a task step. `cancelled` is actionlib's PREEMPTED, the others ABORTED.

# Reasons a step did not succeed: a closed list, so that a planner can act on them
# not_found: it looked and did not see it (it may have missed it); perception_failed: it could not look or could not
# judge what it saw, because a perception module reported its own failure (no camera image, a model not answering)
string REASON_NOT_FOUND=not_found
string REASON_PERCEPTION_FAILED=perception_failed
string REASON_UNREACHABLE=unreachable
string REASON_GRASP_FAILED=grasp_failed
string REASON_PLACE_FAILED=place_failed
string REASON_GRIPPER_FULL=gripper_full
string REASON_PERSON_LOST=person_lost
string REASON_NO_ANSWER=no_answer
string REASON_NOT_POSSIBLE=not_possible
string REASON_TIMEOUT=timeout
string REASON_CANCELLED=cancelled
string REASON_CRASHED=crashed

string action          # the action of the step, as in the recipe, e.g. "pick-up"
uint16 step            # the number of the recipe's action this step belongs to (1 = the first); 0 when none.
                       # One action of the recipe can run as several steps: set-up adds the steps it needs,
                       # e.g. a navigate-to before a hand-over, with the number of that hand-over
bool succeeded
string reason          # one of the reasons above; empty when the step succeeded
EntityRef[] entities   # what the step found or handled, e.g. the apple it picked up
string message         # what the robot says about this step, e.g. "I picked up the apple."
Fact[] effects         # what the action promises to be true afterwards, as checked: e.g. (holding arm_center apple-3)
SearchedPlace[] searched  # each place the step searched and what came of it, in order (find); empty otherwise
