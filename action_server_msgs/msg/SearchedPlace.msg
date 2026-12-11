# What came of searching one place, as part of a step that searched several: a find in a room looks at each piece of
# furniture there and stops at the first hit. Example: cabinet not_found, then dinner_table perception_failed.

string place   # the place as the world model names it, e.g. "dinner_table"
string reason  # a reason of StepOutcome (not_found, perception_failed, unreachable); empty when it was found there
