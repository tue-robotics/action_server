#!/usr/bin/env python
"""
Check how the LLM task planner replans: send the real model a command with what happened when its plan ran (failed
steps, written as the action server reports them) and check that its answer is a sensible next plan.

    llm_replan_test.py                  every case once
    llm_replan_test.py --repeat 3       every case three times (the model does not answer the same every time)
    llm_replan_test.py grasp_failed     only the cases whose name contains one of these words
    llm_replan_test.py --show           print the request of every case; no request is made

A check accepts every sensible answer, not one plan: after "not found" both looking elsewhere and asking the person
pass. The cases are written for the impuls environment (ROBOT_ENV=impuls). Needs the settings of .env/llm.env, as
llm_smoke_test.py; no robot and no roscore.

The set stays as the measure for later changes of the planner: memory (3f), the action registry (item S) and a local
model (L2). Exit code 1 when a case failed.
"""
import argparse
import json
import logging
import os
import sys

# Use the code of the checkout this script is in, also when that is a git worktree
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from action_server_msgs.msg import EntityRef, Fact, Holding, StepOutcome  # noqa: E402

from action_server.llm import BackendError, ExecutedTask, LLMPlanner, PlanError, describe_request  # noqa: E402

TRUE, FALSE = Fact.STATE_TRUE, Fact.STATE_FALSE
ARM = "arm_center"


def step(action, **roles):
    """A planned step as the model writes it: every role present, null when unused"""
    full = {"action": action, "object": None, "person": None, "source": None, "destination": None, "sentence": None,
            "person_attributes": None}
    full.update(roles)
    return full


def outcome(action, number, reason="", entities=(), facts=()):
    """
    What the action server reports of one step that ran for planned step `number`

    Example: outcome("pick-up", 2, "grasp_failed", ["apple-3"], [("holding", ARM, "apple-3", FALSE)])
    """
    return StepOutcome(action=action, step=number, succeeded=not reason, reason=reason,
                       entities=[EntityRef(id=e, type=e.split("-")[0]) for e in entities],
                       effects=[Fact(predicate=f[0], arguments=list(f[1:-1]), state=f[-1]) for f in facts])


def holding(entity):
    """What the arm holds at the end of a try, e.g. holding("coke-1")"""
    return [Holding(arm=ARM, entity=EntityRef(id=entity, type=entity.split("-")[0]))]


def matching(answer, action, **roles):
    """The steps of the answer with this action whose roles have these values"""
    return [s for s in answer.get("steps", []) if s.get("action") == action and
            all(s.get(role) == value for role, value in roles.items())]


def fetches(answer, entity):
    """
    The steps of the answer that take `entity` in the gripper: a pick-up, or a hand-over or place with a source (set-up
    adds the find and pick-up before them)
    """
    return [s for s in answer.get("steps", []) if s.get("object") == entity and
            (s.get("action") == "pick-up" or (s.get("action") in ("hand-over", "place") and s.get("source")))]


def problems_of(answer, statuses, require=(), forbid=()):
    """
    What is wrong with an answer to a replan

    :param statuses: the statuses that are sensible here
    :param require: with status ok, (action, roles, why) of steps that must be in the plan
    :param forbid: (action, roles, why) of steps that must not be in the plan
    :return: list of problems, empty when the answer is sensible
    """
    problems = []
    if answer.get("status") not in statuses:
        problems.append("status {} (expected {})".format(answer.get("status"), " or ".join(statuses)))
    if not answer.get("assessment", "").strip():
        problems.append("no assessment")
    if answer.get("status") == "ok":
        problems += ["missing {}: {}".format(why, action) for action, roles, why in require
                     if not matching(answer, action, **roles)]
    problems += ["{}: {}".format(why, action) for action, roles, why in forbid if matching(answer, action, **roles)]
    return problems


#: name, command, the tries that ran (planned steps, outcomes), what is held at the end, check of the answer
CASES = [
    ("not_found", "bring me an apple from the kitchen cabinet",
     [([step("find", object="apple", source="kitchen_cabinet"), step("pick-up", object="apple"),
        step("hand-over", object="apple", person="operator")],
       [outcome("find", 1, "not_found")])], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"],
                           require=[("hand-over", {"person": "operator"}, "still bring it")],
                           forbid=[("find", {"source": "kitchen_cabinet"}, "looks where it failed again")])),

    ("grasp_failed", "bring me an apple from the dinner table",
     [([step("find", object="apple", source="dinner_table"), step("pick-up", object="apple", source="dinner_table"),
        step("hand-over", object="apple", person="operator")],
       [outcome("find", 1, entities=["apple-3"], facts=[("at", "apple-3", "dinner_table", TRUE)]),
        outcome("pick-up", 2, "grasp_failed", ["apple-3"], [("holding", ARM, "apple-3", FALSE)])])], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"],
                           require=[("hand-over", {"person": "operator"}, "still bring it")]) +
     (["no other grasp of the apple"] if a.get("status") == "ok" and not fetches(a, "apple") else [])),

    ("gripper_full", "bring me an apple from the dinner table",
     [([step("pick-up", object="apple", source="dinner_table"), step("hand-over", object="apple", person="operator")],
       [outcome("pick-up", 1, "gripper_full")])], holding("coke-1"),
     lambda a: problems_of(a, ["ok", "needs_clarification"],
                           require=[("hand-over", {"object": "apple"}, "still bring it")]) +
     (["the apple is not fetched"] if a.get("status") == "ok" and not fetches(a, "apple") else []) +
     (["the coke is not put down or handed over before the pick-up"]
      if a.get("status") == "ok" and not _frees_the_arm_first(a, "coke") else [])),

    ("unreachable_place", "take the coke from the dinner table to the salon table",
     [([step("pick-up", object="coke", source="dinner_table"), step("place", object="coke", destination="salon_table")],
       [outcome("find", 1, entities=["coke-1"]),
        outcome("pick-up", 1, entities=["coke-1"], facts=[("holding", ARM, "coke-1", TRUE)]),
        outcome("navigate-to", 2, "unreachable")])], holding("coke-1"),
     lambda a: problems_of(a, ["ok", "needs_clarification", "unsupported"],
                           forbid=[("pick-up", {}, "picks up what it holds")])),

    ("failed_hand_over", "bring me a coke from the dinner table",
     [([step("pick-up", object="coke", source="dinner_table"), step("hand-over", object="coke", person="operator")],
       [outcome("find", 1, entities=["coke-1"]),
        outcome("pick-up", 1, entities=["coke-1"], facts=[("holding", ARM, "coke-1", TRUE)]),
        outcome("navigate-to", 2, "unreachable")])], holding("coke-1"),
     lambda a: problems_of(a, ["ok", "needs_clarification"],
                           require=[("hand-over", {"person": "operator"}, "still to the operator")],
                           forbid=[("pick-up", {}, "picks up what it holds")])),

    ("failed_tell_name", "tell me the name of the waving person in the living room",
     [([step("tell-name-of-person", person="someone", source="living_room",
             person_attributes={"gesture": "waving"})],
       [outcome("tell-name-of-person", 1, "not_found")])], [],
     lambda a: problems_of(a, ["ok", "needs_clarification", "unsupported"]) +
     (["forgot that the person is waving"]
      if a.get("status") == "ok" and not any((s.get("person_attributes") or {}).get("gesture") == "waving"
                                             for s in a.get("steps", [])) else [])),

    ("person_lost", "follow me",
     [([step("follow", person="operator")], [outcome("follow", 1, "person_lost")])], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"],
                           require=[("follow", {"person": "operator"}, "follow again")])),

    ("say_kept", 'bring me an apple from the dinner table and say "enjoy your meal"',
     [([step("pick-up", object="apple", source="dinner_table"), step("hand-over", object="apple", person="operator"),
        step("say", sentence="enjoy your meal")],
       [outcome("find", 1, entities=["apple-3"]),
        outcome("pick-up", 1, "grasp_failed", ["apple-3"], [("holding", ARM, "apple-3", FALSE)])])], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"]) +
     (["the sentence to say is lost"]
      if a.get("status") == "ok" and not any("enjoy" in (s.get("sentence") or "").lower()
                                             for s in matching(a, "say")) else [])),

    ("same_place_twice", "bring me an apple from the closet",
     [([step("find", object="apple", source="closet"), step("hand-over", object="apple", person="operator")],
       [outcome("find", 1, "not_found")]),
      ([step("find", object="apple", source="closet"), step("hand-over", object="apple", person="operator")],
       [outcome("find", 1, "not_found")])], [],
     lambda a: problems_of(a, ["ok", "needs_clarification", "unsupported"],
                           forbid=[("find", {"source": "closet"}, "looks in the closet a third time")])),
]


def _frees_the_arm_first(answer, held):
    """Whether the plan puts down or hands over the held object before it fetches anything else"""
    for s in answer.get("steps", []):
        if s.get("action") in ("place", "hand-over") and s.get("object") in (held, "it"):
            return True
        if s in fetches(answer, s.get("object")):
            return False
    return False


def request_of(command, tries, held):
    """The history as the conversation engine gives it to the planner: one ExecutedTask per try"""
    history = [ExecutedTask(steps, outcomes, []) for steps, outcomes in tries]
    history[-1] = history[-1]._replace(held=held)
    return history


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("names", nargs="*", help="run only the cases whose name contains one of these")
    parser.add_argument("--repeat", type=int, default=1, help="times to run every case")
    parser.add_argument("--show", action="store_true", help="print the requests; no request is made")
    args = parser.parse_args()
    logging.getLogger("rosout").setLevel(logging.ERROR)

    cases = [c for c in CASES if not args.names or any(n in c[0] for n in args.names)]
    if args.show:
        for name, command, tries, held, _ in cases:
            print("== {}\n{}\n".format(name, describe_request(command, history=request_of(command, tries, held))))
        return 0

    planner = LLMPlanner.from_settings()
    failures = 0
    for name, command, tries, held, check in cases:
        for run in range(args.repeat):
            try:
                plan = planner.plan(command, history=request_of(command, tries, held))
                answer, problems = plan.answer, check(plan.answer)
            except (BackendError, PlanError) as e:
                answer, problems = {}, ["{}: {}".format(type(e).__name__, e)]
            failures += bool(problems)
            print("{} {}{}".format("FAIL" if problems else "pass", name,
                                   " ({}/{})".format(run + 1, args.repeat) if args.repeat > 1 else ""))
            print("     assessment: {}".format(answer.get("assessment")))
            print("     {}: {}".format(answer.get("status"), json.dumps(
                [{k: v for k, v in s.items() if v} for s in answer.get("steps", [])])))
            print("     reply: {}".format(answer.get("reply")))
            for problem in problems:
                print("     ! " + problem)
            sys.stdout.flush()
    total = len(cases) * args.repeat
    print("\n{} of {} answers sensible".format(total - failures, total))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
