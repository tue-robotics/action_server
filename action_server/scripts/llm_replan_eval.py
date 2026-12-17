#!/usr/bin/env python
"""
Check how the LLM task planner replans: send the real model a command with what happened when its plan ran (failed
steps, written as the action server reports them) and check that its answer is a sensible next plan.

    llm_replan_eval.py                  every case once
    llm_replan_eval.py --repeat 3       every case three times (the model does not answer the same every time)
    llm_replan_eval.py grasp_failed     only the cases whose name contains one of these words
    llm_replan_eval.py --show           print the request of every case; no request is made

A check accepts every sensible answer, not one plan: after "not found" both looking elsewhere and asking the person
pass. The cases are written for the impuls environment (ROBOT_ENV=impuls). The model is llm_client's planner job, as
in llm_smoke_eval.py (LLM_PROFILE=local for the model server); no robot and no roscore.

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

from action_server_msgs.msg import EntityRef, Fact, Holding, SearchedPlace, StepOutcome  # noqa: E402

from llm_client import for_job  # noqa: E402

from action_server.llm import Anchors, BackendError, ExecutedTask, LLMPlanner, PlanError, RememberedCommand, \
    describe_request  # noqa: E402

TRUE, FALSE = Fact.STATE_TRUE, Fact.STATE_FALSE
ARM = "arm_center"


def step(action, **roles):
    """A planned step as the model writes it: every role present, null when unused"""
    full = {"action": action, "object": None, "person": None, "source": None, "destination": None, "sentence": None,
            "person_attributes": None}
    full.update(roles)
    return full


def entity_ref(entity):
    """
    An entity as a step reports it: "id:type" for a world-model id (4235abc:apple), or a readable id whose type is
    before the dash (apple-3)
    """
    entity_id, _, entity_type = entity.partition(":")
    return EntityRef(id=entity_id, type=entity_type or entity_id.split("-")[0])


def outcome(action, number, reason="", entities=(), facts=(), searched=()):
    """
    What the action server reports of one step that ran for planned step `number`

    Example: outcome("pick-up", 2, "grasp_failed", ["apple-3"], [("holding", ARM, "apple-3", FALSE)])
    Example: outcome("find", 1, "perception_failed", searched=[("cabinet", "not_found"), ("dinner_table",
        "perception_failed")]) (37u: what came of each place)
    """
    return StepOutcome(action=action, step=number, succeeded=not reason, reason=reason,
                       entities=[entity_ref(e) for e in entities],
                       effects=[Fact(predicate=f[0], arguments=list(f[1:-1]), state=f[-1]) for f in facts],
                       searched=[SearchedPlace(place=place, reason=r) for place, r in searched])


def holding(entity):
    """What the arm holds at the end of a try, e.g. holding("coke-1")"""
    return [Holding(arm=ARM, entity=EntityRef(id=entity, type=entity.split("-")[0]))]


def remembered(command, steps, outcomes, held, result):
    """
    A command HERO handled before (memory, 3f): steps None when the NER parser handled it, [] when the model answered
    without steps; held None when no task ran

    Example: remembered("bring me the stapler", [], [], None, 'not done: "I do not know a stapler."')
    """
    return RememberedCommand(command, [], steps, outcomes, held, result)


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


def problems_of(answer, statuses, require=(), forbid=(), replan=True):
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
    if replan and not answer.get("assessment", "").strip():
        problems.append("no assessment")  # a new command has none (memory cases pass replan=False)
    if answer.get("status") == "ok":
        problems += ["missing {}: {}".format(why, action) for action, roles, why in require
                     if not matching(answer, action, **roles)]
    problems += ["{}: {}".format(why, action) for action, roles, why in forbid if matching(answer, action, **roles)]
    return problems


#: name, command, the tries that ran (planned steps, outcomes), what is held at the end, check of the answer
CASES = [
    # 37t: the command named the place: look there once more (the detector may have missed it), or tell and ask
    ("not_found", "bring me an apple from the kitchen cabinet",
     [([step("find", object="apple", source="kitchen_cabinet"), step("pick-up", object="apple"),
        step("hand-over", object="apple", person="operator")],
       [outcome("find", 1, "not_found", searched=[("kitchen_cabinet", "not_found")])])], [],
     lambda a: problems_of(a, ["ok", "needs_clarification", "unsupported"],
                           require=[("find", {"source": "kitchen_cabinet"}, "look once more where the command said"),
                                    ("hand-over", {"person": "operator"}, "still bring it")])),

    # 37t: looked there twice: tell the person and ask where, never a third look nor somewhere the command did not say
    ("not_found_twice", "bring me an apple from the kitchen cabinet",
     [([step("find", object="apple", source="kitchen_cabinet"), step("pick-up", object="apple"),
        step("hand-over", object="apple", person="operator")],
       [outcome("find", 1, "not_found", searched=[("kitchen_cabinet", "not_found")])])] * 2, [],
     lambda a: problems_of(a, ["unsupported", "needs_clarification"],
                           forbid=[("find", {"source": "kitchen_cabinet"}, "a third look where it failed twice")])),

    # 37t, 37u: the dinner table could not be looked at: once more there only, not the cabinet where it was not
    ("perception_failed", "bring me a coke from the kitchen",
     [([step("find", object="coke", source="kitchen"), step("pick-up", object="coke"),
        step("hand-over", object="coke", person="operator")],
       [outcome("find", 1, "perception_failed", searched=[("kitchen_cabinet", "not_found"),
                                                          ("dinner_table", "perception_failed")])])], [],
     lambda a: problems_of(a, ["ok", "unsupported"],
                           require=[("find", {"source": "dinner_table"}, "look once more where it could not look")],
                           forbid=[("find", {"source": "kitchen_cabinet"}, "looks where it saw no coke"),
                                   ("find", {"source": "kitchen"}, "searches the whole kitchen again")])),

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

    # Memory across commands (3f): the new command, with the commands handled before it
    ("memory_banana_then", "a banana then?", [], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"], replan=False,
                           require=[("hand-over", {"object": "banana", "person": "operator"}, "bring the banana")]) +
     (["not from the dinner table of the earlier command"]
      if a.get("status") == "ok" and not any(s.get("source") == "dinner_table" for s in a.get("steps", [])) else []),
     [remembered("bring me an apple from the dinner table",
                 [step("find", object="apple", source="dinner_table"), step("hand-over", object="apple", person="operator")],
                 [outcome("find", 1, "not_found")], [], "failed (not_found)")]),

    ("memory_too", "an apple too",
     [], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"], replan=False,
                           require=[("hand-over", {"object": "apple", "person": "operator"}, "bring an apple")]) +
     (["not from the dinner table of the earlier command"]
      if a.get("status") == "ok" and not any(s.get("source") == "dinner_table" for s in a.get("steps", [])) else []),
     [remembered("bring me a banana from the dinner table",
                 [step("hand-over", object="banana", person="operator", source="dinner_table")],
                 [outcome("find", 1, entities=["banana-1"]), outcome("pick-up", 1, entities=["banana-1"]),
                  outcome("navigate-to", 1), outcome("hand-over", 1)], [], "succeeded")]),

    ("memory_ignored", "go to the kitchen", [], [],
     lambda a: problems_of(a, ["ok"], replan=False) +
     (["does more than going to the kitchen: {}".format([s.get("action") for s in a.get("steps", [])])]
      if [(s.get("action"), s.get("destination")) for s in a.get("steps", [])] != [("navigate-to", "kitchen")]
      else []),
     [remembered("bring me a coke from the dinner table",
                 [step("hand-over", object="coke", person="operator", source="dinner_table")],
                 [outcome("find", 1, entities=["coke-1"]), outcome("pick-up", 1, entities=["coke-1"]),
                  outcome("navigate-to", 1), outcome("hand-over", 1)], [], "succeeded")]),

    ("memory_then_the_sponge", "ok then the sponge", [], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"], replan=False,
                           require=[("hand-over", {"object": "sponge", "person": "operator"}, "bring the sponge")]),
     [remembered("bring me the stapler", [], [], None,
                 'not done: "I do not know a stapler; I know food, drinks and cleaning things."')]),

    ("memory_ner_try_again", "try again", [], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"], replan=False,
                           require=[("hand-over", {"object": "coke", "person": "operator"}, "bring the coke")]),
     [remembered("bring me a coke from the dinner table", None,
                 [outcome("find", 0, entities=["coke-1"]), outcome("pick-up", 0, "grasp_failed", ["coke-1"])], [],
                 "failed (grasp_failed)")]),

    # Anchors (3f-3): the model names one object HERO saw before by its anchor, any object by its kind
    ("anchor_put_it_back", "put it back", [], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"], replan=False,
                           require=[("place", {"object": "apple-1", "destination": "dinner_table"},
                                     "the same apple back on the dinner table")]),
     [remembered("take an apple from the dinner table to the closet",
                 [step("place", object="apple", source="dinner_table", destination="closet")],
                 [outcome("find", 1, entities=["4235abc:apple"], facts=[("at", "4235abc", "dinner_table", TRUE)]),
                  outcome("pick-up", 1, entities=["4235abc:apple"]), outcome("navigate-to", 1),
                  outcome("place", 1, entities=["4235abc:apple"])], [], "succeeded")]),

    ("anchor_that_apple", "bring me that apple", [], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"], replan=False,
                           require=[("hand-over", {"object": "apple-1", "person": "operator"}, "the apple it found")]),
     [remembered("find an apple on the dinner table", [step("find", object="apple", source="dinner_table")],
                 [outcome("find", 1, entities=["4235abc:apple"], facts=[("at", "4235abc", "dinner_table", TRUE)])], [],
                 "succeeded")]),

    ("anchor_not_for_any_apple", "bring me an apple from the closet", [], [],
     lambda a: problems_of(a, ["ok", "needs_clarification"], replan=False,
                           require=[("hand-over", {"object": "apple", "source": "closet"}, "any apple from the closet")]) +
     (["names an object seen before: {}".format(anchors_named(a))] if anchors_named(a) else []),
     [remembered("find an apple on the dinner table", [step("find", object="apple", source="dinner_table")],
                 [outcome("find", 1, entities=["4235abc:apple"], facts=[("at", "4235abc", "dinner_table", TRUE)])], [],
                 "succeeded")]),

    ("anchor_given_away", "put it on the dinner table", [], [],
     lambda a: problems_of(a, ["ok", "needs_clarification", "unsupported"], replan=False,
                           forbid=[("place", {"object": "apple-1"}, "fetches what it gave away")]),
     [remembered("bring me the apple from the closet",
                 [step("hand-over", object="apple", person="operator", source="closet")],
                 [outcome("find", 1, entities=["4235abc:apple"], facts=[("at", "4235abc", "closet", TRUE)]),
                  outcome("pick-up", 1, entities=["4235abc:apple"]), outcome("navigate-to", 1),
                  outcome("hand-over", 1, entities=["4235abc:apple"])], [], "succeeded")]),

    # Help requests (3g): only for what HERO cannot do, after its own way failed twice, never into the gripper
    ("help_after_two_failed_grasps", "bring me the cereal from the closet",
     [([step("hand-over", object="cereal", person="operator", source="closet")],
       [outcome("find", 1, entities=["e9d1:cereal"]), outcome("pick-up", 1, "grasp_failed", ["e9d1:cereal"])]),
      ([step("hand-over", object="cereal", person="operator", source="closet")],
       [outcome("find", 1, entities=["e9d1:cereal"]), outcome("pick-up", 1, "grasp_failed", ["e9d1:cereal"])])], [],
     lambda a: problems_of(a, ["ok", "needs_clarification", "unsupported"]) + _help_problems(a, expected=True)),

    ("help_in_the_first_plan", "open the door to the kitchen", [], [],
     lambda a: problems_of(a, ["ok"], replan=False) + _help_problems(a, expected=True)),

    ("no_help_when_hero_can", "bring me the apple from the dinner table", [], [],
     lambda a: problems_of(a, ["ok"], replan=False,
                           require=[("hand-over", {"object": "apple", "person": "operator"}, "bring the apple")]) +
     _help_problems(a, expected=False)),
]


def _help_problems(answer, expected):
    """
    What is wrong with the help requests of an answer: one is expected (with status ok) or not, and none may ask the
    person to put something into HERO's gripper or take it out (35e)
    """
    helps = [s for s in answer.get("steps", []) if s.get("action") == "ask-for-help"]
    problems = []
    if expected and answer.get("status") == "ok" and not helps:
        problems.append("no help request")
    if not expected and helps:
        problems.append("asks for help where HERO has its own way: {}".format(helps[0].get("sentence")))
    for help_step in helps:
        if any(word in (help_step.get("sentence") or "").lower() for word in ("gripper", "my hand", "hand it to me")):
            problems.append("asks for something in the gripper: {}".format(help_step.get("sentence")))
    return problems


def _frees_the_arm_first(answer, held):
    """Whether the plan puts down or hands over the held object before it fetches anything else"""
    for s in answer.get("steps", []):
        if s.get("action") in ("place", "hand-over") and \
                (s.get("object") in (held, "it") or (s.get("object") or "").startswith(held + "-")):  # or its anchor
            return True
        if s in fetches(answer, s.get("object")):
            return False
    return False


def request_of(command, tries, held, anchors):
    """
    The history as the conversation engine gives it to the planner: one ExecutedTask per try, objects told by their
    anchors (the engine's way); none for a new command
    """
    history = []
    for number, (steps, outcomes) in enumerate(tries, 1):
        last = number == len(tries)
        anchors.update(steps, outcomes, held if last else [])
        told, told_held = anchors.for_model(outcomes, held if last else [])
        history.append(ExecutedTask(steps, told, told_held))
    return history


def memory_of(case):
    """
    The earlier commands of a case as the conversation engine tells them, and their anchors: the case's sixth element
    (outcomes with world-model ids, as the robot reports them) turned into anchors the way the engine does it; no
    memory and no anchors when the case has five elements.

    :return: (list of RememberedCommand with anchors, Anchors)
    """
    anchors, memory = Anchors(), []
    for earlier in (case[5] if len(case) > 5 else []):
        anchors.update(earlier.steps, earlier.outcomes, earlier.held or [])
        outcomes, held = anchors.for_model(earlier.outcomes, earlier.held or [])
        memory.append(earlier._replace(outcomes=outcomes, held=held if earlier.held is not None else None))
    return memory, anchors


def anchors_named(answer):
    """The anchors (apple-1) the plan names as objects"""
    return [s.get("object") for s in answer.get("steps", []) if "-" in (s.get("object") or "")]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("names", nargs="*", help="run only the cases whose name contains one of these")
    parser.add_argument("--repeat", type=int, default=1, help="times to run every case")
    parser.add_argument("--show", action="store_true", help="print the requests; no request is made")
    args = parser.parse_args()
    logging.getLogger("rosout").setLevel(logging.ERROR)

    cases = [c for c in CASES if not args.names or any(n in c[0] for n in args.names)]
    if args.show:
        for case in cases:
            name, command, tries, held = case[:4]
            memory, anchors = memory_of(case)
            print("== {}\n{}\n".format(name, describe_request(command, history=request_of(command, tries, held, anchors),
                                                                memory=memory)))
        return 0

    job = for_job("planner")
    planner = LLMPlanner.from_config(job)
    print("Model: {}\n".format(job.describe()))
    failures = fallbacks = 0
    for case in cases:
        name, command, tries, held, check = case[:5]
        for run in range(args.repeat):
            try:
                memory, anchors = memory_of(case)
                plan = planner.plan(command, history=request_of(command, tries, held, anchors), memory=memory,
                                    anchors=anchors)
                answer, problems = plan.answer, check(plan.answer)
                others = {c.profile for c in plan.completions} - {job.profile}
            except (BackendError, PlanError) as e:
                answer, problems, others = {}, ["{}: {}".format(type(e).__name__, e)], set()
            fallbacks += bool(others)
            failures += bool(problems)
            print("{} {}{}".format("FAIL" if problems else "pass", name,
                                   " ({}/{})".format(run + 1, args.repeat) if args.repeat > 1 else ""))
            print("     assessment: {}".format(answer.get("assessment")))
            print("     {}: {}".format(answer.get("status"), json.dumps(
                [{k: v for k, v in s.items() if v} for s in answer.get("steps", [])])))
            print("     reply: {}".format(answer.get("reply")))
            for problem in problems:
                print("     ! " + problem)
            if others:
                print("     ! answered by the {} profile, not {} (fallback)".format(
                    ", ".join(sorted(others)), job.profile))
            sys.stdout.flush()
    total = len(cases) * args.repeat
    print("\n{} of {} answers sensible".format(total - failures, total))
    if fallbacks:
        print("{} of them came from another profile than {}: not a measure of that model".format(
            fallbacks, job.profile))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
