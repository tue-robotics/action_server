import importlib.util
import json
import os
import tempfile
import unittest
from types import SimpleNamespace

from action_server.action_factory import ActionFactory
from action_server.llm import BackendError, ClaudeBackend, LLMPlanner, OpenAIBackend, PlanError, Settings, \
    SettingsError, Vocabulary, build_plan_schema, compile_plan, load_settings
from action_server.llm.backend import Completion
from action_server.llm.claude_code_backend import ClaudeCodeBackend
from action_server.llm.planner import create_backend
from action_server.llm.knowledge import KnowledgeError, render_prompt
from action_server.llm.schema import ACTIONS

#: The OpenAI SDK is optional (the backend imports it only when it is used, llm/backend.py): its tests run where it is
#: installed and are skipped, with this reason, where it is not
NO_OPENAI = importlib.util.find_spec("openai") is None, "the openai package is not installed (optional backend)"

VOCABULARY = Vocabulary(
    rooms=["kitchen", "living_room"],
    furniture=[{"name": "dinner_table", "room": "kitchen", "manipulation": True},
               {"name": "cabinet", "room": "kitchen", "manipulation": True},
               {"name": "couch", "room": "living_room", "manipulation": False}],
    objects=[{"name": "coke", "category": "drink"}, {"name": "apple", "category": "food"}],
    people=["anna"],
    usual_locations={"drink": "dinner_table"})


def step(action, **roles):
    """A step as the model writes it: every role present, null when unused"""
    full = {"action": action, "object": None, "person": None, "source": None, "destination": None, "sentence": None}
    full.update(roles)
    return full


def plan(*steps, **fields):
    full = {"understanding": "", "assessment": "", "substitutions": [], "status": "ok", "steps": list(steps),
            "reply": ""}
    full.update(fields)
    return full


def actions(*steps):
    return compile_plan(plan(*steps), VOCABULARY)["actions"]


class FakeBackend(object):
    """Gives prepared answers and records what it was asked"""
    def __init__(self, *answers):
        self._answers = list(answers)
        self.requests = []

    def complete(self, system_prompt, messages, schema):
        self.requests.append(list(messages))
        return Completion(text=json.dumps(self._answers.pop(0)), latency=0.1)


class TestSchema(unittest.TestCase):
    def test_every_action_exists_in_the_action_server(self):
        registered = set(ActionFactory().get_action_names())
        self.assertEqual(set(), {spec.name for spec in ACTIONS} - registered)

    def test_schema_follows_the_rules_of_structured_output(self):
        """Every object lists all its properties as required and allows no others"""
        def check(node):
            if isinstance(node, dict):
                if node.get("type") == "object":
                    self.assertEqual(sorted(node["properties"]), sorted(node["required"]))
                    self.assertIs(node["additionalProperties"], False)
                for value in node.values():
                    check(value)
            elif isinstance(node, list):
                for value in node:
                    check(value)

        check(build_plan_schema(VOCABULARY))

    def test_roles_can_only_take_known_names(self):
        definitions = build_plan_schema(VOCABULARY)["$defs"]
        self.assertEqual(["coke", "apple", "drink", "food", "it"], definitions["object"]["enum"])
        self.assertEqual(["operator", "someone", "anna"], definitions["person"]["enum"])
        self.assertEqual(["kitchen", "living_room", "dinner_table", "cabinet", "couch"],
                         definitions["location"]["enum"])


class TestCompile(unittest.TestCase):
    """The recipes are the ones the GPSR grammar gives for the same commands"""

    def test_navigate_to_room_and_furniture(self):
        self.assertEqual([{"action": "navigate-to", "target-location": {"id": "kitchen", "type": "room"}}],
                         actions(step("navigate-to", destination="kitchen")))
        self.assertEqual([{"action": "navigate-to", "target-location": {"id": "cabinet"}}],
                         actions(step("navigate-to", destination="cabinet")))

    def test_bring_to_operator(self):
        self.assertEqual([{"action": "hand-over",
                           "object": {"type": "coke"},
                           "source-location": {"id": "dinner_table"},
                           "target-location": {"type": "person", "id": "operator"}}],
                         actions(step("hand-over", object="coke", person="operator", source="dinner_table")))

    def test_bring_to_person_at_location(self):
        self.assertEqual({"type": "person", "id": "anna", "location": {"id": "living_room", "type": "room"}},
                         actions(step("hand-over", object="coke", person="anna",
                                      destination="living_room"))[0]["target-location"])

    def test_pick_up_then_place_it(self):
        self.assertEqual([{"action": "pick-up", "object": {"type": "apple"}, "source-location": {"id": "cabinet"}},
                          {"action": "place", "object": {"type": "reference"},
                           "target-location": {"id": "dinner_table"}}],
                         actions(step("pick-up", object="apple", source="cabinet"),
                                 step("place", object="it", destination="dinner_table")))

    def test_place_without_object_places_the_held_object(self):
        self.assertEqual({"type": "reference"}, actions(step("place", destination="cabinet"))[0]["object"])

    def test_find_person_and_category(self):
        self.assertEqual([{"action": "find", "object": {"type": "person"}},
                          {"action": "find", "object": {"type": "person", "id": "anna"},
                           "source-location": {"id": "kitchen", "type": "room"}},
                          {"action": "find", "object": {"category": "drink"},
                           "source-location": {"id": "dinner_table"}}],
                         actions(step("find", person="someone"),
                                 step("find", person="anna", source="kitchen"),
                                 step("find", object="drink", source="dinner_table")))

    def test_fetch_a_category(self):
        """"Bring me a drink": HERO picks a drink when it sees what is there, the planner does not choose one"""
        self.assertEqual([{"action": "pick-up", "object": {"category": "drink"},
                           "source-location": {"id": "dinner_table"}},
                          {"action": "place", "object": {"category": "food"}, "source-location": {"id": "cabinet"},
                           "target-location": {"id": "dinner_table"}},
                          {"action": "hand-over", "object": {"category": "drink"},
                           "target-location": {"type": "person", "id": "operator"},
                           "source-location": {"id": "dinner_table"}}],
                         actions(step("pick-up", object="drink", source="dinner_table"),
                                 step("place", object="food", source="cabinet", destination="dinner_table"),
                                 step("hand-over", object="drink", person="operator", source="dinner_table")))

    def test_ask_for_help(self):
        self.assertEqual([{"action": "ask-for-help", "sentence": "Could you open the dishwasher for me?"}],
                         actions(step("ask-for-help", sentence="Could you open the dishwasher for me?")))
        with self.assertRaises(PlanError):
            actions(step("ask-for-help"))  # what to ask is needed

    def test_say_keeps_the_recipe_parseable(self):
        self.assertEqual([{"action": "say", "sentence": "joke"}, {"action": "say", "sentence": "its a nice day"}],
                         actions(step("say", sentence="joke"), step("say", sentence="it's a \"nice\"\nday")))

    def test_count_follow_and_guide(self):
        self.assertEqual([{"action": "count-and-tell", "object": {"type": "apple"}, "location": {"id": "cabinet"}},
                          {"action": "follow", "target": {"type": "person", "id": "operator"}},
                          {"action": "guide", "object": {"type": "person", "id": "anna"},
                           "source-location": {"id": "kitchen", "type": "room"},
                           "target-location": {"id": "couch"}}],
                         actions(step("count-and-tell", object="apple", source="cabinet"),
                                 step("follow", person="operator"),
                                 step("guide", person="anna", source="kitchen", destination="couch")))

    def test_no_actions_when_the_robot_cannot_do_it(self):
        for status in ("needs_clarification", "unsupported"):
            self.assertEqual({"actions": []}, compile_plan(plan(status=status), VOCABULARY))

    def test_rejects_what_the_action_server_cannot_execute(self):
        rejected = {
            "unknown action": step("fly-to", destination="kitchen"),
            "unknown object": step("pick-up", object="stapler"),
            "unknown place": step("navigate-to", destination="garage"),
            "unknown person": step("follow", person="bob"),
            "navigate-to without target": step("navigate-to"),
            "say without sentence": step("say"),
            "category where an object type is needed": step("count-and-tell", object="drink",
                                                            source="dinner_table"),
        }
        for reason, bad_step in rejected.items():
            with self.assertRaises(PlanError, msg=reason):
                compile_plan(plan(bad_step), VOCABULARY)

        with self.assertRaises(PlanError):
            compile_plan(plan(), VOCABULARY)  # ok without steps
        with self.assertRaises(PlanError):
            compile_plan(plan(status="maybe"), VOCABULARY)


class TestPlanner(unittest.TestCase):
    INSTRUCTIONS = "<!-- for people -->\nActions:\n{{actions}}\nRooms: {{rooms}}\nObjects:\n{{objects}}"

    def test_prompt_has_the_names_of_the_environment(self):
        prompt = LLMPlanner(FakeBackend(), VOCABULARY, self.INSTRUCTIONS).system_prompt
        self.assertNotIn("for people", prompt)
        self.assertIn("Rooms: kitchen, living_room", prompt)
        self.assertIn("- drink (usually on dinner_table): coke", prompt)
        self.assertIn("- `hand-over`", prompt)

    def test_unknown_placeholder_is_an_error(self):
        with self.assertRaises(KnowledgeError):
            render_prompt("{{romos}}", {"rooms": "kitchen"})

    def test_plan_gives_the_recipe(self):
        backend = FakeBackend(plan(step("navigate-to", destination="kitchen"), reply="I will go to the kitchen"))
        result = LLMPlanner(backend, VOCABULARY, self.INSTRUCTIONS).plan("go to the kitchen")

        self.assertTrue(result.ok)
        self.assertEqual("I will go to the kitchen", result.reply)
        self.assertEqual({"actions": [{"action": "navigate-to", "target-location": {"id": "kitchen", "type": "room"}}]},
                         result.recipe)
        self.assertEqual([[{"role": "user", "content": "go to the kitchen"}]], backend.requests)

    def test_follow_ups_are_told_to_the_model_with_the_command(self):
        backend = FakeBackend(plan(step("pick-up", object="apple", source="cabinet")))
        LLMPlanner(backend, VOCABULARY, self.INSTRUCTIONS).plan(
            "pick that up", follow_ups=[("Which object would you like me to pick up?", "the apple\n")])

        self.assertEqual('pick that up\n'
                         'The robot asked: "Which object would you like me to pick up?"\n'
                         'The person answered: "the apple"', backend.requests[0][0]["content"])

    def test_what_happened_is_told_to_the_model_for_a_replan(self):
        from action_server_msgs.msg import EntityRef, Fact, Holding, StepOutcome
        from action_server.llm import ExecutedTask
        steps = [step("find", object="apple", source="dinner_table"), step("pick-up", object="apple"),
                 step("hand-over", object="apple", person="operator")]
        outcomes = [StepOutcome(action="find", step=1, succeeded=True, entities=[EntityRef(id="apple-3", type="apple")],
                                effects=[Fact(predicate="at", arguments=["apple-3", "dinner_table"], state=1)]),
                    StepOutcome(action="pick-up", step=2, succeeded=False, reason="grasp_failed",
                                effects=[Fact(predicate="holding", arguments=["arm_center", "apple-3"], state=2)])]
        held = [Holding(arm="arm_center", entity=EntityRef(id="coke-1", type="coke"))]
        backend = FakeBackend(plan(step("pick-up", object="apple", source="dinner_table")))
        LLMPlanner(backend, VOCABULARY, self.INSTRUCTIONS).plan(
            "bring me an apple", history=[ExecutedTask([dict(s) for s in steps], outcomes, held)])

        self.assertEqual("bring me an apple\n"
                         "What happened (try 1):\n"
                         "1. find(object=apple, source=dinner_table): succeeded; handled apple-3 (apple); "
                         "(at apple-3 dinner_table) true\n"
                         "2. pick-up(object=apple): failed, grasp_failed; (holding arm_center apple-3) false\n"
                         "3. hand-over(object=apple, person=operator): not run\n"
                         "Now: (holding arm_center coke-1) true; coke-1 is a coke.\n"
                         "Plan what is left of the command.", backend.requests[0][0]["content"])


    def test_a_rejected_plan_is_sent_back_once_with_the_reason(self):
        backend = FakeBackend(plan(step("navigate-to")), plan(step("navigate-to", destination="kitchen")))
        result = LLMPlanner(backend, VOCABULARY, self.INSTRUCTIONS).plan("go there")

        self.assertTrue(result.ok)
        self.assertEqual(2, len(result.completions))
        self.assertIn("needs destination or person", backend.requests[1][-1]["content"])

    def test_gives_up_after_the_second_rejected_plan(self):
        backend = FakeBackend(plan(step("navigate-to")), plan(step("navigate-to")))
        with self.assertRaises(PlanError):
            LLMPlanner(backend, VOCABULARY, self.INSTRUCTIONS).plan("go there")
        self.assertEqual(2, len(backend.requests))


class TestDescribeWhatHappened(unittest.TestCase):
    """The text a replan tells the model: nothing of the plan is lost, outcomes are told per planned step"""

    def test_every_role_of_a_step_is_told(self):
        from action_server.llm.planner import describe_step
        self.assertEqual('say(sentence="the time is 3 pm")', describe_step(step("say", sentence="the time is 3 pm")))
        self.assertEqual("hand-over(object=apple, person=anna, source=dinner_table, destination=living_room)",
                         describe_step(step("hand-over", object="apple", person="anna", source="dinner_table",
                                            destination="living_room")))
        self.assertEqual("tell-name-of-person(person=someone, source=kitchen, gesture=waving)",
                         describe_step(step("tell-name-of-person", person="someone", source="kitchen",
                                            person_attributes={"gesture": "waving", "pose": None})))
        self.assertEqual("navigate-to(destination=kitchen)", describe_step(step("navigate-to", destination="kitchen")))

    def test_every_property_of_the_plan_schema_is_told(self):
        """A role added to the schema reaches the replan text with no change to describe_step"""
        from action_server.llm.planner import describe_step
        definitions = build_plan_schema(VOCABULARY)["$defs"]

        def a_value(definition):
            """A value the schema allows for a property: the first name of an enum, a word for free text"""
            for option in definition.get("anyOf", [definition]):
                if "$ref" in option:
                    option = definitions[option["$ref"].split("/")[-1]]
                if option.get("type") == "object":
                    return {name: a_value(d) for name, d in option["properties"].items()}
                if "enum" in option:
                    return option["enum"][0]
                if option.get("type") == "string":
                    return "some text"
            return None

        properties = definitions["step"]["properties"]
        full = {name: a_value(d) for name, d in properties.items()}
        full["action"] = "say"
        told = describe_step(full)
        for name, value in full.items():
            for v in (value.values() if isinstance(value, dict) else [value]):
                self.assertIn(str(v), told, "{} is not told: {}".format(name, told))

    def test_a_step_set_up_added_is_told_with_the_planned_step(self):
        """A drive set-up added before a hand-over fails: the hand-over failed there"""
        from action_server_msgs.msg import StepOutcome
        from action_server.llm import ExecutedTask
        from action_server.llm.planner import describe_history
        steps = [step("hand-over", object="apple", person="operator")]
        outcomes = [StepOutcome(action="find", step=1, succeeded=True),
                    StepOutcome(action="pick-up", step=1, succeeded=True),
                    StepOutcome(action="navigate-to", step=1, succeeded=False, reason="unreachable")]
        self.assertEqual("1. hand-over(object=apple, person=operator): failed, unreachable in navigate-to",
                         describe_history([ExecutedTask(steps, outcomes, [])])[1])

    def test_every_try_is_told_and_what_is_outside_the_steps(self):
        from action_server_msgs.msg import StepOutcome
        from action_server.llm import ExecutedTask
        from action_server.llm.planner import describe_history
        first = ExecutedTask([step("find", object="apple", source="cabinet")],
                             [StepOutcome(action="find", step=1, succeeded=False, reason="not_found")], [])
        refused = ExecutedTask([step("find", object="apple", source="dinner_table")],
                               [StepOutcome(action="", step=0, succeeded=False, reason="timeout")], [])
        self.assertEqual(["What happened (try 1):",
                          "1. find(object=apple, source=cabinet): failed, not_found",
                          "What happened (try 2):",
                          "1. find(object=apple, source=dinner_table): not run",
                          "The task: failed, timeout",
                          "Now: nothing held.",
                          "Plan what is left of the command."], describe_history([first, refused]))


class TestDescribeMemory(unittest.TestCase):
    """Memory across commands as told to the model (34a, 34b, 34g)"""

    def remembered(self, command, steps, outcomes, held, result, follow_ups=()):
        from action_server.llm import RememberedCommand
        return RememberedCommand(command, list(follow_ups), steps, outcomes, held, result)

    def test_earlier_commands_come_before_the_new_one(self):
        from action_server_msgs.msg import StepOutcome
        from action_server.llm import describe_request
        earlier = self.remembered("bring me an apple from the dinner table",
                                  [step("find", object="apple", source="dinner_table"),
                                   step("hand-over", object="apple", person="operator")],
                                  [StepOutcome(action="find", step=1, succeeded=False, reason="not_found")], [],
                                  "failed (not_found)", follow_ups=[("Which apple?", "any")])
        self.assertEqual("Earlier commands (oldest first):\n"
                         "Command 1: bring me an apple from the dinner table\n"
                         'The robot asked: "Which apple?"\n'
                         'The person answered: "any"\n'
                         "1. find(object=apple, source=dinner_table): failed, not_found\n"
                         "2. hand-over(object=apple, person=operator): not run\n"
                         "Result: failed (not_found). Held at the end: nothing held.\n"
                         "New command:\n"
                         "a banana then?", describe_request("a banana then?", memory=[earlier]))

    def test_a_command_without_steps_is_remembered_with_its_reply(self):
        from action_server.llm.planner import describe_memory
        self.assertEqual(["Earlier commands (oldest first):", "Command 1: bring me the stapler",
                          'Result: not done: "I do not know a stapler."', "New command:"],
                         describe_memory([self.remembered("bring me the stapler", [], [], None,
                                                          'not done: "I do not know a stapler."')]))

    def test_a_command_of_the_ner_parser_is_remembered_by_its_outcomes(self):
        from action_server_msgs.msg import EntityRef, Holding, StepOutcome
        from action_server.llm.planner import describe_memory
        outcomes = [StepOutcome(action="find", succeeded=True, entities=[EntityRef(id="coke-1", type="coke")]),
                    StepOutcome(action="pick-up", succeeded=True)]
        held = [Holding(arm="left", entity=EntityRef(id="coke-1", type="coke"))]
        self.assertEqual(["Command 1: bring me a coke (parsed without the language model)",
                          "- find: succeeded; handled coke-1 (coke)", "- pick-up: succeeded",
                          "Result: succeeded. Held at the end: (holding left coke-1) true; coke-1 is a coke."],
                         describe_memory([self.remembered("bring me a coke", None, outcomes, held, "succeeded")])[1:-1])

    def test_no_memory_no_block(self):
        from action_server.llm import describe_request
        self.assertEqual("go to the kitchen", describe_request("go to the kitchen", memory=[]))

    def test_memory_reaches_the_model(self):
        backend = FakeBackend(plan(step("navigate-to", destination="kitchen")))
        planner = LLMPlanner(backend, VOCABULARY, TestPlanner.INSTRUCTIONS)
        planner.plan("go there", memory=[self.remembered("bring me the stapler", [], [], None, "not done")])
        self.assertTrue(backend.requests[0][0]["content"].startswith("Earlier commands (oldest first):"))


class TestAnchors(unittest.TestCase):
    """Anchors: the short names of objects HERO handled (llm/anchors.py, 3f decisions 34c and 34l-34o)"""

    def outcome(self, action, step_number, entity=None, succeeded=True, facts=()):
        from action_server_msgs.msg import EntityRef, Fact, StepOutcome
        return StepOutcome(action=action, step=step_number, succeeded=succeeded,
                           entities=[EntityRef(id=entity[0], type=entity[1])] if entity else [],
                           effects=[Fact(predicate=f[0], arguments=list(f[1:-1]), state=f[-1]) for f in facts])

    def test_one_name_per_object_numbered_per_type_and_never_reused(self):
        from action_server.llm import Anchors
        anchors = Anchors()
        self.assertEqual(["apple-1", "apple-2", "coke-1", "apple-1"],
                         [anchors.name("a1", "apple"), anchors.name("a2", "apple"), anchors.name("c1", "coke"),
                          anchors.name("a1", "apple")])
        anchors.keep(["apple-2"])
        self.assertEqual(["apple-2"], anchors.names)
        self.assertEqual("apple-3", anchors.name("a3", "apple"))  # apple-1 is not given again while memory lasts
        anchors.clear()
        self.assertEqual("apple-1", anchors.name("a4", "apple"))

    def test_where_an_object_was_last(self):
        from action_server_msgs.msg import EntityRef, Holding
        from action_server.llm import Anchors
        from action_server.llm.anchors import AT, GIVEN, HELD
        anchors = Anchors()
        steps = [step("pick-up", object="apple", source="dinner_table"),
                 step("place", object="apple", destination="cabinet")]
        anchors.update(steps, [self.outcome("find", 1, ("a1", "apple"), facts=[("at", "a1", "dinner_table", 1)])], [])
        self.assertEqual(("a1", "apple", (AT, "dinner_table")), anchors.resolve("apple-1"))
        anchors.update(steps, [self.outcome("place", 2, ("a1", "apple"))], [])
        self.assertEqual((AT, "cabinet"), anchors.resolve("apple-1")[2])
        anchors.update([], [], [Holding(arm="arm_center", entity=EntityRef(id="a1", type="apple"))])
        self.assertEqual((HELD, "arm_center"), anchors.resolve("apple-1")[2])
        anchors.update([step("hand-over", object="apple-1", person="operator")],
                       [self.outcome("hand-over", 1, ("a1", "apple"))], [])
        self.assertEqual((GIVEN, "operator"), anchors.resolve("apple-1")[2])

    def test_the_model_is_told_anchors_not_world_model_ids(self):
        from action_server_msgs.msg import EntityRef, Holding
        from action_server.llm import Anchors
        anchors = Anchors()
        original = [self.outcome("find", 1, ("4235abc", "apple"), facts=[("at", "4235abc", "dinner_table", 1)])]
        outcomes, held = anchors.for_model(original, [Holding(arm="arm_center",
                                                              entity=EntityRef(id="4235abc", type="apple"))])
        self.assertEqual(("apple-1", ["apple-1", "dinner_table"], "apple-1"),
                         (outcomes[0].entities[0].id, outcomes[0].effects[0].arguments, held[0].entity.id))
        self.assertEqual("4235abc", original[0].entities[0].id)  # what the robot reported stays as it was

    def anchors_with_apple_on_the_table(self):
        from action_server.llm import Anchors
        anchors = Anchors()
        anchors.update([], [self.outcome("find", 1, ("4235abc", "apple"), facts=[("at", "4235abc", "dinner_table", 1)])],
                       [])
        return anchors

    def test_the_schema_offers_the_anchors(self):
        anchors = self.anchors_with_apple_on_the_table()
        self.assertIn("apple-1", build_plan_schema(VOCABULARY, anchors)["$defs"]["object"]["enum"])
        self.assertNotIn("apple-1", build_plan_schema(VOCABULARY)["$defs"]["object"]["enum"])

    def test_an_anchor_becomes_the_object_and_is_fetched_where_it_was_last_seen(self):
        anchors = self.anchors_with_apple_on_the_table()
        recipe = compile_plan(plan(step("hand-over", object="apple-1", person="operator")), VOCABULARY, anchors)
        self.assertEqual({"id": "4235abc", "type": "apple"}, recipe["actions"][0]["object"])
        self.assertEqual({"id": "dinner_table"}, recipe["actions"][0]["source-location"])

    def test_an_anchor_given_away_or_in_an_action_for_a_kind_is_sent_back(self):
        anchors = self.anchors_with_apple_on_the_table()
        with self.assertRaisesRegex(PlanError, "kind of object"):
            compile_plan(plan(step("count-and-tell", object="apple-1", source="dinner_table")), VOCABULARY, anchors)
        anchors.update([step("hand-over", object="apple-1", person="operator")],
                       [self.outcome("hand-over", 1, ("4235abc", "apple"))], [])
        with self.assertRaisesRegex(PlanError, "was given to operator"):
            compile_plan(plan(step("pick-up", object="apple-1")), VOCABULARY, anchors)


class StubClient(object):
    """Stands in for openai.OpenAI: records the request and returns one prepared message"""
    def __init__(self, content='{"status": "ok"}', refusal=None):
        self.request = None
        self._message = SimpleNamespace(content=content, refusal=refusal)
        self.chat = SimpleNamespace(completions=SimpleNamespace(create=self._create))

    def _create(self, **request):
        self.request = request
        return SimpleNamespace(choices=[SimpleNamespace(message=self._message, finish_reason="stop")],
                               usage=SimpleNamespace(prompt_tokens=10, completion_tokens=5))


@unittest.skipIf(*NO_OPENAI)
class TestBackend(unittest.TestCase):
    SCHEMA = {"type": "object", "properties": {}, "required": [], "additionalProperties": False}
    MESSAGES = [{"role": "user", "content": "go to the kitchen"}]

    def _settings(self, **overrides):
        settings = Settings(provider="openai", model="some-model", api_key="secret")
        for name, value in overrides.items():
            setattr(settings, name, value)
        return settings

    def test_asks_for_structured_output(self):
        client = StubClient()
        completion = OpenAIBackend(self._settings(), client).complete("instructions", self.MESSAGES, self.SCHEMA)

        self.assertEqual('{"status": "ok"}', completion.text)
        self.assertEqual((10, 5), (completion.prompt_tokens, completion.completion_tokens))
        self.assertEqual("some-model", client.request["model"])
        self.assertEqual([{"role": "system", "content": "instructions"}] + self.MESSAGES, client.request["messages"])
        self.assertEqual({"type": "json_schema",
                          "json_schema": {"name": "plan", "strict": True, "schema": self.SCHEMA}},
                         client.request["response_format"])
        self.assertNotIn("temperature", client.request)  # reasoning models reject it

    def test_ping_is_the_smallest_request(self):
        client = StubClient(content="ok")
        answer = OpenAIBackend(self._settings(), client).ping()

        self.assertEqual("ok", answer.text)
        self.assertEqual({"model": "some-model",
                          "messages": [{"role": "user", "content": "Reply with the word ok."}]}, client.request)

    def test_temperature_is_sent_when_set(self):
        client = StubClient()
        OpenAIBackend(self._settings(temperature=0.0), client).complete("instructions", self.MESSAGES, self.SCHEMA)
        self.assertEqual(0.0, client.request["temperature"])

    def test_without_structured_output_the_schema_is_in_the_instructions(self):
        client = StubClient()
        OpenAIBackend(self._settings(response_format="json_object"), client).complete(
            "instructions", self.MESSAGES, self.SCHEMA)

        self.assertEqual({"type": "json_object"}, client.request["response_format"])
        self.assertIn(json.dumps(self.SCHEMA), client.request["messages"][0]["content"])

    def test_refusal_and_empty_answer_are_errors(self):
        for client in (StubClient(refusal="I cannot help with that"), StubClient(content=None)):
            with self.assertRaises(BackendError):
                OpenAIBackend(self._settings(), client).complete("instructions", self.MESSAGES, self.SCHEMA)


class StubPost(object):
    """Stands in for requests.Session: records the request and returns one prepared response"""
    def __init__(self, answer=None, status_code=200):
        self.headers = {}
        self.request = None
        self._answer = answer if answer is not None else {
            "stop_reason": "end_turn",
            "content": [{"type": "thinking", "thinking": ""}, {"type": "text", "text": '{"status": "ok"}'}],
            "usage": {"input_tokens": 10, "output_tokens": 5}}
        self._status_code = status_code

    def post(self, url, json, timeout):
        self.request = SimpleNamespace(url=url, headers=dict(self.headers), body=json, timeout=timeout)
        return SimpleNamespace(status_code=self._status_code, json=self._json, text=str(self._answer),
                               headers={"request-id": "req_1"})

    def _json(self):
        if isinstance(self._answer, str):
            raise ValueError("not JSON")
        return self._answer


class TestClaudeBackend(unittest.TestCase):
    SCHEMA = TestBackend.SCHEMA
    MESSAGES = TestBackend.MESSAGES

    def _settings(self, **overrides):
        settings = Settings(provider="foundry", model="my-deployment", api_key="secret",
                            base_url="https://resource.services.ai.azure.com/anthropic")
        for name, value in overrides.items():
            setattr(settings, name, value)
        return settings

    def test_asks_for_structured_output(self):
        post = StubPost()
        completion = ClaudeBackend(self._settings(), post).complete("instructions", self.MESSAGES, self.SCHEMA)

        self.assertEqual('{"status": "ok"}', completion.text)  # the text block, not the thinking block before it
        self.assertEqual((10, 5), (completion.prompt_tokens, completion.completion_tokens))
        self.assertEqual("https://resource.services.ai.azure.com/anthropic/v1/messages", post.request.url)
        self.assertEqual({"x-api-key": "secret", "anthropic-version": "2026-10-21"}, post.request.headers)
        self.assertEqual((3.05, 20.0), post.request.timeout)  # (to connect, to answer)
        self.assertEqual({"model": "my-deployment", "max_tokens": 16000, "system": "instructions",
                          "messages": self.MESSAGES,
                          "output_config": {"format": {"type": "json_schema", "schema": self.SCHEMA}}},
                         post.request.body)

    def test_ping_is_the_smallest_request(self):
        post = StubPost({"stop_reason": "end_turn", "content": [{"type": "text", "text": "ok"}],
                         "usage": {"input_tokens": 15, "output_tokens": 5}})
        answer = ClaudeBackend(self._settings(effort="low"), post).ping()

        self.assertEqual("ok", answer.text)
        self.assertEqual({"model": "my-deployment", "max_tokens": 64,
                          "messages": [{"role": "user", "content": "Reply with the word ok."}]}, post.request.body)

    def test_ping_fails_on_a_wrong_key(self):
        post = StubPost({"error": {"message": "invalid key"}}, status_code=401)
        with self.assertRaises(BackendError):
            ClaudeBackend(self._settings(), post).ping()

    def test_effort_is_sent_when_set(self):
        post = StubPost()
        ClaudeBackend(self._settings(effort="low"), post).complete("instructions", self.MESSAGES, self.SCHEMA)
        self.assertEqual("low", post.request.body["output_config"]["effort"])

    def test_without_structured_output_the_schema_is_in_the_instructions(self):
        post = StubPost()
        ClaudeBackend(self._settings(response_format="json_object"), post).complete(
            "instructions", self.MESSAGES, self.SCHEMA)

        self.assertNotIn("output_config", post.request.body)
        self.assertIn(json.dumps(self.SCHEMA), post.request.body["system"])

    def test_failures_are_backend_errors(self):
        failures = {
            "refusal": StubPost({"stop_reason": "refusal", "content": [], "stop_details": {"category": None}}),
            "cut off": StubPost({"stop_reason": "max_tokens", "content": [{"type": "text", "text": '{"sta'}]}),
            "no text": StubPost({"stop_reason": "end_turn", "content": []}),
            "http error": StubPost({"error": {"message": "invalid key"}}, status_code=401),
            "not json": StubPost("<html>gateway</html>"),
        }
        for reason, post in failures.items():
            with self.assertRaises(BackendError, msg=reason):
                ClaudeBackend(self._settings(), post).complete("instructions", self.MESSAGES, self.SCHEMA)

    def test_error_names_the_cause_but_not_the_key(self):
        post = StubPost({"error": {"message": "invalid key"}}, status_code=401)
        with self.assertRaises(BackendError) as context:
            ClaudeBackend(self._settings(), post).complete("instructions", self.MESSAGES, self.SCHEMA)
        self.assertIn("HTTP 401", str(context.exception))
        self.assertIn("invalid key", str(context.exception))
        self.assertNotIn("secret", str(context.exception))


class StubRun(object):
    """Stands in for subprocess.run; remembers the command and prints the given answer of the Claude Code CLI"""

    def __init__(self, answer=None, returncode=0, stderr=""):
        self.answer = answer if answer is not None else {
            "type": "result", "subtype": "success", "is_error": False, "stop_reason": "end_turn",
            "result": '{"status":"ok"}', "structured_output": {"status": "ok"},
            "usage": {"input_tokens": 2, "cache_creation_input_tokens": 800, "cache_read_input_tokens": 0,
                      "output_tokens": 5}}
        self.returncode = returncode
        self.stderr = stderr
        self.command = None
        self.kwargs = None

    def __call__(self, command, **kwargs):
        self.command = command
        self.kwargs = kwargs
        stdout = self.answer if isinstance(self.answer, str) else json.dumps(self.answer)
        return SimpleNamespace(returncode=self.returncode, stdout=stdout, stderr=self.stderr)

    def option(self, name):
        return self.command[self.command.index(name) + 1]


class TestClaudeCodeBackend(unittest.TestCase):
    SCHEMA = TestBackend.SCHEMA
    MESSAGES = TestBackend.MESSAGES

    def _settings(self, **overrides):
        settings = Settings(provider="claude_code", model="haiku", api_key=None, timeout=60.0)
        for name, value in overrides.items():
            setattr(settings, name, value)
        return settings

    def test_asks_for_structured_output_without_tools(self):
        run = StubRun()
        completion = ClaudeCodeBackend(self._settings(), run).complete("instructions", self.MESSAGES, self.SCHEMA)

        self.assertEqual({"status": "ok"}, json.loads(completion.text))
        self.assertEqual((802, 5), (completion.prompt_tokens, completion.completion_tokens))
        self.assertEqual(["claude", "-p"], run.command[:2])
        self.assertEqual(self.SCHEMA, json.loads(run.option("--json-schema")))
        self.assertEqual(("instructions", "haiku", "", "", "json"),
                         (run.option("--system-prompt"), run.option("--model"), run.option("--tools"),
                          run.option("--setting-sources"), run.option("--output-format")))
        self.assertEqual(self.MESSAGES[0]["content"], run.kwargs["input"])
        self.assertEqual(60.0, run.kwargs["timeout"])

    def test_a_corrected_plan_writes_out_the_conversation(self):
        run = StubRun()
        messages = self.MESSAGES + [{"role": "assistant", "content": "{}"},
                                    {"role": "user", "content": "That plan cannot be executed"}]
        ClaudeCodeBackend(self._settings(), run).complete("instructions", messages, self.SCHEMA)
        self.assertEqual("User: {}\n\nYou: {{}}\n\nUser: That plan cannot be executed".format(
            self.MESSAGES[0]["content"]), run.kwargs["input"])

    def test_json_object_puts_the_schema_in_the_instructions(self):
        run = StubRun(dict(StubRun().answer, structured_output=None))
        completion = ClaudeCodeBackend(self._settings(response_format="json_object", model=None), run).complete(
            "instructions", self.MESSAGES, self.SCHEMA)
        self.assertEqual('{"status":"ok"}', completion.text)
        self.assertNotIn("--json-schema", run.command)
        self.assertNotIn("--model", run.command)
        self.assertIn(json.dumps(self.SCHEMA), run.option("--system-prompt"))

    def test_failures_are_backend_errors(self):
        for reason, run in [
                ("not logged in", StubRun({"is_error": True, "subtype": "success",
                                           "result": "Not logged in · Please run /login"}, returncode=1)),
                ("no JSON", StubRun("error: unknown option", returncode=1)),
                ("no answer", StubRun({"is_error": False, "result": ""}))]:
            with self.assertRaises(BackendError, msg=reason):
                ClaudeCodeBackend(self._settings(), run).complete("instructions", self.MESSAGES, self.SCHEMA)

    def test_missing_cli_names_the_setting(self):
        def run(command, **kwargs):
            raise OSError("No such file or directory")
        with self.assertRaises(BackendError) as context:
            ClaudeCodeBackend(self._settings(), run).ping()
        self.assertIn("CLAUDE_CODE_PATH", str(context.exception))


class TestSettings(unittest.TestCase):
    def _env_file(self, text):
        handle, path = tempfile.mkstemp(suffix=".env")
        with os.fdopen(handle, "w") as f:
            f.write(text)
        self.addCleanup(os.remove, path)
        return path

    def test_openai_from_file(self):
        settings = load_settings(self._env_file("# comment\nLLM_MODEL=some-model\nOPENAI_API_KEY='secret'\n"),
                                 environ={})
        self.assertEqual(("openai", "some-model", "secret", "json_schema"),
                         (settings.provider, settings.model, settings.api_key, settings.response_format))
        self.assertNotIn("secret", settings.describe())

    def test_environment_overrules_the_file(self):
        settings = load_settings(self._env_file("LLM_MODEL=from-file\nOPENAI_API_KEY=secret\n"),
                                 environ={"LLM_MODEL": "from-environment"})
        self.assertEqual("from-environment", settings.model)

    def test_azure_needs_its_own_settings(self):
        path = self._env_file("LLM_PROVIDER=azure\nLLM_MODEL=deployment\nAZURE_OPENAI_API_KEY=secret\n"
                              "OPENAI_API_VERSION=2024-10-21\n")
        with self.assertRaises(SettingsError) as context:
            load_settings(path, environ={})
        self.assertIn("AZURE_OPENAI_ENDPOINT", str(context.exception))

    def test_foundry_accepts_the_resource_name_or_the_target_uri_of_the_portal(self):
        common = "LLM_PROVIDER=foundry\nLLM_MODEL=deployment\nANTHROPIC_FOUNDRY_API_KEY=secret\nLLM_EFFORT=low\n"
        expected = "https://resource.services.ai.azure.com/anthropic"
        for location in ("ANTHROPIC_FOUNDRY_RESOURCE=resource",
                         "ANTHROPIC_FOUNDRY_BASE_URL=https://resource.services.ai.azure.com/anthropic/",
                         "ANTHROPIC_FOUNDRY_BASE_URL=https://resource.services.ai.azure.com/anthropic/v1/messages"):
            settings = load_settings(self._env_file(common + location + "\n"), environ={})
            self.assertEqual((expected, "secret", "low"), (settings.base_url, settings.api_key, settings.effort),
                             msg=location)

        with self.assertRaises(SettingsError) as context:
            load_settings(self._env_file(common), environ={})
        self.assertIn("ANTHROPIC_FOUNDRY_RESOURCE", str(context.exception))

    def test_anthropic_uses_the_claude_api(self):
        settings = load_settings(self._env_file("LLM_PROVIDER=anthropic\nLLM_MODEL=m\nANTHROPIC_API_KEY=secret\n"),
                                 environ={})
        self.assertEqual("https://api.anthropic.com", settings.base_url)

    @unittest.skipIf(*NO_OPENAI)
    def test_the_provider_decides_the_backend(self):
        self.assertIsInstance(create_backend(Settings("foundry", "m", "k", base_url="https://x/anthropic")),
                              ClaudeBackend)
        self.assertIsInstance(create_backend(Settings("openai", "m", "k")), OpenAIBackend)
        self.assertIsInstance(create_backend(Settings("claude_code", None, None)), ClaudeCodeBackend)

    def test_claude_code_needs_no_key_nor_model(self):
        settings = load_settings(self._env_file("LLM_PROVIDER=claude_code\n"), environ={})
        self.assertEqual((None, None, "claude"), (settings.model, settings.api_key, settings.claude_code_path))

    def test_missing_key_names_the_setting_and_the_file(self):
        path = self._env_file("LLM_MODEL=some-model\nOPENAI_API_KEY=\n")
        with self.assertRaises(SettingsError) as context:
            load_settings(path, environ={})
        self.assertIn("OPENAI_API_KEY", str(context.exception))
        self.assertIn(path, str(context.exception))



def attributes(**given):
    """person_attributes as the model writes them: every attribute present, null when not mentioned"""
    full = {"gesture": None, "pose": None, "clothing_color": None, "garment": None}
    full.update(given)
    return full


class TestPersonAttributes(unittest.TestCase):
    def test_the_schema_offers_the_attributes_of_robot_smach_states(self):
        """The planner offers exactly the attributes that FindPeople can check (or knows it cannot)"""
        from robot_smach_states.util.entity_descriptions import PERSON_ATTRIBUTES
        offered = build_plan_schema(VOCABULARY)["$defs"]["person_attributes"]["properties"]
        self.assertEqual(set(PERSON_ATTRIBUTES), set(offered))
        for name, values in PERSON_ATTRIBUTES.items():
            self.assertEqual(set(values), set(offered[name]["anyOf"][0]["enum"]), name)

    def test_find_a_described_person(self):
        self.assertEqual([{"action": "find", "object": {"type": "person", "attributes": {"gesture": "waving"}},
                           "source-location": {"id": "kitchen", "type": "room"}}],
                         actions(step("find", person="someone", source="kitchen",
                                      person_attributes=attributes(gesture="waving"))))

    def test_guide_follow_and_hand_over_to_a_described_person(self):
        described = {"type": "person", "attributes": {"pose": "sitting", "clothing_color": "red"}}
        given = attributes(pose="sitting", clothing_color="red")
        self.assertEqual(described, actions(step("guide", person="someone", source="kitchen",
                                                 destination="living_room", person_attributes=given))[0]["object"])
        self.assertEqual(described, actions(step("follow", person="someone", source="kitchen",
                                                 person_attributes=given))[0]["target"])
        self.assertEqual(dict(described, location={"id": "living_room", "type": "room"}),
                         actions(step("hand-over", object="coke", person="someone", source="dinner_table",
                                      destination="living_room", person_attributes=given))[0]["target-location"])

    def test_tell_the_name_of_a_described_person(self):
        self.assertEqual([{"action": "tell-name-of-person",
                           "person": {"type": "person", "attributes": {"gesture": "pointing_left"}},
                           "location": {"id": "kitchen", "type": "room"}}],
                         actions(step("tell-name-of-person", person="someone", source="kitchen",
                                      person_attributes=attributes(gesture="pointing_left"))))
        # Without a description: the closest person at the place, as before
        self.assertEqual([{"action": "tell-name-of-person", "location": {"id": "kitchen", "type": "room"}}],
                         actions(step("tell-name-of-person", source="kitchen")))

    def test_no_attributes_leaves_the_person_as_before(self):
        self.assertEqual({"type": "person"},
                         actions(step("find", person="someone", source="kitchen",
                                      person_attributes=attributes()))[0]["object"])
        self.assertEqual({"type": "person"},
                         actions(step("find", person="someone", source="kitchen",
                                      person_attributes=None))[0]["object"])

    def test_the_operator_needs_no_description(self):
        self.assertEqual({"type": "person", "id": "operator"},
                         actions(step("follow", person="operator",
                                      person_attributes=attributes(gesture="waving")))[0]["target"])

    def test_rejects_wrong_attributes(self):
        rejected = {
            "unknown value": step("find", person="someone", source="kitchen",
                                  person_attributes=attributes(gesture="dancing")),
            "unknown attribute": step("find", person="someone", source="kitchen",
                                      person_attributes={"hair": "long"}),
            "attributes without a person": step("find", object="coke", source="kitchen",
                                                person_attributes=attributes(pose="sitting")),
        }
        for reason, bad_step in rejected.items():
            with self.assertRaises(PlanError, msg=reason):
                compile_plan(plan(bad_step), VOCABULARY)

    def test_the_prompt_lists_the_attributes(self):
        from action_server.llm.schema import describe_person_attributes
        text = describe_person_attributes()
        self.assertIn("- `gesture`: waving, raising_left_arm", text)
        self.assertIn("- `garment`:", text)

if __name__ == "__main__":
    unittest.main()
