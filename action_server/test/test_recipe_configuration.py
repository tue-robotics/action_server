"""
Regression tests of the task format: which actions a recipe configures into, on the mock robot.

A recipe is what the parsers (the LLM planner, the GPSR grammar, the NER) send to the action server. The task manager
turns it into a chain of actions, adding the steps a recipe leaves out: "bring me the coke from the dinner table" is one
hand-over, which configures into Find > PickUp > NavigateTo > HandOver. These tests pin those chains, so that a change
of the format or of an action shows up as a changed chain.

No robot and no roscore are needed: the mock robot only has to know the furniture and rooms of the environment. Every
recipe is configured in a child process with a time limit, so a recipe that makes the task manager loop forever fails
its test instead of blocking the whole run.

The tests marked expectedFailure describe known bugs: they state the behaviour we want, fail today, and must lose the
mark when the bug is fixed (an unexpected success fails the run).
"""
import copy
import io
import contextlib
import logging
import multiprocessing
import os
import unittest

os.environ["ROBOT_ENV"] = "impuls"

from ed.entity import from_entity_info  # noqa: E402
from ed_msgs.msg import EntityInfo  # noqa: E402
from grammar_parser.cfgparser import CFGParser  # noqa: E402
from robocup_knowledge import knowledge_loader  # noqa: E402
from robot_skills import get_robot  # noqa: E402

from action_server.llm import compile_plan  # noqa: E402
from action_server.llm.knowledge import load_vocabulary  # noqa: E402
from action_server.task_manager import TaskManager  # noqa: E402

TIME_LIMIT = 20.0  # seconds to configure one recipe; a normal recipe takes well under one
HANG = "hang"

_FORK = multiprocessing.get_context("fork")
_ROBOT = None


def _robot():
    """The mock robot, with the furniture and rooms of the environment as static entities"""
    global _ROBOT
    if _ROBOT is None:
        logging.getLogger("rosout").setLevel(logging.CRITICAL)
        common = knowledge_loader.load_knowledge("common")
        names = [location["name"] for location in common.locations] + list(common.location_rooms) + ["operator"]
        _ROBOT = get_robot("mockbot")
        _ROBOT.ed._static_entities = {name: from_entity_info(EntityInfo(id=name)) for name in names}
        _ROBOT.ed._dynamic_entities = {}
    return _ROBOT


def _person_search(action):
    """For a Find of a person: (the attributes it looks for, the state that searches), e.g.
    ({'gesture': 'waving'}, 'FindFirstPerson'); None for other actions"""
    semantics = getattr(action, "_semantics", None)
    if action.get_name() != "Find" or semantics is None or semantics.object.type != "person":
        return None
    machine = action._find_state_machines[0]
    return semantics.object.attributes, type(machine.get_children()["FIND_PERSON"]).__name__


def _search_reports_to_find(action):
    """
    Whether the person search's report reaches the find action, which asks the people who might fit and tells what
    failed (review B8, 37t, 37v): every FindPeople inside the find's state machine writes a probe, the action must read
    it back.
    """
    from robot_smach_states.human_interaction.find_people_in_room import FindPeople, PeopleSearchReport

    def searches(state):
        if isinstance(state, FindPeople):
            return [state]
        return [found for child in getattr(state, "get_children", dict)().values() for found in searches(child)]

    states = searches(action._find_state_machines[0])
    probe = PeopleSearchReport([("probe", ["garment"])], ["no camera image"])
    for state in states:
        state._search_report_designator.write(probe)
    return bool(states) and action._search_report.resolve() == probe


def _hold(robot, holding):
    """Put objects in the mock robot's arms, as an earlier task left them: {arm name: object type}"""
    for arm_name, object_type in (holding or {}).items():
        entity = from_entity_info(EntityInfo(id="held-" + object_type, type=object_type))
        robot._arms[arm_name].gripper.occupied_by = entity
        robot.ed._dynamic_entities[entity.uuid] = entity


def _configure_in_child(robot, recipe, queue, holding=None, attribute_sources=None):
    _hold(robot, holding)  # in the child process only: every recipe starts from its own arms
    robot.perception.person_attribute_sources = attribute_sources or {}  # as skills.yaml would set them
    task_manager = TaskManager(robot=robot)
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        try:
            result = task_manager.set_up_state_machine(recipe=copy.deepcopy(recipe))
            queue.put({"succeeded": result.succeeded, "missing_field": result.missing_field,
                       "message": result.message.strip(), "reason": result.reason,
                       "chain": [action.get_name() for action in task_manager._action_sequence],
                       "steps": [action.recipe_step for action in task_manager._action_sequence],
                       "unconfigured_step": task_manager.unconfigured_step,
                       "person_searches": [_person_search(action) for action in task_manager._action_sequence
                                           if _person_search(action)],
                       "unchecked_attributes": [action._unchecked_attributes for action in task_manager._action_sequence
                                                if _person_search(action)],
                       "searches_report_to_find": [_search_reports_to_find(action)
                                                   for action in task_manager._action_sequence
                                                   if _person_search(action)],
                       "person_ids": [action._semantics.object.id for action in task_manager._action_sequence
                                      if _person_search(action)],
                       "navigation": [type(action._navigation_state_machine).__name__
                                      for action in task_manager._action_sequence
                                      if action.get_name() == "NavigateTo"]})
        except Exception as e:  # a crash is a result too
            queue.put({"succeeded": False, "missing_field": "", "message": "crashed: {}: {}".format(
                type(e).__name__, e), "chain": []})


def configure(recipe, holding=None, attribute_sources=None):
    """
    Configure a recipe (the list of actions) on the mock robot.

    Example: configure([{"action": "pick-up", "object": {"type": "coke"}, "source-location": {"id": "dinner_table"}}])
    gives {"succeeded": True, "missing_field": "", "message": "", "chain": ["Find", "PickUp"]}.

    :param holding: what the arms hold before the task, {arm name: object type}
    :param attribute_sources: the robot's person_attribute_sources (skills.yaml), e.g. {"garment": "vlm"}; None: none
    :return: dict with succeeded, missing_field (e.g. "[0].source-location"), message and chain (the action names),
        or HANG when the task manager did not finish within TIME_LIMIT
    """
    robot = _robot()
    queue = _FORK.Queue()
    child = _FORK.Process(target=_configure_in_child, args=(robot, recipe, queue, holding, attribute_sources))
    child.start()
    child.join(TIME_LIMIT)
    if child.is_alive():
        child.kill()
        child.join()
        return HANG
    return queue.get(timeout=5)


# Short ways to write recipes
def at(furniture):
    return {"id": furniture}


def room(name):
    return {"type": "room", "id": name}


def person(name, location=None):
    p = {"type": "person", "id": name}
    if location:
        p["location"] = location
    return p


OPERATOR = person("operator")
COKE = {"type": "coke"}
APPLE = {"type": "apple"}
DRINK = {"category": "drink"}
FOOD = {"category": "food"}
IT = {"type": "reference"}


class RecipeTestCase(unittest.TestCase):
    def assertChain(self, recipe, chain, holding=None):
        """The recipe configures, into exactly this chain of actions (holding: {arm name: object type} beforehand)"""
        result = configure(recipe, holding)
        self.assertNotEqual(HANG, result, "configuring {} did not finish".format(recipe))
        self.assertTrue(result["succeeded"], "{} did not configure: {}".format(recipe, result))
        self.assertEqual(chain, result["chain"], recipe)

    def assertAsks(self, recipe, missing_field):
        """The recipe does not configure: HERO has to ask for this field"""
        result = configure(recipe)
        self.assertNotEqual(HANG, result, "configuring {} did not finish".format(recipe))
        self.assertFalse(result["succeeded"], recipe)
        self.assertEqual(missing_field, result["missing_field"], recipe)


class TestObjects(RecipeTestCase):
    def test_find_an_object_by_type(self):
        self.assertChain([{"action": "find", "object": COKE, "source-location": at("dinner_table")}], ["Find"])

    def test_find_an_object_by_category(self):
        self.assertChain([{"action": "find", "object": DRINK, "source-location": at("dinner_table")}], ["Find"])

    def test_pick_up_by_type(self):
        self.assertChain([{"action": "pick-up", "object": COKE, "source-location": at("dinner_table")}],
                         ["Find", "PickUp"])

    def test_pick_up_by_category(self):
        self.assertChain([{"action": "pick-up", "object": DRINK, "source-location": at("dinner_table")}],
                         ["Find", "PickUp"])

    def test_pick_up_needs_a_source(self):
        self.assertAsks([{"action": "pick-up", "object": COKE}], "[0].source-location")

    def test_hand_over_fetches_the_object(self):
        self.assertChain([{"action": "hand-over", "object": COKE, "source-location": at("dinner_table"),
                           "target-location": OPERATOR}],
                         ["Find", "PickUp", "NavigateTo", "HandOver"])

    def test_hand_over_to_a_named_person_finds_the_person(self):
        self.assertChain([{"action": "hand-over", "object": COKE, "source-location": at("dinner_table"),
                           "target-location": person("anna", at("couch_long"))}],
                         ["Find", "PickUp", "Find", "NavigateTo", "HandOver"])

    def test_place_fetches_the_object(self):
        self.assertChain([{"action": "place", "object": COKE, "source-location": at("dinner_table"),
                           "target-location": at("cabinet")}],
                         ["Find", "PickUp", "NavigateTo", "Place"])

    def test_place_what_was_picked_up(self):
        self.assertChain([{"action": "pick-up", "object": COKE, "source-location": at("dinner_table")},
                          {"action": "place", "object": IT, "target-location": at("cabinet")}],
                         ["Find", "PickUp", "NavigateTo", "Place"])

    def test_every_action_carries_the_number_of_its_recipe_action(self):
        """The steps set-up adds before an action belong to that action, so an outcome can be told per plan step"""
        result = configure([{"action": "pick-up", "object": COKE, "source-location": at("dinner_table")},
                            {"action": "place", "object": IT, "target-location": at("cabinet")}])
        self.assertEqual(["Find", "PickUp", "NavigateTo", "Place"], result["chain"])
        self.assertEqual([1, 1, 2, 2], result["steps"])

    def test_a_refused_action_is_named_by_its_number(self):
        # The mock robot has two arms: the third pick-up is refused
        result = configure([{"action": "pick-up", "object": COKE, "source-location": at("dinner_table")},
                            {"action": "pick-up", "object": APPLE, "source-location": at("dinner_table")},
                            {"action": "pick-up", "object": BANANA, "source-location": at("dinner_table")}])
        self.assertEqual(("gripper_full", 3), (result["reason"], result["unconfigured_step"]), result)

    def test_an_object_seen_before_is_fetched_and_placed_by_its_id(self):
        """An anchor of the planner (3f): the recipe names the object by its world-model id and type"""
        seen = {"id": "e3f1", "type": "coke"}
        self.assertChain([{"action": "pick-up", "object": seen, "source-location": at("dinner_table")},
                          {"action": "place", "object": seen, "target-location": at("cabinet")}],
                         ["Find", "PickUp", "NavigateTo", "Place"])

    def test_the_held_object_named_by_its_id_is_placed_without_fetching(self):
        self.assertChain([{"action": "place", "object": {"id": "held-coke", "type": "coke"},
                           "target-location": at("cabinet")}],
                         ["NavigateTo", "Place"], holding={"leftArm": "coke"})

    def test_another_object_of_the_type_held_is_not_the_one_named(self):
        """Holding a coke does not mean holding the coke seen before: that one is fetched"""
        result = configure([{"action": "place", "object": {"id": "e3f1", "type": "coke"},
                             "source-location": at("dinner_table"), "target-location": at("cabinet")}],
                           holding={"leftArm": "coke"})
        self.assertIn("PickUp", result["chain"], result)

    def test_place_what_was_found(self):
        # The second Find is redundant (an action added before another gets no context), but it is today's chain
        self.assertChain([{"action": "find", "object": COKE, "source-location": at("dinner_table")},
                          {"action": "place", "object": IT, "target-location": at("cabinet")}],
                         ["Find", "Find", "PickUp", "NavigateTo", "Place"])

    def test_ask_for_help_then_fetch_from_where_the_person_put_it(self):
        self.assertChain([{"action": "ask-for-help", "sentence": "Could you put the coke on the cabinet?"},
                          {"action": "hand-over", "object": COKE, "source-location": at("cabinet"),
                           "target-location": {"type": "person", "id": "operator"}}],
                         ["AskForHelp", "Find", "PickUp", "NavigateTo", "HandOver"])

    def test_count_objects(self):
        self.assertChain([{"action": "count-and-tell", "object": COKE, "location": at("dinner_table")}],
                         ["CountAndTell"])

    def test_inspect_furniture(self):
        self.assertChain([{"action": "inspect", "entity": at("dinner_table")}], ["Inspect"])


class TestCategories(RecipeTestCase):
    """An object asked for by category ("a drink"): HERO fetches one, and knows what it holds"""

    def test_hand_over_a_category_fetches_it(self):
        self.assertChain([{"action": "hand-over", "object": DRINK, "source-location": at("dinner_table"),
                           "target-location": OPERATOR}],
                         ["Find", "PickUp", "NavigateTo", "HandOver"])

    def test_place_a_category_fetches_it(self):
        # Before, an arm "holding None" matched an empty arm, so place skipped the fetch
        self.assertChain([{"action": "place", "object": DRINK, "source-location": at("dinner_table"),
                           "target-location": at("cabinet")}],
                         ["Find", "PickUp", "NavigateTo", "Place"])

    def test_hand_over_what_was_found_by_category(self):
        # Before, pick-up and hand-over disagreed on "already holding it" and asked each other forever
        self.assertChain([{"action": "find", "object": DRINK, "source-location": at("dinner_table")},
                          {"action": "hand-over", "object": IT, "target-location": OPERATOR}],
                         ["Find", "Find", "PickUp", "NavigateTo", "HandOver"])

    def test_a_held_coke_is_a_drink(self):
        self.assertChain([{"action": "pick-up", "object": COKE, "source-location": at("dinner_table")},
                          {"action": "hand-over", "object": DRINK, "target-location": OPERATOR}],
                         ["Find", "PickUp", "NavigateTo", "HandOver"])

    def test_a_held_drink_is_not_food(self):
        # Before, "None == None" made the held drink count as the requested food; now the food must be fetched, and
        # the step does not say where from
        self.assertAsks([{"action": "pick-up", "object": DRINK, "source-location": at("dinner_table")},
                         {"action": "hand-over", "object": FOOD, "target-location": OPERATOR}],
                        "[1].source-location")

    def test_a_held_drink_is_not_necessarily_a_coke(self):
        self.assertAsks([{"action": "pick-up", "object": DRINK, "source-location": at("dinner_table")},
                         {"action": "hand-over", "object": COKE, "target-location": OPERATOR}],
                        "[1].source-location")

    def test_an_object_without_type_or_category_fails_instead_of_hanging(self):
        result = configure([{"action": "pick-up", "object": {}, "source-location": at("dinner_table")}])
        self.assertNotEqual(HANG, result)
        self.assertFalse(result["succeeded"])
        self.assertEqual("", result["missing_field"])


BANANA = {"type": "banana"}


class TestHeldObjects(RecipeTestCase):
    """
    What the arms hold is known while a task is set up (3d): it starts from the robot's arms, pick-up adds to it,
    place and hand-over remove from it, other steps pass it on. The mock robot has two grasping arms.
    """

    def assertRefused(self, recipe, reason, holding=None):
        """The recipe does not configure, for this reason, and HERO does not move (no action is set up)"""
        result = configure(recipe, holding)
        self.assertNotEqual(HANG, result, "configuring {} did not finish".format(recipe))
        self.assertFalse(result["succeeded"], recipe)
        self.assertEqual(reason, result["reason"], result)
        return result

    def test_an_object_held_before_the_task_has_a_locked_arm_as_place_needs(self):
        # place's state machine refuses an arm designator that cannot be locked (found in simulation)
        from robocup_knowledge import knowledge_loader
        from robot_smach_states.util.designators import LockingDesignator
        from action_server.actions.util.carrying import held_by_robot
        robot = get_robot("mockbot")
        _hold(robot, {"leftArm": "coke"})
        [entry] = held_by_robot(robot, knowledge_loader.load_knowledge("common"))
        self.assertIsInstance(entry["arm-designator"], LockingDesignator)
        self.assertTrue(entry["arm-designator"]._locked)
        self.assertEqual(("coke", "drink"), (entry["object"]["type"], entry["object"]["category"]))

    def test_an_explicit_drive_keeps_the_held_object(self):
        # Known issue #4: after a navigate-to step HERO forgot what it holds and asked what to pick up
        self.assertChain([{"action": "pick-up", "object": COKE, "source-location": at("dinner_table")},
                          {"action": "navigate-to", "target-location": at("cabinet")},
                          {"action": "place", "object": IT, "target-location": at("cabinet")}],
                         ["Find", "PickUp", "NavigateTo", "Place"])

    def test_placing_what_is_already_held_needs_no_fetch(self):
        self.assertChain([{"action": "place", "object": COKE, "target-location": at("cabinet")}],
                         ["NavigateTo", "Place"], holding={"leftArm": "coke"})
        self.assertChain([{"action": "place", "object": DRINK, "target-location": at("cabinet")}],
                         ["NavigateTo", "Place"], holding={"leftArm": "coke"})
        self.assertChain([{"action": "place", "object": IT, "target-location": at("cabinet")}],
                         ["NavigateTo", "Place"], holding={"leftArm": "coke"})

    def test_handing_over_what_is_already_held_needs_no_fetch(self):
        result = configure([{"action": "hand-over", "object": COKE, "target-location": OPERATOR}],
                           holding={"leftArm": "coke"})
        self.assertTrue(result["succeeded"], result)
        self.assertNotIn("PickUp", result["chain"])
        self.assertEqual("HandOver", result["chain"][-1])

    def test_picking_up_what_is_already_held_grasps_nothing_new(self):
        self.assertChain([{"action": "pick-up", "object": COKE, "source-location": at("dinner_table")}],
                         ["PickUp"], holding={"leftArm": "coke"})

    def test_a_free_arm_picks_up_the_next_object(self):
        self.assertChain([{"action": "pick-up", "object": APPLE, "source-location": at("dinner_table")}],
                         ["Find", "PickUp"], holding={"leftArm": "coke"})

    def test_with_every_arm_full_a_pick_up_is_refused_before_moving(self):
        # Known issue #2: HERO drove off and inspected, and only failed at the grasp
        result = self.assertRefused([{"action": "pick-up", "object": BANANA, "source-location": at("dinner_table")}],
                                    "gripper_full", holding={"leftArm": "coke", "rightArm": "apple"})
        self.assertEqual([], result["chain"])

    def test_planned_pick_ups_fill_the_arms_too(self):
        self.assertRefused([{"action": "pick-up", "object": COKE, "source-location": at("dinner_table")},
                            {"action": "pick-up", "object": APPLE, "source-location": at("dinner_table")},
                            {"action": "pick-up", "object": BANANA, "source-location": at("dinner_table")}],
                           "gripper_full")

    def test_placing_frees_an_arm_for_the_next_pick_up(self):
        self.assertChain([{"action": "place", "object": COKE, "target-location": at("cabinet")},
                          {"action": "pick-up", "object": BANANA, "source-location": at("dinner_table")}],
                         ["NavigateTo", "Place", "Find", "PickUp"], holding={"leftArm": "coke", "rightArm": "apple"})


class TestPeopleAndPlaces(RecipeTestCase):
    def test_navigate_to_a_room(self):
        self.assertChain([{"action": "navigate-to", "target-location": room("kitchen")}], ["NavigateTo"])

    def test_navigate_to_furniture(self):
        self.assertChain([{"action": "navigate-to", "target-location": at("dinner_table")}], ["NavigateTo"])

    def test_navigate_to_the_operator(self):
        self.assertChain([{"action": "navigate-to", "target-location": OPERATOR}], ["NavigateTo"])

    def test_find_someone(self):
        self.assertChain([{"action": "find", "object": {"type": "person"}, "source-location": room("kitchen")}],
                         ["Find"])

    def test_find_a_named_person(self):
        self.assertChain([{"action": "find", "object": person("anna"), "source-location": room("kitchen")}],
                         ["Find"])

    def test_guide_finds_the_person_first(self):
        self.assertChain([{"action": "guide", "object": person("anna"), "source-location": room("kitchen"),
                           "target-location": room("living_room")}],
                         ["Find", "Guide"])

    def test_follow_the_operator(self):
        self.assertChain([{"action": "follow", "target": OPERATOR}], ["Follow"])

    def test_follow_a_named_person_finds_the_person_first(self):
        self.assertChain([{"action": "follow", "target": person("anna"), "location-from": room("kitchen")}],
                         ["Find", "Follow"])

    def test_tell_the_name_of_a_person(self):
        self.assertChain([{"action": "tell-name-of-person", "location": room("kitchen")}],
                         ["Find", "TellNameOfPerson"])

    def test_say(self):
        self.assertChain([{"action": "say", "sentence": "hello"}], ["Say"])


class TestDescribedPeople(RecipeTestCase):
    """A person described instead of named ("the waving person"): the attributes reach the search of Find"""
    WAVING = {"type": "person", "attributes": {"gesture": "waving"}}

    def assertSearch(self, recipe, chain, searches):
        result = configure(recipe)
        self.assertNotEqual(HANG, result, "configuring {} did not finish".format(recipe))
        self.assertTrue(result["succeeded"], "{} did not configure: {}".format(recipe, result))
        self.assertEqual(chain, result["chain"])
        self.assertEqual(searches, [tuple(s) for s in result["person_searches"]])

    def test_find_a_described_person(self):
        self.assertSearch([{"action": "find", "object": self.WAVING, "source-location": room("kitchen")}],
                          ["Find"], [({"gesture": "waving"}, "FindFirstPerson")])

    def test_a_named_person_is_found_by_name(self):
        self.assertSearch([{"action": "find", "object": person("anna"), "source-location": room("kitchen")}],
                          ["Find"], [(None, "FindPerson")])

    def test_someone_is_the_closest_person_as_before(self):
        self.assertSearch([{"action": "find", "object": {"type": "person"}, "source-location": room("kitchen")}],
                          ["Find"], [(None, "FindPerson")])

    def test_guide_a_described_person(self):
        self.assertSearch([{"action": "guide", "object": self.WAVING, "source-location": room("kitchen"),
                            "target-location": room("living_room")}],
                          ["Find", "Guide"], [({"gesture": "waving"}, "FindFirstPerson")])

    def test_follow_a_described_person(self):
        self.assertSearch([{"action": "follow", "target": self.WAVING, "location-from": room("kitchen")}],
                          ["Find", "Follow"], [({"gesture": "waving"}, "FindFirstPerson")])

    def test_hand_over_to_a_described_person(self):
        target = dict(self.WAVING, location=room("living_room"))
        self.assertSearch([{"action": "hand-over", "object": COKE, "source-location": at("dinner_table"),
                            "target-location": target}],
                          ["Find", "PickUp", "Find", "NavigateTo", "HandOver"],
                          [({"gesture": "waving"}, "FindFirstPerson")])

    def test_tell_the_name_of_a_described_person(self):
        self.assertSearch([{"action": "tell-name-of-person", "location": room("kitchen"),
                            "person": {"type": "person", "attributes": {"gesture": "pointing_left"}}}],
                          ["Find", "TellNameOfPerson"], [({"gesture": "pointing_left"}, "FindFirstPerson")])

    def test_tell_the_name_of_the_closest_person_as_before(self):
        self.assertSearch([{"action": "tell-name-of-person", "location": room("kitchen")}],
                          ["Find", "TellNameOfPerson"], [(None, "FindPerson")])

    def test_navigate_to_a_described_person(self):
        target = dict(self.WAVING, location=room("living_room"))
        self.assertSearch([{"action": "navigate-to", "target-location": target}],
                          ["Find", "NavigateTo"], [({"gesture": "waving"}, "FindFirstPerson")])

    def test_an_unnamed_person_keeps_no_name(self):
        """The find of a described person keeps the recipe's id (none), so that it reports "a person" or the description,
        not "someone" (area 11 simulation: "I found someone in the kitchen")"""
        recipe = [{"action": "find", "object": self.WAVING, "source-location": room("kitchen")}]
        self.assertEqual([None], configure(recipe)["person_ids"])
        recipe = [{"action": "find", "object": person("anna"), "source-location": room("kitchen")}]
        self.assertEqual(["anna"], configure(recipe)["person_ids"])

    def test_navigate_to_what_a_find_found_drives_to_within_the_robots_distance_of_it(self):
        """Every entity from the step before, a person or an object, is driven to within the robot's approach distance
        of its shape, or of its position when it has none (NavigateToObserve). A person in ED has no shape, so no area
        'near' (area 11 simulation: the drive to the found person was unreachable, 'it doesn't have a shape'; design
        review: decided by the entity, not by its type's name)"""
        go_there = {"action": "navigate-to", "target-location": IT}
        for found in ({"action": "find", "object": self.WAVING, "source-location": room("kitchen")},
                      {"action": "find", "object": COKE, "source-location": at("dinner_table")}):  # fmt: skip
            self.assertEqual(["NavigateToObserve"], configure([found, go_there])["navigation"], found["object"])
        target = dict(self.WAVING, location=room("living_room"))
        self.assertEqual(["NavigateToObserve"],
                         configure([{"action": "navigate-to", "target-location": target}])["navigation"])

    def test_an_attribute_no_source_of_the_robot_judges_is_said_to_be_unchecked(self):
        """The unchecked attributes follow the robot's sources (skills.yaml), not a fixed list (37k, 37s)"""
        recipe = [{"action": "find", "object": {"type": "person", "attributes": {"gesture": "waving",
                                                                                "garment": "jacket"}},
                   "source-location": room("kitchen")}]  # fmt: skip
        self.assertEqual([["garment"]], configure(recipe)["unchecked_attributes"])  # the people pipeline only
        self.assertEqual([[]], configure(recipe, attribute_sources={"garment": "vlm"})["unchecked_attributes"])
        everything_vlm = {"gesture": "vlm", "pose": "vlm", "clothing_color": "vlm", "garment": "vlm"}
        self.assertEqual([[]], configure(recipe, attribute_sources=everything_vlm)["unchecked_attributes"])

    def test_the_search_tells_the_find_what_it_could_not_check(self):
        """B8: find wires its designator into FindPersonInRoom, so what the search could not check reaches the result"""
        recipe = [{"action": "find", "object": self.WAVING, "source-location": room("kitchen")}]
        self.assertEqual([True], configure(recipe, attribute_sources={"gesture": "vlm"})["searches_report_to_find"])

    def test_a_wrong_source_configuration_does_not_configure(self):
        recipe = [{"action": "find", "object": self.WAVING, "source-location": room("kitchen")}]
        result = configure(recipe, attribute_sources={"gesture": "clip"})
        self.assertFalse(result["succeeded"])
        self.assertIn("Unknown attribute source 'clip'", result["message"])


class TestGrammarRecipes(RecipeTestCase):
    """The GPSR grammar of the environment: the recipe of a sentence, and its chain (golden recipes)"""

    @classmethod
    def setUpClass(cls):
        knowledge = knowledge_loader.load_knowledge("challenge_gpsr")
        cls.parser = CFGParser.fromstring(knowledge.grammar)
        cls.target = knowledge.grammar_target

    def parse(self, sentence):
        return self.parser.parse_raw(self.target, sentence.split())["actions"]

    def test_find_a_category_in_a_room(self):
        recipe = self.parse("find the drink in the kitchen")
        self.assertEqual([{"action": "find", "object": DRINK, "source-location": room("kitchen")}], recipe)
        self.assertChain(recipe, ["Find"])

    def test_bring_me(self):
        recipe = self.parse("bring me the coke from the dinner_table")
        self.assertEqual([{"action": "hand-over", "source-location": at("dinner_table"),
                           "target-location": OPERATOR, "object": COKE}], recipe)
        self.assertChain(recipe, ["Find", "PickUp", "NavigateTo", "HandOver"])

    def test_bring_to_a_person_without_a_source(self):
        recipe = self.parse("bring the coke to anna at the couch_long")
        self.assertEqual([{"action": "hand-over", "target-location": person("anna", at("couch_long")),
                           "object": COKE}], recipe)
        self.assertAsks(recipe, "[0].source-location")

    def test_put_it(self):
        recipe = self.parse("put it on the dinner_table")
        self.assertEqual([{"action": "place", "target-location": at("dinner_table"), "object": IT}], recipe)
        # Nothing is held and "it" refers to nothing, so HERO asks what to pick up
        self.assertAsks(recipe, "[0].object")

    def test_go_to_a_room(self):
        recipe = self.parse("go to the kitchen")
        self.assertEqual([{"action": "navigate-to", "target-location": room("kitchen")}], recipe)
        self.assertChain(recipe, ["NavigateTo"])

    def test_take_and_put(self):
        recipe = self.parse("take the apple from the dinner_table and put it on the cabinet")
        self.assertEqual([{"action": "pick-up", "object": APPLE, "source-location": at("dinner_table")},
                          {"action": "place", "target-location": at("cabinet"), "object": IT}], recipe)
        self.assertChain(recipe, ["Find", "PickUp", "NavigateTo", "Place"])


class TestPlannerRecipes(RecipeTestCase):
    """Plans of the LLM planner, compiled for the environment: the recipe the planner sends, and its chain"""

    @classmethod
    def setUpClass(cls):
        cls.vocabulary = load_vocabulary()

    def compile(self, *steps):
        full_steps = []
        for s in steps:
            full = {"action": None, "object": None, "person": None, "source": None, "destination": None,
                    "sentence": None}
            full.update(s)
            full_steps.append(full)
        plan = {"understanding": "", "assessment": "", "substitutions": [], "status": "ok", "steps": full_steps,
                "reply": ""}
        return compile_plan(plan, self.vocabulary)["actions"]

    def test_bring_me_a_coke(self):
        recipe = self.compile({"action": "hand-over", "object": "coke", "person": "operator",
                               "source": "dinner_table"})
        self.assertChain(recipe, ["Find", "PickUp", "NavigateTo", "HandOver"])

    def test_find_a_drink(self):
        recipe = self.compile({"action": "find", "object": "drink", "source": "dinner_table"})
        self.assertEqual(DRINK, recipe[0]["object"])
        self.assertChain(recipe, ["Find"])

    def test_bring_me_a_drink(self):
        recipe = self.compile({"action": "hand-over", "object": "drink", "person": "operator",
                               "source": "dinner_table"})
        self.assertEqual(DRINK, recipe[0]["object"])
        self.assertChain(recipe, ["Find", "PickUp", "NavigateTo", "HandOver"])

    def test_put_some_food_on_the_cabinet(self):
        recipe = self.compile({"action": "place", "object": "food", "source": "dinner_table",
                               "destination": "cabinet"})
        self.assertEqual(FOOD, recipe[0]["object"])
        self.assertChain(recipe, ["Find", "PickUp", "NavigateTo", "Place"])

    def test_pick_up_and_place_it(self):
        recipe = self.compile({"action": "pick-up", "object": "apple", "source": "dinner_table"},
                              {"action": "place", "object": "it", "destination": "cabinet"})
        self.assertChain(recipe, ["Find", "PickUp", "NavigateTo", "Place"])

    def test_guide_a_person(self):
        recipe = self.compile({"action": "guide", "person": "anna", "source": "kitchen",
                               "destination": "living_room"})
        self.assertChain(recipe, ["Find", "Guide"])

    def test_go_to_a_room(self):
        recipe = self.compile({"action": "navigate-to", "destination": "kitchen"})
        self.assertChain(recipe, ["NavigateTo"])


if __name__ == "__main__":
    unittest.main()
