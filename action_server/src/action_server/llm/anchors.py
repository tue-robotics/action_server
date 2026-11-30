"""
Anchors: the short names the language model uses for objects HERO handled (LLM_PLANNING_DISCUSSION.md 5d, increment
3f, decisions 34c and 34l-34o; GLOSSARY.md Anchor).

The world model names a perceived object by 32 random characters (4235...94c2), which a model cannot copy reliably. An
anchor is the object's type and a number (apple-1): HERO tells the model about objects by their anchors, the model
may name an anchor in a plan, and compile_plan turns it back into the world-model id. Whether a later look sees the
same object is decided by the world model's association, not here.
"""
import copy

from action_server_msgs.msg import Fact

#: Where an anchored object was last: on a place (it can be fetched there), held by an arm, or given to a person
AT, HELD, GIVEN = "at", "held", "given"


class Anchors(object):
    def __init__(self):
        self._names = {}  # world-model id -> anchor
        self._ids = {}  # anchor -> (world-model id, type)
        self._counts = {}  # type -> the last number given
        self._last = {}  # anchor -> (AT, place) | (HELD, arm) | (GIVEN, person)

    def name(self, entity_id, entity_type):
        """
        The anchor of an object, given the first time it is asked for; one per world-model id, numbers per type
        counting up and not reused (34m).

        Example: name("4235...94c2", "apple") -> "apple-1"; the next apple -> "apple-2"; the first again -> "apple-1"
        """
        if entity_id in self._names:
            return self._names[entity_id]
        kind = entity_type or "object"
        self._counts[kind] = self._counts.get(kind, 0) + 1
        anchor = "{}-{}".format(kind, self._counts[kind])
        self._names[entity_id] = anchor
        self._ids[anchor] = (entity_id, entity_type)
        return anchor

    @property
    def names(self):
        """The anchors there are, in the order they were given"""
        return list(self._ids)

    def resolve(self, anchor):
        """
        :return: (world-model id, type, where it was last: (AT, place), (HELD, arm), (GIVEN, person) or None), or
            None for a name that is no anchor
        """
        if anchor not in self._ids:
            return None
        entity_id, entity_type = self._ids[anchor]
        return entity_id, entity_type, self._last.get(anchor)

    def update(self, steps, outcomes, held):
        """
        Learn from a task that ran: every object it found or handled gets an anchor, and where each one is now.

        Example: find (at e3f1 dinner_table) true -> apple-1 at the dinner table; then a succeeded place of step
        place(object=apple-1, destination=closet) -> apple-1 at the closet; a succeeded hand-over to the operator ->
        apple-1 given to the operator; held at the end by arm_center -> apple-1 held.

        :param steps: the plan steps of the task (Plan.answer["steps"]); None or [] when there is no plan
        :param outcomes: action_server_msgs/StepOutcome of the task, in order
        :param held: action_server_msgs/Holding at the end of the task
        """
        steps = steps or []
        for outcome in outcomes:
            for entity in outcome.entities:
                if entity.id:
                    self.name(entity.id, entity.type)
            for fact in outcome.effects:
                if fact.predicate == "at" and fact.state == Fact.STATE_TRUE and len(fact.arguments) == 2 and \
                        fact.arguments[0] in self._names:
                    self._last[self._names[fact.arguments[0]]] = (AT, fact.arguments[1])
            step = steps[outcome.step - 1] if 1 <= outcome.step <= len(steps) else {}
            if outcome.succeeded and outcome.action == step.get("action"):
                for entity in outcome.entities:
                    if entity.id not in self._names:
                        continue
                    if outcome.action == "place" and step.get("destination"):
                        self._last[self._names[entity.id]] = (AT, step["destination"])
                    elif outcome.action == "hand-over":
                        self._last[self._names[entity.id]] = (GIVEN, step.get("person") or "someone")
        for holding in held:
            if holding.entity.id:
                self._last[self.name(holding.entity.id, holding.entity.type)] = (HELD, holding.arm)

    def for_model(self, outcomes, held):
        """
        Copies of outcomes and what is held, with world-model ids replaced by anchors (in the entities and in the facts'
        arguments), as the model is told them. Objects without an anchor yet get one.

        Example: StepOutcome(entities=[EntityRef(id="4235...94c2", type="apple")], effects=[(at 4235...94c2 dinner_table)])
        -> StepOutcome(entities=[EntityRef(id="apple-1", type="apple")], effects=[(at apple-1 dinner_table)])
        """
        outcomes, held = copy.deepcopy(list(outcomes)), copy.deepcopy(list(held))
        for outcome in outcomes:
            for entity in outcome.entities:
                if entity.id:
                    entity.id = self.name(entity.id, entity.type)
            for fact in outcome.effects:
                fact.arguments = [self._names.get(argument, argument) for argument in fact.arguments]
        for holding in held:
            if holding.entity.id:
                holding.entity.id = self.name(holding.entity.id, holding.entity.type)
        return outcomes, held

    def keep(self, anchors):
        """Forget every anchor not in `anchors` (the ones memory still mentions); their numbers are not reused"""
        for anchor in [a for a in self._ids if a not in anchors]:
            entity_id, _ = self._ids.pop(anchor)
            self._names.pop(entity_id, None)
            self._last.pop(anchor, None)

    def clear(self):
        """Forget every anchor and start the numbers again (memory cleared)"""
        self.__init__()
