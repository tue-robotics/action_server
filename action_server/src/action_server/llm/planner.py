"""
Turns a command in natural language into a recipe for the action server, with a language model.
"""
import json
import logging
import re
from collections import namedtuple

import rospy
from llm_client import for_job
from llm_client.settings import read_values

from .knowledge import describe_vocabulary, find_knowledge_file, load_vocabulary, render_prompt
from .schema import PlanError, SAY_KEYWORDS, STATUS_OK, build_plan_schema, compile_plan, describe_actions, \
    describe_person_attributes


class _RospyHandler(logging.Handler):
    """Gives the records of a Python logger to rospy, so they reach the screen and /rosout"""

    def emit(self, record):
        message = self.format(record)
        if record.levelno >= logging.ERROR:
            rospy.logerr(message)
        elif record.levelno >= logging.WARNING:
            rospy.logwarn(message)
        elif record.levelno >= logging.INFO:
            rospy.loginfo(message)
        else:
            rospy.logdebug(message)


def forward_llm_client_logs():
    """
    llm_client logs with the standard logging module (it has no ROS); in a node those records would only reach the
    node's log file. This sends them to rospy: a fallback from the cloud, and every request when the configuration
    has logging: true. Only in a node: a script without one (llm_replan_test.py) keeps Python's own warnings on
    stderr, which its quieting of the rosout logger does not hide.
    """
    if not rospy.core.is_initialized():
        return
    logger = logging.getLogger("llm_client")
    if not any(isinstance(handler, _RospyHandler) for handler in logger.handlers):
        logger.addHandler(_RospyHandler())
        logger.setLevel(logging.INFO)
        logger.propagate = False


#: A task of the command that ran: the steps the model planned for it (Plan.answer["steps"]), the outcome of every step
#: that ran (action_server_msgs/StepOutcome) and what the robot held when it ended (action_server_msgs/Holding)
ExecutedTask = namedtuple("ExecutedTask", ["steps", "outcomes", "held"])

_STATES = {0: "unknown", 1: "true", 2: "false"}

#: A command HERO handled earlier, for memory across commands (LLM_PLANNING_DISCUSSION.md 5d, 34a-34g): what was said
#: (the command, and the questions and answers about it), the plan steps of its last try (Plan.answer["steps"]; empty
#: when the model answered without steps, None when the NER parser handled it), the outcomes of its last task
#: (action_server_msgs/StepOutcome, empty when no task ran), what the robot held at the end (action_server_msgs/Holding;
#: None when no task ran, so it is not known) and how it ended (e.g. "succeeded", "failed (not_found)", "not done: ...")
RememberedCommand = namedtuple("RememberedCommand", ["command", "follow_ups", "steps", "outcomes", "held", "result"])


#: A value that is one name, as every name in the plan schema is (dinner_table, it, raising_left_arm): written bare
_NAME = re.compile(r"^[\w-]+$")


def _value(value):
    """A value of a step in the call: a name as it is, any other text quoted ("enjoy your meal")"""
    text = str(value)
    return text if _NAME.match(text) else json.dumps(text, ensure_ascii=False)


def describe_step(step):
    """
    One planned step as a call with every role the model gave, in the names and order it wrote them. Nothing is listed
    here: whatever the plan schema has (schema.build_plan_schema) is written, so a new role needs no change. Roles
    that are null are left out; a role whose value is an object (the person attributes) is written as its fields.

    Example: {"action": "hand-over", "object": "apple", "person": "operator", "source": "dinner_table", ...}
    -> 'hand-over(object=apple, person=operator, source=dinner_table)'
    Example: {"action": "say", "sentence": "the time is 3 pm", ...} -> 'say(sentence="the time is 3 pm")'
    Example: {"action": "find", "person": "someone", "person_attributes": {"gesture": "waving", ...}, ...}
    -> 'find(person=someone, gesture=waving)'
    """
    arguments = []
    for role, value in step.items():
        if role == "action" or value in (None, "", {}, []):
            continue
        if isinstance(value, dict):
            arguments += ["{}={}".format(name, _value(v)) for name, v in value.items() if v not in (None, "")]
        else:
            arguments.append("{}={}".format(role, _value(value)))
    return "{}({})".format(step.get("action"), ", ".join(arguments))


def describe_outcomes(action, outcomes):
    """
    What came of one planned step, from the outcomes of the steps the robot ran for it (set-up can add steps before an
    action, e.g. a drive before a hand-over): succeeded or failed with its reason, what it handled, the checked facts.

    Example: "pick-up", [find succeeded, pick-up failed grasp_failed]
    -> "failed, grasp_failed; handled apple-3 (apple); (at apple-3 dinner_table) true; (holding arm_center apple-3) false"
    Example: "hand-over", [navigate-to failed unreachable] -> "failed, unreachable in navigate-to"
    Example: "hand-over", [] -> "not run"

    :param action: the action of the planned step, e.g. "hand-over"
    :param outcomes: action_server_msgs/StepOutcome of the steps that ran for it, in order
    """
    if not outcomes:
        return "not run"
    failed = next((o for o in outcomes if not o.succeeded), None)
    if failed is None:
        parts = ["succeeded"]
    else:
        parts = ["failed, " + (failed.reason or "no reason") +
                 (" in " + failed.action if failed.action and failed.action != action else "")]
    entities = []
    for entity in (e for o in outcomes for e in o.entities):
        if entity.id not in [e.id for e in entities]:
            entities.append(entity)
    if entities:
        parts.append("handled " + ", ".join("{} ({})".format(e.id, e.type) if e.type else e.id for e in entities))
    parts += ["({} {}) {}".format(e.predicate, " ".join(e.arguments), _STATES.get(e.state, "unknown"))
              for o in outcomes for e in o.effects]
    return "; ".join(parts)


def describe_held(held):
    """
    What the robot holds, as facts, with what each held entity is.

    Example: [Holding(arm="arm_center", entity=EntityRef(id="coke-1", type="coke"))]
    -> "Now: (holding arm_center coke-1) true; coke-1 is a coke."
    Example: [] -> "Now: nothing held."
    """
    if not held:
        return "Now: nothing held."
    facts = ["(holding {} {}) true".format(h.arm, h.entity.id) for h in held]
    kinds = ["{} is a {}".format(h.entity.id, h.entity.type) for h in held if h.entity.type]
    return "Now: {}.".format("; ".join(facts + kinds))


def describe_follow_ups(follow_ups):
    """
    The questions the robot asked about a command and the answers, one line each.

    Example: [("Which table?", "the dinner table")]
    -> ['The robot asked: "Which table?"', 'The person answered: "the dinner table"']
    """
    lines = []
    for question, answer in follow_ups:
        lines += ['The robot asked: "{}"'.format(" ".join(question.split())),
                  'The person answered: "{}"'.format(" ".join(answer.split()))]
    return lines


def _held_at_the_end(held):
    """What was held when a remembered command ended, as facts; empty when that is not known (no task ran)"""
    if held is None:
        return ""
    return " Held at the end: {}.".format(describe_held(held)[len("Now: "):].rstrip("."))


def _result_line(remembered):
    """How a remembered command ended, e.g. 'Result: failed (not_found). Held at the end: nothing held.'"""
    result = remembered.result.rstrip()
    return "Result: {}{}{}".format(result, "" if result[-1:] in '."!?' else ".", _held_at_the_end(remembered.held))


def describe_remembered_command(number, remembered):
    """
    A command HERO handled earlier with a plan (34a): the command, its questions and answers, the last try as calls
    per plan step with what came of them (as in a replan), and how it ended. One function, so the form can be replaced as
    a whole.

    Example:
        Command 1: bring me an apple from the dinner table
        1. find(object=apple, source=dinner_table): failed, not_found
        2. hand-over(object=apple, person=operator): not run
        Result: failed (not_found). Held at the end: nothing held.

    :param number: its number in memory, 1 = the oldest
    :param remembered: RememberedCommand with plan steps
    """
    lines = ["Command {}: {}".format(number, remembered.command)] + describe_follow_ups(remembered.follow_ups)
    for index, step in enumerate(remembered.steps, 1):
        outcomes = [o for o in remembered.outcomes if o.step == index]
        lines.append("{}. {}: {}".format(index, describe_step(step), describe_outcomes(step.get("action"), outcomes)))
    lines.append(_result_line(remembered))
    return lines


def describe_unplanned_command(number, remembered):
    """
    A command HERO handled earlier without a plan of the model (34g): the model answered without steps (unsupported,
    or a question that was not answered), or the NER parser handled it and only its outcomes per action are known.
    One function, so the form can be replaced as a whole.

    Example: Command 2: bring me the stapler / Result: not done: "I do not know a stapler."
    Example: Command 3: bring me a coke (parsed without the language model) / - find: succeeded; handled ... /
             Result: failed (grasp_failed). Held at the end: nothing held.

    :param number: its number in memory, 1 = the oldest
    :param remembered: RememberedCommand without plan steps
    """
    lines = ["Command {}: {}{}".format(number, remembered.command,
                                        " (parsed without the language model)" if remembered.steps is None else "")]
    lines += describe_follow_ups(remembered.follow_ups)
    lines += ["- {}: {}".format(o.action or "the task", describe_outcomes(o.action, [o])) for o in remembered.outcomes]
    lines.append(_result_line(remembered))
    return lines


def describe_memory(memory):
    """
    The commands HERO handled earlier, oldest first, each with describe_remembered_command (a plan) or
    describe_unplanned_command (no plan), then the marker of the new command. Empty without memory.

    :param memory: list of RememberedCommand, oldest first
    """
    if not memory:
        return []
    lines = ["Earlier commands (oldest first):"]
    for number, remembered in enumerate(memory, 1):
        describe = describe_remembered_command if remembered.steps else describe_unplanned_command
        lines += describe(number, remembered)
    lines.append("New command:")
    return lines


def describe_history(history):
    """
    What happened with the command so far, for a replan: per try every planned step as a call, numbered, with what
    came of it (describe_outcomes), then what the robot holds now. The robot's instructions file explains this form to
    the model.

    Example:
        What happened (try 1):
        1. find(object=apple, source=dinner_table): succeeded; handled apple-3 (apple); (at apple-3 dinner_table) true
        2. pick-up(object=apple, source=dinner_table): failed, grasp_failed; (holding arm_center apple-3) false
        3. hand-over(object=apple, person=operator): not run
        Now: nothing held.
        Plan what is left of the command.

    :param history: list of ExecutedTask, oldest first; the outcomes name their planned step (StepOutcome.step)
    """
    lines = []
    for number, task in enumerate(history, 1):
        lines.append("What happened (try {}):".format(number))
        for index, step in enumerate(task.steps, 1):
            outcomes = [o for o in task.outcomes if o.step == index]
            lines.append("{}. {}: {}".format(index, describe_step(step), describe_outcomes(step.get("action"),
                                                                                           outcomes)))
        # Not part of a step: the task was refused or stopped between two steps
        lines += ["The task: {}".format(describe_outcomes("", [o]))
                  for o in task.outcomes if not 1 <= o.step <= len(task.steps)]
    lines.append(describe_held(history[-1].held if history else []))
    lines.append("Plan what is left of the command.")
    return lines


def describe_request(command, follow_ups=(), history=(), memory=()):
    """
    :param command: what the user said
    :param follow_ups: (question of the robot, answer of the user) pairs about this command
    :param history: list of ExecutedTask: tasks of this command that ran and failed, for a replan
    :param memory: list of RememberedCommand: the commands before this one, oldest first
    :return: the earlier commands, then the command with the questions and answers that followed it, and what happened
        when its tasks ran, as told to the model. The robot's instructions file explains this form to the model.
    """
    lines = describe_memory(memory) + [command] + describe_follow_ups(follow_ups)
    if history:
        lines += describe_history(history)
    return "\n".join(lines)


class Plan(object):
    def __init__(self, command, answer, recipe, completions):
        """
        :param command: what the user said
        :param answer: the plan as the model wrote it, see schema.build_plan_schema
        :param recipe: {"actions": [...]} for the action server; no actions when the status is not ok
        :param completions: the answers of the model that led to this plan, one per request
        """
        self.command = command
        self.answer = answer
        self.recipe = recipe
        self.completions = completions

    @property
    def status(self):
        return self.answer["status"]

    @property
    def ok(self):
        """True when there is a recipe to execute"""
        return self.status == STATUS_OK

    @property
    def assessment(self):
        """After a failed task: the model's sentence on what went wrong and what it tries now; empty otherwise"""
        return self.answer.get("assessment", "")

    @property
    def reply(self):
        """What the robot should say to the user: a confirmation, a question, or why it cannot do it"""
        return self.answer.get("reply", "")

    @property
    def latency(self):
        return sum(c.latency for c in self.completions)


class LLMPlanner(object):
    def __init__(self, backend, vocabulary, instructions):
        """
        :param backend: llm_client Backend: generate(system_prompt, messages, schema, schema_name), e.g. llm_client's
            for_job("planner")
        :param vocabulary: Vocabulary of the environment
        :param instructions: text of the robot's instructions file, with {{placeholders}}
        """
        self._backend = backend
        self._vocabulary = vocabulary
        self.schema = build_plan_schema(vocabulary)

        values = describe_vocabulary(vocabulary)
        values["actions"] = describe_actions()
        values["say_keywords"] = ", ".join(SAY_KEYWORDS)
        values["person_attributes"] = describe_person_attributes()
        self.system_prompt = render_prompt(instructions, values)

    @classmethod
    def from_config(cls, job=None):
        """
        The robot's planner: the model of llm_client's planner job (the bringup's parameters/llm/llm_client.yaml,
        LLM_PROFILE for a test), the instructions of the bringup (or LLM_KNOWLEDGE_FILE), the environment in ROBOT_ENV

        :param job: llm_client Job; default for_job("planner")
        :raises llm_client.SettingsError: when the configuration is missing or wrong
        :raises KnowledgeError: when the instructions file is missing
        """
        forward_llm_client_logs()
        job = job or for_job("planner")
        instructions = find_knowledge_file(read_values()[0].get("LLM_KNOWLEDGE_FILE")).read_text()
        rospy.loginfo("LLM planner: {}".format(job.describe()))
        return cls(job, load_vocabulary(), instructions)

    def plan(self, command, follow_ups=(), history=(), memory=(), anchors=None):
        """
        :param command: what the user said
        :param follow_ups: what was asked and answered about this command since, as (question of the robot, answer
            of the user) pairs. The model plans the whole command again with those answers.
        :param history: list of ExecutedTask: the tasks of this command that ran, for a replan; the model then plans
            what is left of the command (describe_history)
        :param memory: list of RememberedCommand: the commands HERO handled before this one, oldest first
            (describe_memory); the model uses them when the command refers back to them
        :param anchors: llm.anchors.Anchors that history and memory are told in: the model may name those objects
            (apple-1), and the recipe gets their world-model ids. None for none.
        :return: Plan
        :raises BackendError: when the model cannot be reached
        :raises PlanError: when the model gives a plan that cannot be executed, also after it was told why
        """
        messages = [{"role": "user", "content": describe_request(command, follow_ups, history, memory)}]
        # The objects the model may name: the environment's, and the anchors of memory (only then built per request)
        schema = build_plan_schema(self._vocabulary, anchors) if anchors is not None and anchors.names else self.schema
        completions = []

        # One correction: a plan that cannot be compiled is sent back once with the reason
        for attempt in range(2):
            completion = self._backend.generate(self.system_prompt, messages, schema, schema_name="plan")
            completions.append(completion)
            try:
                answer = json.loads(completion.text)
                recipe = compile_plan(answer, self._vocabulary, anchors)
            except (ValueError, PlanError) as e:
                rospy.logwarn("LLM planner: plan for '{}' rejected: {}".format(command, e))
                if attempt == 1:
                    raise PlanError("No usable plan for '{}': {}".format(command, e))
                messages += [{"role": "assistant", "content": completion.text},
                             {"role": "user", "content": "That plan cannot be executed: {}. "
                                                         "Give a corrected plan.".format(e)}]
                continue

            rospy.loginfo("LLM planner: '{}' -> {} ({:.1f} s{})".format(
                command, recipe, completion.latency, ", " + completion.profile if completion.profile else ""))
            return Plan(command, answer, recipe, completions)
