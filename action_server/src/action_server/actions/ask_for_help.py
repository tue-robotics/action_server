"""
A help request (tue_robocup challenge_gpsr/doc/GLOSSARY.md; LLM_PLANNING_DISCUSSION.md 5d, increment 3g, decisions
35a-35h): HERO asks a person to change something in the world that HERO cannot change itself, and waits until they say
it is done. The plan then continues with HERO's own steps, whose checks tell whether the help happened.

Example: after the grasp on the top shelf failed twice, ask-for-help with the sentence "Could you put the cereal from
the top shelf on the dinner table?" -> HERO says it, adds "Please tell me when it is done", and listens.
"""
import re

import rospy

import hmi
from .action import Action
from ..outcomes import NO_ANSWER, NOT_POSSIBLE

#: What a person says when they did what HERO asked, and when they cannot or will not (35f). Matched on the heard
#: sentence (lowercase, without punctuation); speech recognition only hears these, a typed answer can be anything.
DONE_PHRASES = ("done", "yes", "okay", "ok", "ready", "finished", "i did it", "it is done", "go ahead",
                "you can continue")
REFUSED_PHRASES = ("no", "i can not", "i cannot", "i cant", "i cannot do that", "i can not do that", "i cant do that",
                   "sorry no", "not now")

#: Seconds HERO listens without a gap, then after a reminder once more; nothing heard after both is `no answer` (35g)
LISTEN_SECONDS = (30.0, 30.0)

ASK_DONE = "Please tell me when it is done."
REMINDER = "I am still waiting. Please tell me when it is done."
NOT_UNDERSTOOD = "Sorry, I did not understand. Please say done when it is done, or no if you cannot."


def answer_of(sentence):
    """
    What a heard sentence means for a help request: "done", "refused" or None (not understood).

    Example: "I did it!" -> "done"; "I can't." -> "refused"; "no" -> "refused"; "maybe" -> None
    """
    words = " ".join(re.sub(r"[^a-z ]", " ", (sentence or "").lower().replace("'", "")).split())
    if words in DONE_PHRASES:
        return "done"
    if words in REFUSED_PHRASES:
        return "refused"
    return None


def grammar():
    """The grammar to listen with: every phrase of DONE_PHRASES and REFUSED_PHRASES, target T"""
    return "T -> " + " | ".join(DONE_PHRASES + REFUSED_PHRASES)


class AskForHelp(Action):
    """
    Ask a person to do something HERO cannot do itself, and wait for their answer.

    Parameters to pass to the configure() method are:
     - `sentence` (required): what HERO asks, e.g. "Could you open the dishwasher for me?"

    Outcome: succeeded when the person says it is done; failed with `not_possible` when they say they cannot (no
    replan: HERO stops and reports), with `no answer` when nothing is heard in both listening windows. No effects:
    the next step checks whether the help happened (35c).
    """

    def __init__(self):
        Action.__init__(self)
        self._required_field_prompts = {'sentence': "What should I ask for help with?"}
        self._required_skills = ['speech', 'hmi']

    def _configure(self, robot, config):
        self._robot = robot
        self._sentence = " ".join(str(config.semantics.get('sentence', '')).split())
        self._config_result.succeeded = True

    def _listen(self, seconds):
        """The meaning of what is heard within `seconds` ("done", "refused", None when not understood), or "silence\""""
        try:
            heard = self._robot.hmi.query(description="", grammar=grammar(), target="T", timeout=seconds)
        except hmi.TimeoutException:
            return "silence"
        rospy.loginfo("Help request: heard '{}'".format(heard.sentence))
        return answer_of(heard.sentence)

    def _start(self):
        self._robot.head.look_at_standing_person()
        self._robot.head.wait_for_motion_done()
        self._robot.speech.speak("{} {}".format(self._sentence, ASK_DONE), block=True)

        answer = "silence"
        for window, seconds in enumerate(LISTEN_SECONDS):
            if self._preempt_requested:
                return
            if window > 0:
                self._robot.speech.speak(REMINDER if answer == "silence" else NOT_UNDERSTOOD, block=True)
            answer = self._listen(seconds)
            if answer in ("done", "refused"):
                break

        if answer == "done":
            self._execute_result.succeeded = True
            self._execute_result.message = ' I asked "{}" and it is done. '.format(self._sentence)
            self._robot.speech.speak("Thank you!")
        elif answer == "refused":
            self._execute_result.fail(NOT_POSSIBLE, ' I asked "{}", but you could not help. '.format(self._sentence))
            self._robot.speech.speak("Okay, thank you anyway.")
        else:
            self._execute_result.fail(NO_ANSWER, ' I asked "{}", but nobody answered. '.format(self._sentence))

    def _cancel(self):
        self._preempt_requested = True
