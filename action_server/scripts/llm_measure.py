#!/usr/bin/env python
"""
Measure the models of the robot's jobs on their real work: the planner's request (its instructions, schema and a
command) and the VLM tools of robot_skills.vlm on a camera image (check: one yes-or-no question; describe: an object's
type, category and colour from the environment's object list). Each request alone, then all at the same time, with
the GPU memory of every process (start perception first to see the whole budget, e.g. on HERO2).

    llm_measure.py                                     the planner and check, 5 rounds, a drawn test image
    LLM_PROFILE=local llm_measure.py --jobs planner check describe --image frame.jpg --rounds 10 \
        --output hero2-qwen3.5-4b.json
    llm_measure.py --jobs check --question "is the door open?" --image door.jpg
    llm_measure.py --jobs describe --image frame.jpg --box 200 180 240 260

A camera frame can be saved with the sim-validation skill's vlm_camera_check.py (--save). The first request of each is
reported apart: the server has nothing cached yet. Needs ROBOT_ENV (the planner's vocabulary, the object list) and the
model of each job (llm_client.yaml: the planner job, and the vlm job for check and describe; LLM_PROFILE chooses the
profile).
"""

import argparse
import json
import os
import statistics
import subprocess
import sys
import threading
import time

import cv2

# Use the code of the checkout this script is in, also when that is a git worktree
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from llm_client import SettingsError, for_job  # noqa: E402
from robocup_knowledge import load_knowledge  # noqa: E402
from robot_skills import vlm  # noqa: E402
from robot_skills.vlm import load_vlm_config  # noqa: E402
from robot_smach_states.util.entity_descriptions import (  # noqa: E402
    OBJECT_ATTRIBUTE_MEANINGS,
    object_attributes_to_describe,
)

from action_server.llm import LLMPlanner, describe_request, load_vocabulary  # noqa: E402
from action_server.llm.knowledge import KnowledgeError  # noqa: E402
from action_server.llm.planner import load_instructions  # noqa: E402

COMMAND = "bring me a coke from the dinner table and then tell me a joke"
QUESTION = "is there a red can on the table?"
JOBS = ("planner", "check", "describe")


class GpuSampler(object):
    """Samples the GPU's used memory in the background, to find the peak while requests run"""

    def __init__(self, interval=0.2):
        self.peak = 0
        self._interval = interval
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self._thread.join()

    def _run(self):
        while not self._stop.is_set():
            used = gpu_memory()[0]
            if used is not None:
                self.peak = max(self.peak, used)
            time.sleep(self._interval)


def gpu_memory():
    """
    The GPU's memory now, from nvidia-smi.

    Example: (5312, 16376, [("llama-server", 3900), ("python3", 1200)])

    :return: (MiB used, MiB total, [(process name, MiB)]); (None, None, []) without nvidia-smi
    """
    try:
        used, total = (
            subprocess.check_output(
                ["nvidia-smi", "--query-gpu=memory.used,memory.total", "--format=csv,noheader,nounits"],
                text=True,
                timeout=5,
            )
            .splitlines()[0]
            .split(",")
        )
        apps = subprocess.check_output(
            ["nvidia-smi", "--query-compute-apps=process_name,used_memory", "--format=csv,noheader,nounits"],
            text=True,
            timeout=5,
        )
    except (OSError, subprocess.SubprocessError, ValueError, IndexError):
        return None, None, []
    processes = []
    for line in apps.splitlines():
        if "," in line:
            name, memory = line.rsplit(",", 1)
            processes.append((os.path.basename(name.strip()), int(memory)))
    return int(used), int(total), processes


def test_image():
    """A drawn stand-in for a camera frame: a table with a red can, a blue box and a yellow ball (BGR image)"""
    import numpy as np

    image = np.full((480, 640, 3), 230, np.uint8)
    cv2.rectangle(image, (120, 260), (520, 290), (90, 120, 160), -1)  # table top
    cv2.rectangle(image, (200, 180), (240, 260), (30, 30, 200), -1)  # red can
    cv2.rectangle(image, (300, 200), (400, 260), (200, 80, 30), -1)  # blue box
    cv2.circle(image, (460, 240), 20, (40, 220, 230), -1)  # yellow ball
    return image


def requests_of(jobs, args):
    """
    The request of each measured job: a function that sends it once and returns its Completion. check and describe
    are the VLM tools of robot_skills.vlm, both on llm_client's vlm job.

    :param jobs: names of JOBS
    :param args: command, image (a file; None for the drawn test image), question, box (for describe; None: the whole
        image is the object)
    :return: dict name -> (description of the job's model, function)
    """
    found = {}
    # One variable per job: a function reads its variables when it runs, so shared names would send every request to
    # the last job made
    if "planner" in jobs:
        planner_job = for_job("planner")
        planner = LLMPlanner(planner_job, load_vocabulary(), load_instructions())
        planner_messages = [{"role": "user", "content": describe_request(args.command)}]
        found["planner"] = (
            planner_job.describe(),
            lambda: planner_job.generate(planner.system_prompt, planner_messages, planner.schema, schema_name="plan"),
        )
    if "check" in jobs or "describe" in jobs:
        vlm_job, vlm_config = for_job("vlm"), load_vlm_config()  # the robot's model, prompts and settings
        image = cv2.imread(args.image) if args.image else test_image()
        if image is None:
            raise OSError("Cannot read the image {}".format(args.image))
    if "check" in jobs:
        found["check"] = (vlm_job.describe(), lambda: vlm.check(vlm_job, vlm_config, image, args.question).completion)
    if "describe" in jobs:
        attributes = object_attributes_to_describe(load_knowledge("common"), color=True)
        subject_region = vlm.region(*args.box) if args.box else None
        found["describe"] = (
            vlm_job.describe(),
            lambda: vlm.describe(
                vlm_job, vlm_config, image, attributes, "the object", subject_region, meanings=OBJECT_ATTRIBUTE_MEANINGS
            ).completion,
        )
    return found


def record(completion):
    """The numbers of one request, from the client and (llama-server) the server's own timing"""
    timings = completion.server_timings or {}
    speed = timings.get("predicted_per_second")
    if speed is None and completion.completion_tokens:
        speed = completion.completion_tokens / completion.latency
    return {
        "latency": completion.latency,
        "prompt_tokens": completion.prompt_tokens,
        "cached_tokens": completion.cached_tokens,
        "completion_tokens": completion.completion_tokens,
        "prompt_ms": timings.get("prompt_ms"),
        "tokens_per_second": speed,
        "profile": completion.profile,
    }


def summary(records):
    """
    One line for a list of records.

    Example: "n=5  latency 2.31 s (median 2.30, max 2.52)  tokens 3906 in (3886 cached) / 315 out  138 tok/s"
    """
    if not records:
        return "no answers"
    latencies = [r["latency"] for r in records]

    def median(key):
        values = [r[key] for r in records if r[key] is not None]
        return statistics.median(values) if values else None

    text = "n={}  latency {:.2f} s (median {:.2f}, max {:.2f})  tokens {} in ({} cached) / {} out".format(
        len(records), statistics.mean(latencies), statistics.median(latencies), max(latencies),
        median("prompt_tokens"), median("cached_tokens"), median("completion_tokens"))  # fmt: skip
    if median("prompt_ms") is not None:
        text += "  prompt {:.0f} ms".format(median("prompt_ms"))
    if median("tokens_per_second") is not None:
        text += "  {:.0f} tok/s".format(median("tokens_per_second"))
    return text


def run(send, rounds, failures):
    """Send a request `rounds` times; return the records, collecting the errors in `failures`"""
    records = []
    for _ in range(rounds):
        try:
            records.append(record(send()))
        except Exception as e:  # also in a thread of the together-phase, where an uncaught error would only end it
            failures.append("{}: {}".format(type(e).__name__, e))
    return records


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--jobs", nargs="+", default=["planner", "check"], choices=JOBS)
    parser.add_argument("--rounds", type=int, default=5, help="requests per job and measurement")
    parser.add_argument("--command", default=COMMAND, help="the planner's command")
    parser.add_argument("--image", help="JPEG or PNG for check and describe; default a drawn test image")
    parser.add_argument("--question", default=QUESTION, help="the yes-or-no question check asks")
    parser.add_argument("--box", nargs=4, type=int, metavar=("X_MIN", "Y_MIN", "X_MAX", "Y_MAX"),
                        help="the object's box for describe; default the whole image")  # fmt: skip
    parser.add_argument("--output", help="write every measurement to this JSON file")
    args = parser.parse_args()

    try:
        requests = requests_of(args.jobs, args)
    except (SettingsError, KnowledgeError, OSError, ValueError) as e:
        print("Cannot start: {}: {}".format(type(e).__name__, e))
        return 2
    used, total, processes = gpu_memory()
    results = {"jobs": {name: description for name, (description, _) in requests.items()}, "gpu_before": {
        "used_mib": used, "total_mib": total, "processes": processes}}  # fmt: skip
    for name, (description, _) in requests.items():
        print("{:8s} {}".format(name, description))
    print(
        "GPU before: {} of {} MiB; {}\n".format(
            used, total, ", ".join("{} {} MiB".format(n, m) for n, m in processes) or "no processes"
        )
    )

    failures = []
    with GpuSampler() as gpu:
        for name, (_, send) in requests.items():
            first = run(send, 1, failures)
            warm = run(send, args.rounds, failures)
            results[name] = {"first": first, "alone": warm}
            print("{:8s} first  {}".format(name, summary(first)))
            print("{:8s} alone  {}".format(name, summary(warm)))

        if len(requests) > 1:
            together = {name: [] for name in requests}
            for _ in range(args.rounds):
                threads = [threading.Thread(target=lambda n=name, s=send: together[n].extend(run(s, 1, failures)))
                           for name, (_, send) in requests.items()]  # fmt: skip
                for thread in threads:
                    thread.start()
                for thread in threads:
                    thread.join()
            for name, records in together.items():
                results[name]["together"] = records
                print("{:8s} with the others  {}".format(name, summary(records)))

    used, total, processes = gpu_memory()
    results["gpu_peak_mib"] = gpu.peak
    results["failures"] = failures
    print(
        "\nGPU peak while measuring: {}; after: {}".format(
            "{} of {} MiB".format(gpu.peak, total) if total else "unknown (no nvidia-smi)",
            ", ".join("{} {} MiB".format(n, m) for n, m in processes) or "no processes",
        )
    )
    for failure in failures:
        print("FAILED: {}".format(failure))
    if args.output:
        with open(args.output, "w") as f:
            json.dump(results, f, indent=2)
        print("Written to {}".format(args.output))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
