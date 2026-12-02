#!/usr/bin/env python
"""
Measure the models of the robot's jobs on their real work: the planner's request (its instructions, schema and a
command) and a question about a camera image for the VLM job. Each job alone, then both at the same time, with the GPU
memory of every process (start perception first to see the whole budget, e.g. on HERO2).

    llm_measure.py                                     both jobs, 5 rounds, a drawn test image
    LLM_PROFILE=local llm_measure.py --image frame.jpg --rounds 10 --output hero2-qwen3.5-4b.json
    llm_measure.py --jobs vlm --question "Is the door open?" --image door.jpg

A camera frame can be saved with the sim-validation skill's vlm_camera_check.py (--save). The first request of a job is
reported apart: the server has nothing cached yet. Needs ROBOT_ENV (the planner's vocabulary) and the model of each job
(llm_client.yaml; LLM_PROFILE chooses the profile).
"""
import argparse
import json
import os
from contextlib import nullcontext
import statistics
import subprocess
import sys
import threading
import time

# Use the code of the checkout this script is in, also when that is a git worktree
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from llm_client import SettingsError, for_job  # noqa: E402
from llm_client.settings import read_values  # noqa: E402

from action_server.llm import LLMPlanner, describe_request, load_vocabulary  # noqa: E402
from action_server.llm.knowledge import KnowledgeError, find_knowledge_file  # noqa: E402

COMMAND = "bring me a coke from the dinner table and then tell me a joke"
VLM_INSTRUCTIONS = "You answer questions about camera images for a household robot, briefly."
VLM_QUESTION = "Which objects are on the table, and what colour is the largest one?"
VLM_SCHEMA = {
    "type": "object",
    "properties": {"objects": {"type": "array", "items": {"type": "string"}}, "answer": {"type": "string"}},
    "required": ["objects", "answer"],
    "additionalProperties": False,
}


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
        used, total = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=memory.used,memory.total", "--format=csv,noheader,nounits"],
            text=True,
            timeout=5,
        ).splitlines()[0].split(",")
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
    """A drawn stand-in for a camera frame: a table with a red can, a blue box and a yellow ball (JPEG bytes)"""
    import cv2
    import numpy as np

    image = np.full((480, 640, 3), 230, np.uint8)
    cv2.rectangle(image, (120, 260), (520, 290), (90, 120, 160), -1)  # table top
    cv2.rectangle(image, (200, 180), (240, 260), (30, 30, 200), -1)  # red can
    cv2.rectangle(image, (300, 200), (400, 260), (200, 80, 30), -1)  # blue box
    cv2.circle(image, (460, 240), 20, (40, 220, 230), -1)  # yellow ball
    return cv2.imencode(".jpg", image)[1].tobytes()


def requests_of(jobs, args):
    """
    The request each job sends: a function that sends it once and returns its Completion.

    :return: dict job name -> (description of the job's model, function)
    """
    found = {}
    # One variable per job: a function reads its variables when it runs, so shared names would send every request to
    # the last job made
    if "planner" in jobs:
        planner_job = for_job("planner")
        instructions = find_knowledge_file(read_values()[0].get("LLM_KNOWLEDGE_FILE")).read_text()
        planner = LLMPlanner(planner_job, load_vocabulary(), instructions)
        planner_messages = [{"role": "user", "content": describe_request(args.command)}]
        found["planner"] = (
            planner_job.describe(),
            lambda: planner_job.generate(planner.system_prompt, planner_messages, planner.schema, schema_name="plan"),
        )
    if "vlm" in jobs:
        vlm_job = for_job("vlm")
        with open(args.image, "rb") if args.image else nullcontext() as image_file:
            image = image_file.read() if image_file else test_image()
        vlm_messages = [{"role": "user", "content": args.question}]
        found["vlm"] = (
            vlm_job.describe(),
            lambda: vlm_job.generate(VLM_INSTRUCTIONS, vlm_messages, VLM_SCHEMA, images=[image]),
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
    parser.add_argument("--jobs", nargs="+", default=["planner", "vlm"], choices=["planner", "vlm"])
    parser.add_argument("--rounds", type=int, default=5, help="requests per job and measurement")
    parser.add_argument("--command", default=COMMAND, help="the planner's command")
    parser.add_argument("--image", help="JPEG or PNG for the VLM; default a drawn test image")
    parser.add_argument("--question", default=VLM_QUESTION, help="the question about the image")
    parser.add_argument("--output", help="write every measurement to this JSON file")
    args = parser.parse_args()

    try:
        requests = requests_of(args.jobs, args)
    except (SettingsError, KnowledgeError, OSError) as e:
        print("Cannot start: {}: {}".format(type(e).__name__, e))
        return 2
    used, total, processes = gpu_memory()
    results = {"jobs": {name: description for name, (description, _) in requests.items()}, "gpu_before": {
        "used_mib": used, "total_mib": total, "processes": processes}}  # fmt: skip
    for name, (description, _) in requests.items():
        print("{:8s} {}".format(name, description))
    print("GPU before: {} of {} MiB; {}\n".format(
        used, total, ", ".join("{} {} MiB".format(n, m) for n, m in processes) or "no processes"))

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
    print("\nGPU peak while measuring: {}; after: {}".format(
        "{} of {} MiB".format(gpu.peak, total) if total else "unknown (no nvidia-smi)",
        ", ".join("{} {} MiB".format(n, m) for n, m in processes) or "no processes"))
    for failure in failures:
        print("FAILED: {}".format(failure))
    if args.output:
        with open(args.output, "w") as f:
            json.dump(results, f, indent=2)
        print("Written to {}".format(args.output))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
