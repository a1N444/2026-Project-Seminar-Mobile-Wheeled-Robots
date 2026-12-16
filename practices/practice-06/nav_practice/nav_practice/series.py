import argparse
import json
import os
import signal
import subprocess
from pathlib import Path


def run_once(folder):
    command = [
        "ros2",
        "launch",
        "nav_practice",
        "run.launch.py",
        "gui:=false",
        f"output:={folder}",
    ]
    log_path = folder.with_suffix(".log")
    with log_path.open("w") as log:
        process = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
        try:
            process.wait(timeout=420)
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            raise

    result = folder / "result.json"
    if process.returncode or not result.exists():
        raise RuntimeError(f"Launch failed, see {folder}.log")
    summary = json.loads(result.read_text())
    # Keep the action and controller events next to the measured trajectory.
    if summary["success"]:
        events = (
            "[experiment]",
            "Received a goal",
            "Passing new path",
            "Reached the goal",
            "Goal succeeded",
            "Attempting",
            "Running spin",
            "Running backup",
        )
        lines = log_path.read_text().splitlines()
        selected = [line for line in lines if any(event in line for event in events)]
        (folder / "navigation.log").write_text("\n".join(selected) + "\n")
        log_path.unlink()
    print(
        f"{folder.name}: {summary['duration_s']:.2f} s, "
        f"contact steps: {summary['contact_steps']}, success: {summary['success']}",
        flush=True,
    )
    return summary["success"]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    folder = args.folder.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    results = []
    for number in range(1, 6):
        print(f"Starting run {number}/5", flush=True)
        results.append(run_once(folder / f"run_{number}"))
    if not all(results):
        raise SystemExit("Some runs failed the route checks")
