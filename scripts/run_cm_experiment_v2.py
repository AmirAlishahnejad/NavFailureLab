#!/usr/bin/env python3

import argparse
import fcntl
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import yaml


def timestamp():
    return datetime.now(timezone.utc).strftime(
        "%Y%m%dT%H%M%S_%fZ"
    )


def save_json(path, data):
    path.write_text(json.dumps(data, indent=4))


def check_environment():
    expected = {
        "ROS_DISTRO": "humble",
        "ROS_DOMAIN_ID": "77",
        "ROS_LOCALHOST_ONLY": "1",
        "TURTLEBOT3_MODEL": "burger",
        "GAZEBO_MASTER_URI": "http://127.0.0.1:11377",
    }

    for key, value in expected.items():
        if os.environ.get(key) != value:
            raise RuntimeError(f"Incorrect environment: {key}")


def check_idle():
    # Refuse to start over an existing Gazebo session
    with socket.socket() as sock:
        sock.settimeout(1)
        if sock.connect_ex(("127.0.0.1", 11377)) == 0:
            raise RuntimeError("Gazebo port 11377 is already in use")

    result = subprocess.run(
        ["ros2", "node", "list", "--no-daemon"],
        capture_output=True,
        text=True,
        timeout=20,
        check=True,
    )

    nodes = [
        line for line in result.stdout.splitlines()
        if line.strip().startswith("/")
    ]

    if nodes:
        raise RuntimeError(
            "Existing ROS nodes detected: " + ", ".join(nodes)
        )


def start_process(command, logfile, env):
    with logfile.open("x") as stream:
        return subprocess.Popen(
            command,
            stdout=stream,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
        )


def stop_process(process):
    if process is None:
        return

    # Signal only the process group created by this runner
    for sig, grace in [
        (signal.SIGINT, 15),
        (signal.SIGTERM, 5),
        (signal.SIGKILL, 2),
    ]:
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            process.poll()
            return

        deadline = time.monotonic() + grace

        while time.monotonic() < deadline:
            process.poll()

            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                return

            time.sleep(0.2)

    process.poll()


def wait_for_spawn(process, logfile, timeout=180):
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError("Gazebo launch exited unexpectedly")

        text = logfile.read_text(errors="replace")

        if "Successfully spawned entity [burger]" in text:
            return

        if "Spawn service failed" in text:
            raise RuntimeError("Robot spawn failed")

        time.sleep(0.5)

    raise TimeoutError("Robot spawn timeout")


def run_trial(root, scenario_file, scenario,
              controller, trial_dir, gui):

    trial_dir.mkdir(parents=True, exist_ok=False)

    ros_logs = trial_dir / "ros_logs"
    ros_logs.mkdir()

    env = os.environ.copy()
    env["ROS_LOG_DIR"] = str(ros_logs)
    env["PYTHONUNBUFFERED"] = "1"

    initial = scenario["initial_pose"]
    seed = int(scenario["seed"])

    config = root / "configs" / "collision_monitor" / f"{controller}.yaml"

    shutil.copy2(config, trial_dir / "controller.yaml")

    map_file = root / scenario.get(
        "map",
        "simulation/maps/turtlebot3_world.yaml"
    )

    world_file = root / scenario.get(
        "world",
        "simulation/worlds/turtlebot3_world_metrics_lite.world"
    )

    if not map_file.is_file():
        raise FileNotFoundError(map_file)

    if not world_file.is_file():
        raise FileNotFoundError(world_file)

    simulation_command = [
        "ros2", "launch",
        str(root / "simulation/turtlebot3.launch.py"),
        f"gui:={gui}",
        f"world:={world_file}",
        f"seed:={seed}",
        f"x:={initial['x']}",
        f"y:={initial['y']}",
        f"yaw:={initial['yaw']}",
    ]

    if gui == "true":
        navigation_command = [
            "ros2", "launch",
            "turtlebot3_navigation2",
            "navigation2.launch.py",
        ]
    else:
        navigation_command = [
            "ros2", "launch",
            str(root / "simulation/launch_cm_v2/bringup_launch.py"),
        ]

    navigation_command += [
        "use_sim_time:=true",
        f"map:={map_file}",
        f"params_file:={trial_dir / 'controller.yaml'}",
    ]

    mission_command = [
        sys.executable, "-u",
        str(root / "scripts/run_cm_mission_v2.py"),
        "--scenario", str(scenario_file),
        "--controller", controller,
    ]

    record = {
        "controller": controller,
        "seed": seed,
        "status": "INFRA_ERROR",
        "gui": gui,
        "simulation_command": simulation_command,
        "navigation_command": navigation_command,
        "mission_command": mission_command,
    }

    sim = nav = mission = None

    try:
        print("Starting simulation...", flush=True)

        sim = start_process(
            simulation_command,
            trial_dir / "gazebo.log",
            env,
        )

        wait_for_spawn(sim, trial_dir / "gazebo.log")

        print("Robot spawned successfully", flush=True)
        print("Starting navigation...", flush=True)

        nav = start_process(
            navigation_command,
            trial_dir / "nav2.log",
            env,
        )

        print("Starting mission runner...", flush=True)

        mission = start_process(
            mission_command,
            trial_dir / "mission.log",
            env,
        )

        deadline = time.monotonic() + 240

        while mission.poll() is None:
            if sim.poll() is not None:
                raise RuntimeError("Simulation exited during trial")

            if nav.poll() is not None:
                raise RuntimeError("Navigation exited during trial")

            if time.monotonic() > deadline:
                raise TimeoutError("Mission runner watchdog expired")

            time.sleep(0.2)

        record["mission_exit_code"] = mission.returncode

        text = (trial_dir / "mission.log").read_text(
            errors="replace"
        )

        paths = [
            line.split("Results saved to:", 1)[1].strip()
            for line in text.splitlines()
            if "Results saved to:" in line
        ]

        if not paths:
            raise RuntimeError("Mission produced no result directory")

        summary_path = Path(paths[-1]) / "summary.json"

        with summary_path.open() as stream:
            summary = json.load(stream)

        if summary["controller"] != controller:
            raise RuntimeError("Controller result mismatch")

        record["status"] = summary["status"]
        record["summary_path"] = str(summary_path)
        record["summary"] = summary

        if (
            scenario.get("dynamic_obstacle")
            and not summary.get("obstacle_valid", False)
        ):
            record["status"] = "INFRA_ERROR"
            raise RuntimeError("Obstacle metrics invalid")

        if not summary.get("metrics_valid", False):
            record["status"] = "INFRA_ERROR"
            raise RuntimeError("Metrics validation failed")

        print("Result:", summary["status"], flush=True)
        print("Results:", summary_path.parent, flush=True)

        if summary["status"] not in {
            "SUCCEEDED", "FAILED", "TIMEOUT"
        }:
            raise RuntimeError(
                "Unexpected mission status: " + summary["status"]
            )

    except BaseException as exc:
        record["error"] = str(exc)
        raise

    finally:
        print("Stopping trial processes...", flush=True)

        stop_process(mission)
        stop_process(nav)
        stop_process(sim)

        save_json(trial_dir / "trial.json", record)

    return record


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("--scenario", required=True)

    parser.add_argument(
        "--controllers",
        nargs="+",
        choices=["dwb", "mppi"],
        default=["dwb", "mppi"],
    )

    parser.add_argument("--repeats", type=int, default=1)

    parser.add_argument(
        "--gui",
        choices=["true", "false"],
        default="false",
    )

    args = parser.parse_args()

    check_environment()

    if args.repeats < 1:
        raise ValueError("Repeats must be at least one")

    root = Path(os.environ["NAV_FAILURE_LAB"]).resolve()

    if root != Path(__file__).resolve().parents[1]:
        raise RuntimeError("Incorrect project directory")

    scenario_file = (
        root / "scenarios" / f"{args.scenario}.yaml"
    )

    with scenario_file.open() as stream:
        scenario = yaml.safe_load(stream)

    runtime = root / ".runtime"
    runtime.mkdir(exist_ok=True)

    with (runtime / "experiment.lock").open("a") as lock:

        fcntl.flock(
            lock,
            fcntl.LOCK_EX | fcntl.LOCK_NB,
        )

        check_idle()

        batch = root / "results/_batches" / timestamp()
        batch.mkdir(parents=True, exist_ok=False)

        scenario_snapshot = batch / "scenario.yaml"
        shutil.copy2(scenario_file, scenario_snapshot)

        records = []

        print("\n=== EXPERIMENT BATCH ===", flush=True)
        print("Batch:", batch, flush=True)
        print("Scenario:", args.scenario, flush=True)

        for repeat in range(1, args.repeats + 1):

            controllers = args.controllers

            # Alternate execution order between repetitions
            if repeat % 2 == 0:
                controllers = list(reversed(controllers))

            for index, controller in enumerate(controllers, 1):

                check_idle()

                print(
                    f"\n=== TRIAL {repeat}/{args.repeats}"
                    f" | {controller.upper()} ===",
                    flush=True,
                )

                trial_dir = batch / (
                    f"rep_{repeat:03d}_{index}_{controller}"
                )

                result = run_trial(
                    root,
                    scenario_snapshot,
                    scenario,
                    controller,
                    trial_dir,
                    args.gui,
                )

                records.append(result)

                save_json(batch / "batch_summary.json", records)

                time.sleep(3)

        print("\n=== BATCH COMPLETED ===", flush=True)

        for record in records:
            print(
                record["controller"],
                record["status"],
                flush=True,
            )

        print("Batch directory:", batch, flush=True)


if __name__ == "__main__":
    main()
