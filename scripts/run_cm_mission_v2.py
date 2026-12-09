#!/usr/bin/env python3

import argparse
import csv
import json
import math
import os
import time
from datetime import datetime, timezone
from pathlib import Path

import yaml
import rclpy

from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters
from nav2_simple_commander.robot_navigator import BasicNavigator

from run_mission import make_pose
from metrics_logger_v2 import MetricsLogger
from crossing_recorder import CrossingRecorder
from research_navigator import ResearchNavigator


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", required=True)
    parser.add_argument(
        "--controller", choices=["dwb", "mppi"], required=True
    )
    args = parser.parse_args()

    if (
        os.environ.get("ROS_DOMAIN_ID") != "77"
        or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
        or not os.environ.get("NAV_FAILURE_LAB")
    ):
        raise RuntimeError("Activate NavFailureLab environment first")

    root = Path(os.environ["NAV_FAILURE_LAB"])

    with Path(args.scenario).open() as f:
        scenario = yaml.safe_load(f)

    run_id = datetime.now(timezone.utc).strftime(
        "%Y%m%dT%H%M%S_%fZ"
    )

    output = (
        root / "results"
        / scenario["scenario_id"]
        / args.controller
        / run_id
    )
    output.mkdir(parents=True, exist_ok=False)

    rclpy.init(args=[
        "--ros-args", "-p", "use_sim_time:=true"
    ])

    nav = ResearchNavigator()

    from geometry_msgs.msg import Twist
    import csv

    pre_monitor_rows = []

    def pre_monitor_callback(msg):
        now = nav.get_clock().now().nanoseconds / 1e9
        if start_sim is not None and now >= start_sim:
            pre_monitor_rows.append([
                now - start_sim,
                msg.linear.x,
                msg.angular.z
            ])

    pre_monitor_sub = nav.create_subscription(
        Twist,
        "/cmd_vel_before_monitor",
        pre_monitor_callback,
        50
    )
    crossing = (
        CrossingRecorder(
            nav, scenario["dynamic_obstacle"]
        )
        if scenario.get("dynamic_obstacle")
        else None
    )
    metrics = MetricsLogger(nav, scenario)

    def sim_now():
        return nav.get_clock().now().nanoseconds / 1e9

    start_sim = None
    start_wall = None
    status = "ERROR"
    nav_result = None
    active_plugin = None

    seen = set()

    odom_rows = []
    scan_rows = []
    cmd_rows = []
    feedback_rows = []

    def recording(t):
        return start_sim is not None and t >= start_sim

    def odom_callback(msg):
        seen.add("odom")
        t = stamp_sec(msg.header.stamp)

        if recording(t):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            v = msg.twist.twist

            yaw = math.atan2(
                2 * (q.w*q.z + q.x*q.y),
                1 - 2 * (q.y*q.y + q.z*q.z)
            )

            odom_rows.append([
                t-start_sim,
                p.x, p.y, yaw,
                v.linear.x, v.angular.z
            ])

    def scan_callback(msg):
        seen.add("scan")
        t = stamp_sec(msg.header.stamp)

        if recording(t):
            valid = [
                r for r in msg.ranges
                if math.isfinite(r)
                and msg.range_min <= r <= msg.range_max
            ]

            scan_rows.append([
                t-start_sim,
                min(valid) if valid else None,
                len(valid)
            ])

    def cmd_callback(msg):
        t = sim_now()

        if recording(t):
            cmd_rows.append([
                t-start_sim,
                msg.linear.x,
                msg.angular.z
            ])

    nav.create_subscription(
        Odometry, "/odom",
        odom_callback, qos_profile_sensor_data
    )

    nav.create_subscription(
        LaserScan, "/scan",
        scan_callback, qos_profile_sensor_data
    )

    nav.create_subscription(
        Twist, "/cmd_vel",
        cmd_callback, qos_profile_sensor_data
    )

    try:
        # Wait for the simulation clock
        deadline = time.monotonic() + 30

        while sim_now() == 0:
            rclpy.spin_once(nav, timeout_sec=0.2)

            if time.monotonic() > deadline:
                raise RuntimeError("Simulation clock unavailable")

        nav.setInitialPose(
            make_pose(nav, scenario["initial_pose"])
        )
        nav.waitUntilNav2Active()

        # Verify the actual controller plugin
        client = nav.create_client(
            GetParameters,
            "/controller_server/get_parameters"
        )

        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError("Controller service unavailable")

        request = GetParameters.Request()
        request.names = ["FollowPath.plugin"]

        future = client.call_async(request)

        rclpy.spin_until_future_complete(
            nav, future, timeout_sec=10
        )

        if not future.done() or future.result() is None:
            raise RuntimeError("Controller verification failed")

        active_plugin = future.result().values[0].string_value

        expected = {
            "dwb": "dwb_core::DWBLocalPlanner",
            "mppi": "nav2_mppi_controller::MPPIController"
        }[args.controller]

        if active_plugin != expected:
            raise RuntimeError(
                f"Expected {expected}, found {active_plugin}"
            )

        # Verify live sensor data
        seen.clear()
        deadline = time.monotonic() + 15

        while not {"odom", "scan"}.issubset(seen):
            rclpy.spin_once(nav, timeout_sec=0.2)

            if time.monotonic() > deadline:
                raise RuntimeError("Sensor data unavailable")

        # Verify Collision Monitor before navigation.
        from lifecycle_msgs.srv import GetState
        from lifecycle_msgs.msg import State

        client = nav.create_client(
            GetState, "/collision_monitor/get_state"
        )

        deadline = time.monotonic() + 30.0
        monitor_active = False

        while time.monotonic() < deadline:

            if not client.wait_for_service(timeout_sec=1.0):
                continue

            future = client.call_async(GetState.Request())

            rclpy.spin_until_future_complete(
                nav, future, timeout_sec=1.0
            )

            if future.done() and future.result() is not None:

                state = future.result().current_state

                if state.id == State.PRIMARY_STATE_ACTIVE:
                    monitor_active = True
                    break

            time.sleep(0.5)

        if not monitor_active:
            raise RuntimeError(
                "Collision Monitor is not active"
            )

        publishers = nav.get_publishers_info_by_topic(
            "/cmd_vel"
        )

        names = [p.node_name for p in publishers]

        if names != ["collision_monitor"]:
            raise RuntimeError(
                f"Unsafe cmd_vel routing: {names}"
            )

        print("Collision Monitor preflight: OK")
        print("Collision Monitor state: ACTIVE")
        print("Final velocity routing: OK")

        metrics.prepare()
        goal = make_pose(nav, scenario["goal_pose"])

        print("\n=== LOGGED MISSION STARTED ===")
        print("Scenario:", scenario["scenario_id"])
        print("Controller:", active_plugin)
        print("Run ID:", run_id)

        if crossing is not None:
            crossing.start()

        start_sim = sim_now()
        start_wall = time.monotonic()
        metrics.begin(start_sim)

        if not nav.goToPose(goal):
            status = "REJECTED"
            return 2

        cancel_deadline = None
        last_feedback = None

        while True:
            complete = nav.isTaskComplete()

            elapsed_sim = sim_now() - start_sim
            elapsed_wall = time.monotonic() - start_wall

            feedback = nav.getFeedback()

            if feedback is not None and feedback is not last_feedback:
                p = feedback.current_pose.pose.position

                feedback_rows.append([
                    elapsed_sim,
                    p.x,
                    p.y,
                    feedback.distance_remaining,
                    feedback.number_of_recoveries
                ])

                last_feedback = feedback

            if complete:
                nav_result = nav.getResult().name
                status = (
                    "TIMEOUT"
                    if cancel_deadline is not None
                    else nav_result
                )
                break

            if cancel_deadline is None and (
                elapsed_sim >= scenario["timeout_sim_sec"]
                or elapsed_wall >= scenario["timeout_wall_sec"]
            ):
                print("Mission timeout. Canceling...")
                status = "TIMEOUT_UNCONFIRMED"
                nav.goal_handle.cancel_goal_async()
                cancel_deadline = time.monotonic() + 10

            if (
                cancel_deadline is not None
                and time.monotonic() >= cancel_deadline
            ):
                break

        return 0 if status == "SUCCEEDED" else 1

    except KeyboardInterrupt:
        status = "INTERRUPTED"
        return 130

    finally:
        elapsed_sim = (
            sim_now() - start_sim
            if start_sim is not None else None
        )

        elapsed_wall = (
            time.monotonic() - start_wall
            if start_wall is not None else None
        )

        if start_sim is not None and nav_result is not None:
            if rclpy.ok():
                metrics.finish(start_sim + elapsed_sim)

        def save_csv(filename, header, rows):
            with (output / filename).open("w") as f:
                writer = csv.writer(f)
                writer.writerow(header)
                writer.writerows(rows)

        save_csv(
            "odometry.csv",
            ["time_s", "x", "y", "yaw", "vx", "wz"],
            odom_rows
        )

        save_csv(
            "lidar.csv",
            ["time_s", "min_range_m", "valid_rays"],
            scan_rows
        )

        save_csv(
            "cmd_vel.csv",
            ["time_s", "linear_x", "angular_z"],
            cmd_rows
        )

        save_csv(
            "feedback.csv",
            ["time_s", "x_map", "y_map",
             "distance_remaining_m", "recoveries"],
            feedback_rows
        )

        ordered_odom = sorted(odom_rows, key=lambda row: row[0])

        path_length = sum(
            math.hypot(b[1]-a[1], b[2]-a[2])
            for a, b in zip(
                ordered_odom, ordered_odom[1:]
            )
        ) if len(ordered_odom) >= 2 else None

        ranges = [
            row[1] for row in scan_rows
            if row[1] is not None
        ]

        summary = {
            "run_id": run_id,
            "scenario": scenario,
            "controller": args.controller,
            "controller_plugin": active_plugin,
            "status": status,
            "nav2_result": nav_result,
            "success": status == "SUCCEEDED",
            "simulation_time_s": elapsed_sim,
            "wall_time_s": elapsed_wall,
            "odom_path_length_m": path_length,
            "min_lidar_range_m": min(ranges) if ranges else None,
            "recoveries_observed": max(
                (row[4] for row in feedback_rows),
                default=None
            ),
            "odom_samples": len(odom_rows),
            "scan_samples": len(scan_rows),
            "cmd_vel_samples": len(cmd_rows),
            "feedback_samples": len(feedback_rows)
        }

        summary.update(metrics.save(output, status))
        summary.update(nav.save_localization(output, metrics))

        with (output / "cmd_vel_before_monitor.csv").open("w") as f:
            writer = csv.writer(f)
            writer.writerow([
                "time_s", "linear_x", "angular_z"
            ])
            writer.writerows(pre_monitor_rows)

        summary["pre_monitor_cmd_samples"] = len(
            pre_monitor_rows
        )
        summary["collision_monitor_enabled"] = True
        if crossing is not None:
            summary.update(crossing.save(output, metrics))

        with (output / "summary.json").open("w") as f:
            json.dump(summary, f, indent=4)

        print("\n=== MISSION SUMMARY ===")
        print(json.dumps(summary, indent=4))
        print("\nResults saved to:", output)

        nav.destroyNode()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
