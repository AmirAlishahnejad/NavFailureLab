#!/usr/bin/env python3

import argparse
import math
import os
import time
from pathlib import Path

import yaml
import rclpy

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import (
    BasicNavigator,
    TaskResult,
)


def make_pose(navigator, data):
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.header.stamp = navigator.get_clock().now().to_msg()

    pose.pose.position.x = float(data["x"])
    pose.pose.position.y = float(data["y"])

    yaw = float(data["yaw"])

    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)

    return pose


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", required=True)
    args = parser.parse_args()

    if (
        os.environ.get("ROS_DOMAIN_ID") != "77"
        or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
        or not os.environ.get("NAV_FAILURE_LAB")
    ):
        raise RuntimeError("Activate NavFailureLab environment first.")

    with Path(args.scenario).open() as f:
        scenario = yaml.safe_load(f)

    rclpy.init(args=[
        "--ros-args",
        "-p", "use_sim_time:=true",
    ])

    nav = BasicNavigator()

    try:
        # Wait for the simulation clock
        deadline = time.monotonic() + 30.0

        while nav.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(nav, timeout_sec=0.2)

            if time.monotonic() > deadline:
                raise RuntimeError("Simulation clock unavailable")

        print("\n=== INITIALIZING MISSION ===")
        print("Scenario:", scenario["scenario_id"])

        initial_pose = make_pose(
            nav, scenario["initial_pose"]
        )

        nav.setInitialPose(initial_pose)
        nav.waitUntilNav2Active()

        goal_pose = make_pose(
            nav, scenario["goal_pose"]
        )

        print("\n=== MISSION STARTED ===")
        print("Start:", scenario["initial_pose"])
        print("Goal:", scenario["goal_pose"])

        start_sim = nav.get_clock().now().nanoseconds
        start_wall = time.monotonic()

        if not nav.goToPose(goal_pose):
            print("Goal rejected")
            return 2

        timed_out = False
        last_report = 0.0

        while not nav.isTaskComplete():

            elapsed_sim = (
                nav.get_clock().now().nanoseconds
                - start_sim
            ) / 1e9

            elapsed_wall = time.monotonic() - start_wall

            feedback = nav.getFeedback()

            if feedback and elapsed_wall - last_report >= 2.0:
                print(
                    f"Sim time: {elapsed_sim:.2f} s | "
                    f"Remaining: "
                    f"{feedback.distance_remaining:.3f} m"
                )
                last_report = elapsed_wall

            if (
                elapsed_sim >= scenario["timeout_sim_sec"]
                or elapsed_wall >= scenario["timeout_wall_sec"]
            ) and not timed_out:

                print("Mission timeout. Canceling...")
                timed_out = True
                nav.cancelTask()

        end_sim = nav.get_clock().now().nanoseconds
        end_wall = time.monotonic()

        result = nav.getResult()

        if timed_out:
            status = "TIMEOUT"
        elif result == TaskResult.SUCCEEDED:
            status = "SUCCEEDED"
        elif result == TaskResult.CANCELED:
            status = "CANCELED"
        elif result == TaskResult.FAILED:
            status = "FAILED"
        else:
            status = "UNKNOWN"

        print("\n=== MISSION RESULT ===")
        print("Scenario:", scenario["scenario_id"])
        print("Status:", status)
        print(f"Simulation time: {(end_sim-start_sim)/1e9:.3f} s")
        print(f"Wall time: {end_wall-start_wall:.3f} s")

        return 0 if status == "SUCCEEDED" else 1

    finally:
        nav.destroyNode()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
