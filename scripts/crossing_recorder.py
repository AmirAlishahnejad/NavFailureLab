import csv
import time
import math

import rclpy

from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger


class CrossingRecorder:

    def __init__(self, nav, config):

        self.nav = nav
        self.config = config
        self.rows = []

        self.sub = nav.create_subscription(
            PoseStamped,
            "/scenario/obstacle_pose",
            self.callback,
            50
        )

        self.client = nav.create_client(
            Trigger,
            "/scenario/start_crossing"
        )

    def callback(self, msg):

        if msg.header.frame_id != "world":
            return

        t = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        p = msg.pose.position

        self.rows.append([t, p.x, p.y, p.z])

    def start(self):

        if not self.client.wait_for_service(
            timeout_sec=15
        ):
            raise RuntimeError(
                "Crossing service unavailable"
            )

        deadline = time.monotonic() + 10

        while self.nav.count_publishers(
            "/scenario/obstacle_pose"
        ) == 0:

            if time.monotonic() > deadline:
                raise RuntimeError(
                    "Obstacle publisher unavailable"
                )

            rclpy.spin_once(
                self.nav, timeout_sec=0.1
            )

        future = self.client.call_async(
            Trigger.Request()
        )

        rclpy.spin_until_future_complete(
            self.nav, future, timeout_sec=5
        )

        if (
            not future.done()
            or future.result() is None
            or not future.result().success
        ):
            raise RuntimeError(
                "Could not activate crossing obstacle"
            )

        deadline = time.monotonic() + 5

        while not self.rows:

            if time.monotonic() > deadline:
                raise RuntimeError(
                    "Obstacle pose unavailable"
                )

            rclpy.spin_once(
                self.nav, timeout_sec=0.1
            )

        print("Dynamic obstacle activated")

    def save(self, output, metrics):

        rows = sorted(
            self.rows, key=lambda p: p[0]
        )

        with (output / "obstacle_pose.csv").open("w") as f:

            writer = csv.writer(f)

            writer.writerow([
                "sim_time_s", "x", "y", "z"
            ])

            writer.writerows(rows)

        gaps = [
            b[0] - a[0]
            for a, b in zip(rows, rows[1:])
        ]

        gap = max(gaps, default=None)

        first = rows[0] if rows else None
        last = rows[-1] if rows else None

        start = metrics.start_time
        end = metrics.end_time

        offset = (
            start - first[0]
            if first and start is not None
            else None
        )

        valid = (
            first is not None
            and last is not None
            and gap is not None
            and gap <= 0.25
            and start is not None
            and end is not None
            and abs(offset) <= 0.25
            and last[0] >= end - 0.1
            and math.hypot(
                first[1] - self.config["x"],
                first[2] - self.config["start_y"]
            ) <= 0.03
        )

        crossing_time = None

        for a, b in zip(rows, rows[1:]):

            if a[2] >= 0 >= b[2] and a[2] != b[2]:

                ratio = a[2] / (a[2] - b[2])

                crossing_time = (
                    a[0] + ratio * (b[0] - a[0])
                )
                break

        return {
            "obstacle_valid": bool(valid),
            "obstacle_samples": len(rows),
            "obstacle_max_sample_gap_s": gap,
            "obstacle_first_sample_sim_s":
                first[0] if first else None,
            "obstacle_start_to_mission_s": offset,
            "obstacle_center_crossing_sim_s":
                crossing_time,
            "obstacle_center_crossing_elapsed_s": (
                crossing_time - first[0]
                if crossing_time is not None else None
            ),
            "obstacle_final_y_m":
                last[2] if last else None
        }
