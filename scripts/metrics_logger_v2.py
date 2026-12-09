import csv
import math
import time

import rclpy

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import UInt64


def yaw_from_quaternion(q):
    return math.atan2(
        2 * (q.w*q.z + q.x*q.y),
        1 - 2 * (q.y*q.y + q.z*q.z)
    )


class MetricsLogger:

    def __init__(self, nav, scenario):
        self.nav = nav
        self.scenario = scenario

        self.start_time = None
        self.end_time = None

        self.latest_pose = None
        self.latest_count = None

        self.pose_rows = []
        self.count_rows = []

        self.valid = False
        self.counter_reset = False

        self.pose_sub = nav.create_subscription(
            PoseStamped,
            "/ground_truth/robot_pose",
            self.pose_callback,
            50
        )

        self.count_sub = nav.create_subscription(
            UInt64,
            "/ground_truth/collision_count",
            self.count_callback,
            50
        )

    def now(self):
        return self.nav.get_clock().now().nanoseconds / 1e9

    def pose_callback(self, msg):
        if msg.header.frame_id != "world":
            return

        t = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        p = msg.pose.position
        q = msg.pose.orientation

        row = [
            t, p.x, p.y, p.z,
            yaw_from_quaternion(q)
        ]

        self.latest_pose = row

        if self.start_time is not None:
            self.pose_rows.append(row)

    def count_callback(self, msg):
        row = [self.now(), int(msg.data)]

        if (
            self.latest_count is not None
            and row[1] < self.latest_count[1]
        ):
            self.counter_reset = True

        self.latest_count = row

        if self.start_time is not None:
            self.count_rows.append(row)

    def prepare(self):
        deadline = time.monotonic() + 15

        self.latest_pose = None
        self.latest_count = None

        while (
            self.latest_pose is None
            or self.latest_count is None
        ):
            rclpy.spin_once(
                self.nav, timeout_sec=0.1
            )

            if time.monotonic() > deadline:
                raise RuntimeError(
                    "Ground truth metrics unavailable"
                )

        if self.latest_count[1] != 0:
            raise RuntimeError(
                "Collision count must be zero before mission"
            )

        initial = self.scenario["initial_pose"]

        error = math.hypot(
            self.latest_pose[1] - initial["x"],
            self.latest_pose[2] - initial["y"]
        )

        if error > 0.03:
            raise RuntimeError(
                f"Incorrect initial robot pose: {error:.3f} m"
            )

        print("Ground truth preflight: OK")
        print("Initial position error:", error)

    def begin(self, start_time):
        self.start_time = start_time

        self.pose_rows.append(self.latest_pose.copy())
        self.count_rows.append(self.latest_count.copy())

    def finish(self, end_time):
        self.end_time = end_time

        # Observe briefly after the action terminates.
        target = end_time + 0.5
        deadline = time.monotonic() + 10

        while time.monotonic() < deadline:

            rclpy.spin_once(
                self.nav, timeout_sec=0.1
            )

            if (
                self.latest_pose is not None
                and self.latest_count is not None
                and self.latest_pose[0] >= target
                and self.latest_count[0] >= target
            ):
                self.valid = not self.counter_reset
                break

        if not self.valid:
            print("WARNING: Metrics observation incomplete")

    def save(self, output, status):

        def write_csv(name, header, rows):
            with (output / name).open("w") as f:
                writer = csv.writer(f)
                writer.writerow(header)
                writer.writerows(rows)

        write_csv(
            "ground_truth.csv",
            ["sim_time_s", "x", "y", "z", "yaw"],
            self.pose_rows
        )

        write_csv(
            "collision_count.csv",
            ["received_sim_time_s", "collision_count"],
            self.count_rows
        )

        poses = sorted(
            self.pose_rows,
            key=lambda row: row[0]
        )

        path_length = None
        position_error = None
        orientation_error = None
        collision_count = None
        final_pose = None
        max_pose_gap = None

        if self.valid and poses:

            gaps = [
                b[0] - a[0]
                for a, b in zip(poses, poses[1:])
            ]

            max_pose_gap = max(gaps, default=None)

            if max_pose_gap is None or max_pose_gap > 0.25:
                self.valid = False

        if self.valid and poses:

            mission_poses = [
                p for p in poses
                if p[0] <= self.end_time
            ]

            if len(mission_poses) >= 2:
                path_length = sum(
                    math.hypot(
                        b[1]-a[1], b[2]-a[2]
                    )
                    for a, b in zip(
                        mission_poses,
                        mission_poses[1:]
                    )
                )

            final = poses[-1]
            goal = self.scenario["goal_pose"]

            final_pose = {
                "x": final[1],
                "y": final[2],
                "z": final[3],
                "yaw": final[4]
            }

            # Provisional: assumes map and world are aligned.
            position_error = math.hypot(
                final[1]-goal["x"],
                final[2]-goal["y"]
            )

            angle = final[4]-goal["yaw"]

            orientation_error = abs(
                math.atan2(
                    math.sin(angle),
                    math.cos(angle)
                )
            )

            collision_count = max(
                row[1] for row in self.count_rows
            )

        return {
            "metrics_valid": self.valid,
            "mission_start_sim_s": self.start_time,
            "mission_end_sim_s": self.end_time,
            "last_ground_truth_sim_s": (
                poses[-1][0] if poses else None
            ),
            "ground_truth_samples": len(poses),
            "max_ground_truth_sample_gap_s": max_pose_gap,
            "ground_truth_path_length_m": path_length,
            "final_ground_truth_pose": final_pose,
            "position_error_assuming_aligned_frames_m":
                position_error,
            "orientation_error_assuming_aligned_frames_rad":
                orientation_error,
            "collision_count": collision_count,
            "collision_detected": (
                collision_count > 0
                if collision_count is not None else None
            ),
            "collision_free_nav2_success": (
                status == "SUCCEEDED"
                and collision_count == 0
                if self.valid else None
            ),
            "ground_truth_success": None,
            "map_world_alignment_verified": False,
            "post_mission_observation_s": 0.5
        }
