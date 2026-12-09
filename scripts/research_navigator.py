import csv
import math
import time

import rclpy

from nav2_simple_commander.robot_navigator import BasicNavigator


class ResearchNavigator(BasicNavigator):

    def __init__(self):
        self.amcl_samples = []
        super().__init__()

    def _setInitialPose(self):
        # Refresh the timestamp before each publication.
        self.initial_pose.header.stamp = (
            self.get_clock().now().to_msg()
        )

        return super()._setInitialPose()

    def _waitForInitialPose(self):

        deadline = time.monotonic() + 30.0
        next_publish = 0.0

        while not self.initial_pose_received:

            if not rclpy.ok():
                raise RuntimeError("ROS shutdown")

            now = time.monotonic()

            if now > deadline:
                raise TimeoutError("AMCL initialization timeout")

            if now >= next_publish:
                self._setInitialPose()
                next_publish = now + 1.0

            rclpy.spin_once(self, timeout_sec=0.1)

    def _amclPoseCallback(self, msg):

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        t = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        yaw = math.atan2(
            2 * (q.w*q.z + q.x*q.y),
            1 - 2 * (q.y*q.y + q.z*q.z)
        )

        if msg.header.frame_id == "map":
            self.amcl_samples.append([t, p.x, p.y, yaw])

        return super()._amclPoseCallback(msg)

    def save_localization(self, output, metrics):

        with (output / "amcl_pose.csv").open("w") as f:
            writer = csv.writer(f)

            writer.writerow([
                "sim_time_s", "x_map", "y_map", "yaw"
            ])

            writer.writerows(self.amcl_samples)

        gt = metrics.pose_rows
        pairs = []

        if gt:
            for a in self.amcl_samples:

                g = min(gt, key=lambda p: abs(p[0] - a[0]))

                dt = abs(g[0] - a[0])

                if dt > 0.075:
                    continue

                error = math.hypot(
                    a[1] - g[1],
                    a[2] - g[2]
                )

                angle = a[3] - g[4]

                yaw_error = abs(math.atan2(
                    math.sin(angle),
                    math.cos(angle)
                ))

                pairs.append([
                    a[0], dt, error, yaw_error
                ])

        pairs.sort(key=lambda p: p[0])

        with (output / "localization_error.csv").open("w") as f:
            writer = csv.writer(f)

            writer.writerow([
                "sim_time_s",
                "timestamp_difference_s",
                "position_error_m",
                "yaw_error_rad"
            ])

            writer.writerows(pairs)

        errors = [p[2] for p in pairs]

        return {
            "amcl_samples": len(self.amcl_samples),
            "localization_matched_samples": len(pairs),
            "localization_rmse_m": (
                math.sqrt(
                    sum(e*e for e in errors) / len(errors)
                )
                if errors else None
            ),
            "localization_max_error_m": (
                max(errors) if errors else None
            ),
            "last_matched_localization_error_m": (
                pairs[-1][2] if pairs else None
            ),
            "last_match_age_at_observation_end_s": (
                max(p[0] for p in gt) - pairs[-1][0]
                if pairs else None
            ),
            "localization_assumes_aligned_frames": True
        }
