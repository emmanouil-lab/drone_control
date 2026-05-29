#!/usr/bin/env python3

import math
import os
import signal
import subprocess
import threading

import rospy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf.transformations import euler_from_quaternion
from trajectory_msgs.msg import MultiDOFJointTrajectory


class DeferredStackLauncher:
    def __init__(self):
        self.trajectory_topic = rospy.get_param(
            "~trajectory_topic", "/uav1/active_3d_planning/command_trajectory"
        )
        self.ready_topic = rospy.get_param(
            "~ready_topic", "/active_3d_planning/deferred_stack_ready"
        )
        self.startup_delay = float(rospy.get_param("~startup_delay", 5.0))
        self.moving_trajectory_position_threshold = float(
            rospy.get_param("~moving_trajectory_position_threshold", 0.05)
        )
        self.odom_topic = rospy.get_param(
            "~odom_topic", "/active_3d_planning/odometry"
        )
        self.wait_for_heading_alignment = bool(
            rospy.get_param("~wait_for_heading_alignment", True)
        )
        self.heading_source = rospy.get_param("~heading_source", "path")
        self.heading_alignment_threshold = float(
            rospy.get_param("~heading_alignment_threshold", 0.15)
        )
        self.heading_alignment_hold_time = float(
            rospy.get_param("~heading_alignment_hold_time", 1.5)
        )
        self.rtabmap_launch = rospy.get_param("~rtabmap_launch", "")
        self.view_planner_launch = rospy.get_param("~view_planner_launch", "")

        self.ready_pub = rospy.Publisher(self.ready_topic, Bool, queue_size=1, latch=True)
        self.ready_pub.publish(Bool(data=False))

        self.triggered = False
        self.ready = False
        self.launch_processes = []
        self.current_yaw = None
        self.desired_heading = None
        self.have_moving_trajectory = False
        self.heading_aligned_since = None
        self._lock = threading.Lock()

        self.sub = rospy.Subscriber(
            self.trajectory_topic, MultiDOFJointTrajectory, self.trajectory_callback, queue_size=1
        )
        self.odom_sub = rospy.Subscriber(
            self.odom_topic, Odometry, self.odom_callback, queue_size=1
        )
        rospy.on_shutdown(self.shutdown)

        rospy.loginfo(
            "[deferred_stack_launcher] Waiting for first moving trajectory on %s (threshold=%.3f m).",
            self.trajectory_topic,
            self.moving_trajectory_position_threshold,
        )
        if self.wait_for_heading_alignment:
            rospy.loginfo(
                "[deferred_stack_launcher] Will launch deferred stack after heading aligns to the first %s heading (topic=%s, threshold=%.3f rad, hold=%.2f s).",
                self.heading_source,
                self.odom_topic,
                self.heading_alignment_threshold,
                self.heading_alignment_hold_time,
            )

    def trajectory_callback(self, msg: MultiDOFJointTrajectory):
        if self.ready or self.triggered:
            return
        if not self._is_moving_trajectory(msg):
            return

        desired_heading = self._compute_desired_heading(msg)
        with self._lock:
            if self.ready or self.triggered:
                return
            first_detection = not self.have_moving_trajectory
            self.have_moving_trajectory = True
            if desired_heading is not None:
                if (
                    self.desired_heading is None
                    or self._angle_difference(desired_heading, self.desired_heading)
                    > self.heading_alignment_threshold * 0.5
                ):
                    self.heading_aligned_since = None
                self.desired_heading = desired_heading

        if first_detection:
            rospy.loginfo(
                "[deferred_stack_launcher] First moving trajectory detected."
            )

        if not self.wait_for_heading_alignment or desired_heading is None:
            self._trigger_launch(
                "Heading alignment disabled." if not self.wait_for_heading_alignment
                else "Could not compute the desired trajectory heading."
            )
            return

        self._maybe_trigger_launch()

    def odom_callback(self, msg: Odometry):
        quat = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([quat.x, quat.y, quat.z, quat.w])

        with self._lock:
            self.current_yaw = yaw

        self._maybe_trigger_launch()

    def _maybe_trigger_launch(self):
        if not self.wait_for_heading_alignment:
            return

        reason = None
        now = rospy.Time.now()
        with self._lock:
            if self.ready or self.triggered:
                return
            if not self.have_moving_trajectory or self.desired_heading is None:
                return
            if self.current_yaw is None:
                return

            yaw_error = self._angle_difference(self.current_yaw, self.desired_heading)
            if yaw_error > self.heading_alignment_threshold:
                self.heading_aligned_since = None
                return

            if self.heading_aligned_since is None:
                self.heading_aligned_since = now
                rospy.loginfo(
                    "[deferred_stack_launcher] UAV heading aligned with the deferred-stack heading target. Holding for %.2f s before launch.",
                    self.heading_alignment_hold_time,
                )
                return

            aligned_time = (now - self.heading_aligned_since).to_sec()
            if aligned_time < self.heading_alignment_hold_time:
                return

            reason = "Heading aligned with deferred-stack target and hold time elapsed."

        self._trigger_launch(reason)

    def _trigger_launch(self, reason: str):
        with self._lock:
            if self.ready or self.triggered:
                return
            self.triggered = True

        rospy.loginfo(
            "[deferred_stack_launcher] %s Launching deferred stack.",
            reason,
        )
        threading.Thread(target=self._launch_and_arm, daemon=True).start()

    def _is_moving_trajectory(self, msg: MultiDOFJointTrajectory):
        if len(msg.points) < 2 or not msg.points[0].transforms:
            return False

        p0 = msg.points[0].transforms[0].translation
        max_displacement = 0.0
        for point in msg.points[1:]:
            if not point.transforms:
                continue
            p = point.transforms[0].translation
            dx = p.x - p0.x
            dy = p.y - p0.y
            dz = p.z - p0.z
            max_displacement = max(max_displacement, (dx * dx + dy * dy + dz * dz) ** 0.5)

        return max_displacement > self.moving_trajectory_position_threshold

    def _compute_desired_heading(self, msg: MultiDOFJointTrajectory):
        if self.heading_source == "trajectory":
            return self._compute_trajectory_heading(msg)
        return self._compute_path_heading(msg)

    def _compute_trajectory_heading(self, msg: MultiDOFJointTrajectory):
        if len(msg.points) < 1 or not msg.points[0].transforms:
            return None

        quat = msg.points[0].transforms[0].rotation
        _, _, yaw = euler_from_quaternion([quat.x, quat.y, quat.z, quat.w])
        return yaw

    def _compute_path_heading(self, msg: MultiDOFJointTrajectory):
        if len(msg.points) < 2 or not msg.points[0].transforms:
            return None

        p0 = msg.points[0].transforms[0].translation
        for point in msg.points[1:]:
            if not point.transforms:
                continue
            p = point.transforms[0].translation
            dx = p.x - p0.x
            dy = p.y - p0.y
            if math.hypot(dx, dy) > 1e-3:
                return math.atan2(dy, dx)

        return None

    def _angle_difference(self, a, b):
        return abs((a - b + math.pi) % (2.0 * math.pi) - math.pi)

    def _launch_and_arm(self):
        launch_files = []
        for launch_file in [self.rtabmap_launch, self.view_planner_launch]:
            if not launch_file:
                continue
            if not os.path.isfile(launch_file):
                rospy.logerr(
                    "[deferred_stack_launcher] Launch file not found: %s", launch_file
                )
                continue
            launch_files.append(launch_file)

        if launch_files:
            for launch_file in launch_files:
                try:
                    process = subprocess.Popen(
                        ["roslaunch", launch_file],
                        preexec_fn=os.setsid,
                    )
                    self.launch_processes.append(process)
                    rospy.loginfo(
                        "[deferred_stack_launcher] Started deferred launch file %s (pid=%d).",
                        launch_file,
                        process.pid,
                    )
                except Exception as exc:
                    rospy.logerr(
                        "[deferred_stack_launcher] Failed to start %s: %s",
                        launch_file,
                        str(exc),
                    )
            rospy.loginfo(
                "[deferred_stack_launcher] Started deferred launch files: %s",
                ", ".join(launch_files),
            )
        else:
            rospy.logwarn(
                "[deferred_stack_launcher] No valid deferred launch files configured. Opening gate without extra launches."
            )

        if self.startup_delay > 0.0:
            rospy.loginfo(
                "[deferred_stack_launcher] Holding motion for %.2f s while deferred nodes initialize.",
                self.startup_delay,
            )
            rospy.sleep(self.startup_delay)

        self.ready = True
        self.ready_pub.publish(Bool(data=True))
        rospy.loginfo("[deferred_stack_launcher] Deferred stack ready.")

    def shutdown(self):
        for process in self.launch_processes:
            try:
                if process.poll() is not None:
                    continue
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=5.0)
            except Exception as exc:  # pragma: no cover
                rospy.logwarn("[deferred_stack_launcher] Graceful shutdown failed: %s", str(exc))
                try:
                    if process.poll() is None:
                        os.killpg(process.pid, signal.SIGTERM)
                except Exception as term_exc:  # pragma: no cover
                    rospy.logwarn(
                        "[deferred_stack_launcher] Forced shutdown failed: %s",
                        str(term_exc),
                    )


if __name__ == "__main__":
    rospy.init_node("deferred_stack_launcher")
    DeferredStackLauncher()
    rospy.spin()
