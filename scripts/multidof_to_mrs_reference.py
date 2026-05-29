#!/usr/bin/env python3

import math

import rospy
import tf2_geometry_msgs  # noqa: F401
import tf2_ros
from geometry_msgs.msg import PointStamped, PoseStamped
from mrs_msgs.msg import ReferenceStamped
from std_msgs.msg import Bool
from tf.transformations import euler_from_quaternion, quaternion_matrix
from trajectory_msgs.msg import MultiDOFJointTrajectory


def wrap_pi(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def interpolate_heading(a0, a1, t):
    return wrap_pi(a0 + wrap_pi(a1 - a0) * t)


class MultiDofToMrsReferenceBridge:
    def __init__(self):
        self.in_topic = rospy.get_param("~in_topic", "command/trajectory")
        self.out_topic = rospy.get_param(
            "~out_topic", "/uav1/control_manager/reference"
        )
        self.source_frame = rospy.get_param("~source_frame", "odom")
        self.control_frame = rospy.get_param("~control_frame", "uav1/local_origin")
        self.publish_hz = float(rospy.get_param("~publish_hz", 20.0))
        self.transform_timeout = float(rospy.get_param("~transform_timeout", 0.2))
        self.use_tf = bool(rospy.get_param("~use_tf", True))
        self.use_latest_tf_fallback = bool(
            rospy.get_param("~use_latest_tf_fallback", True)
        )
        self.hold_last_point = bool(rospy.get_param("~hold_last_point", True))
        self.use_best_view_heading = bool(
            rospy.get_param("~use_best_view_heading", False)
        )
        self.best_view_topic = rospy.get_param("~best_view_topic", "/best_view_point")
        self.body_frame = rospy.get_param("~body_frame", "uav1/fcu_untilted")
        self.camera_optical_frame = rospy.get_param(
            "~camera_optical_frame", "uav1/front_rgbd/color_optical"
        )
        self.best_view_min_xy_dist = float(
            rospy.get_param("~best_view_min_xy_dist", 0.05)
        )
        self.use_camera_yaw_offset = bool(
            rospy.get_param("~use_camera_yaw_offset", True)
        )
        self.wait_for_motion_gate = bool(
            rospy.get_param("~wait_for_motion_gate", False)
        )
        self.motion_gate_topic = rospy.get_param(
            "~motion_gate_topic", "/active_3d_planning/deferred_stack_ready"
        )
        self.moving_trajectory_position_threshold = float(
            rospy.get_param("~moving_trajectory_position_threshold", 0.05)
        )
        legacy_hold_path_heading = bool(
            rospy.get_param("~hold_path_heading_during_gate", False)
        )
        self.gate_heading_source = rospy.get_param(
            "~gate_heading_source", "path" if legacy_hold_path_heading else "trajectory"
        )
        self.disable_best_view_during_gate = bool(
            rospy.get_param("~disable_best_view_during_gate", True)
        )
        self.ignore_trajectory_heading_for_moving_trajectory = bool(
            rospy.get_param("~ignore_trajectory_heading_for_moving_trajectory", True)
        )
        self.use_fixed_altitude = bool(
            rospy.get_param("~use_fixed_altitude", False)
        )
        self.fixed_altitude = float(rospy.get_param("~fixed_altitude", 1.5))
        self.fixed_altitude_tolerance = float(
            rospy.get_param("~fixed_altitude_tolerance", 0.05)
        )
        self.fixed_altitude_rate = float(
            rospy.get_param("~fixed_altitude_rate", 0.5)
        )

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.pub = rospy.Publisher(self.out_topic, ReferenceStamped, queue_size=10)
        self.sub = rospy.Subscriber(
            self.in_topic, MultiDOFJointTrajectory, self.callback, queue_size=1
        )
        self.timer = rospy.Timer(
            rospy.Duration(1.0 / max(self.publish_hz, 1e-3)), self.timer_callback
        )

        self.trajectory = []
        self.trajectory_received_at = None
        self.pending_trajectory = []
        self.latest_best_view = None
        self.camera_yaw_offset = 0.0
        self.have_camera_yaw_offset = False
        self.motion_gate_ready = not self.wait_for_motion_gate
        self.motion_gate_waiting = False
        self.hold_reference = None
        self.last_published_ref = None
        self.active_trajectory_is_moving = False

        rospy.loginfo(
            "[multidof_to_mrs_reference] %s -> %s (source_frame=%s, control_frame=%s, publish_hz=%.1f)",
            self.in_topic,
            self.out_topic,
            self.source_frame,
            self.control_frame,
            self.publish_hz,
        )
        if self.use_fixed_altitude:
            rospy.loginfo(
                "[multidof_to_mrs_reference] Forcing flat trajectory altitude to z=%.2f m in %s (tol=%.2f m, rate=%.2f m/s).",
                self.fixed_altitude,
                self.control_frame,
                self.fixed_altitude_tolerance,
                self.fixed_altitude_rate,
            )
        if self.use_best_view_heading:
            rospy.Subscriber(
                self.best_view_topic, PointStamped, self.best_view_callback, queue_size=1
            )
            rospy.loginfo(
                "[multidof_to_mrs_reference] Using look-at heading from %s (body_frame=%s, camera_optical_frame=%s).",
                self.best_view_topic,
                self.body_frame,
                self.camera_optical_frame,
            )
            rospy.loginfo(
                "[multidof_to_mrs_reference] use_camera_yaw_offset=%s",
                self.use_camera_yaw_offset,
            )
        if self.wait_for_motion_gate:
            rospy.Subscriber(
                self.motion_gate_topic, Bool, self.motion_gate_callback, queue_size=1
            )
            rospy.loginfo(
                "[multidof_to_mrs_reference] Waiting for moving-trajectory gate on %s (threshold=%.3f m).",
                self.motion_gate_topic,
                self.moving_trajectory_position_threshold,
            )
            rospy.loginfo(
                "[multidof_to_mrs_reference] Gate hold heading source: %s (disable_best_view_during_gate=%s).",
                self.gate_heading_source,
                self.disable_best_view_during_gate,
            )
        if self.use_best_view_heading:
            rospy.loginfo(
                "[multidof_to_mrs_reference] ignore_trajectory_heading_for_moving_trajectory=%s",
                self.ignore_trajectory_heading_for_moving_trajectory,
            )

    def best_view_callback(self, msg: PointStamped):
        self.latest_best_view = msg

    def motion_gate_callback(self, msg: Bool):
        was_ready = self.motion_gate_ready
        self.motion_gate_ready = bool(msg.data)
        if not self.motion_gate_ready or was_ready:
            return

        rospy.loginfo("[multidof_to_mrs_reference] Motion gate opened.")
        self.motion_gate_waiting = False
        self.hold_reference = None

        if self.pending_trajectory:
            self.trajectory = self.pending_trajectory
            self.pending_trajectory = []
            self.trajectory_received_at = rospy.Time.now()
            self.active_trajectory_is_moving = True
            rospy.loginfo(
                "[multidof_to_mrs_reference] Activated delayed trajectory with %d points.",
                len(self.trajectory),
            )
            self.publish_reference(self.trajectory[0])

    def callback(self, msg: MultiDOFJointTrajectory):
        source_frame = msg.header.frame_id or self.source_frame
        transformed = []

        for point in msg.points:
            if not point.transforms:
                continue

            pose = PoseStamped()
            pose.header.stamp = rospy.Time(0)
            pose.header.frame_id = source_frame
            pose.pose.position.x = point.transforms[0].translation.x
            pose.pose.position.y = point.transforms[0].translation.y
            pose.pose.position.z = point.transforms[0].translation.z
            pose.pose.orientation = point.transforms[0].rotation

            try:
                pose_control = self._transform_pose(pose)
            except (
                tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException,
                tf2_ros.TransformException,
            ) as exc:
                rospy.logwarn_throttle(
                    1.0,
                    "[multidof_to_mrs_reference] TF %s -> %s failed: %s",
                    source_frame,
                    self.control_frame,
                    str(exc),
                )
                return

            quat = pose_control.pose.orientation
            _, _, yaw = euler_from_quaternion([quat.x, quat.y, quat.z, quat.w])
            transformed.append(
                {
                    "time_from_start": point.time_from_start.to_sec(),
                    "x": pose_control.pose.position.x,
                    "y": pose_control.pose.position.y,
                    "z": pose_control.pose.position.z,
                    "heading": yaw,
                }
            )

        if not transformed:
            rospy.logwarn_throttle(
                1.0, "[multidof_to_mrs_reference] Received empty trajectory."
            )
            return

        moving_trajectory = self._is_moving_trajectory(transformed)
        if self.use_fixed_altitude:
            transformed = self._apply_fixed_altitude(transformed)

        if self.wait_for_motion_gate and not self.motion_gate_ready:
            if self.motion_gate_waiting:
                if moving_trajectory:
                    self.pending_trajectory = transformed
                    self.hold_reference = self._build_gate_hold_reference(
                        transformed
                    )
                return

            if moving_trajectory:
                self.motion_gate_waiting = True
                self.pending_trajectory = transformed
                self.hold_reference = self._build_gate_hold_reference(transformed)
                rospy.loginfo(
                    "[multidof_to_mrs_reference] Blocking first moving trajectory until external stack is ready."
                )
                self.publish_reference(self.hold_reference)
                return

        self.trajectory = transformed
        self.pending_trajectory = []
        self.trajectory_received_at = rospy.Time.now()
        self.active_trajectory_is_moving = moving_trajectory
        rospy.loginfo(
            "[multidof_to_mrs_reference] Accepted %s trajectory with %d points.",
            "moving" if moving_trajectory else "stationary",
            len(self.trajectory),
        )
        self.publish_reference(self.trajectory[0])

    def timer_callback(self, _event):
        if self.motion_gate_waiting and self.hold_reference is not None:
            self.publish_reference(self.hold_reference)
            return

        if not self.trajectory or self.trajectory_received_at is None:
            return

        elapsed = (rospy.Time.now() - self.trajectory_received_at).to_sec()
        ref = self._sample_trajectory(elapsed)
        if ref is None:
            return
        self.publish_reference(ref)

    def _sample_trajectory(self, elapsed):
        if not self.trajectory:
            return None

        if elapsed <= self.trajectory[0]["time_from_start"]:
            return self.trajectory[0]

        for i in range(1, len(self.trajectory)):
            prev_ref = self.trajectory[i - 1]
            next_ref = self.trajectory[i]
            t0 = prev_ref["time_from_start"]
            t1 = next_ref["time_from_start"]
            if elapsed <= t1:
                if t1 <= t0:
                    return next_ref
                alpha = (elapsed - t0) / (t1 - t0)
                return {
                    "x": prev_ref["x"] + alpha * (next_ref["x"] - prev_ref["x"]),
                    "y": prev_ref["y"] + alpha * (next_ref["y"] - prev_ref["y"]),
                    "z": prev_ref["z"] + alpha * (next_ref["z"] - prev_ref["z"]),
                    "heading": interpolate_heading(
                        prev_ref["heading"], next_ref["heading"], alpha
                    ),
                    "time_from_start": elapsed,
                }

        if self.hold_last_point:
            return self.trajectory[-1]
        return None

    def _apply_fixed_altitude(self, trajectory):
        if not trajectory:
            return trajectory

        adjusted = []
        first_ref = dict(trajectory[0])
        dz = self.fixed_altitude - first_ref["z"]
        need_settle = abs(dz) > self.fixed_altitude_tolerance
        settle_time = 0.0

        if need_settle:
            settle_rate = max(self.fixed_altitude_rate, 1e-3)
            settle_time = abs(dz) / settle_rate
            settle_ref = dict(first_ref)
            settle_ref["z"] = self.fixed_altitude
            settle_ref["time_from_start"] = settle_time
            adjusted.append(first_ref)
            adjusted.append(settle_ref)
            rospy.loginfo(
                "[multidof_to_mrs_reference] Inserting altitude-settle phase: %.2f -> %.2f m over %.2f s.",
                first_ref["z"],
                self.fixed_altitude,
                settle_time,
            )

        for ref in trajectory:
            updated = dict(ref)
            updated["z"] = self.fixed_altitude
            updated["time_from_start"] = ref["time_from_start"] + settle_time
            adjusted.append(updated)

        return adjusted

    def _is_moving_trajectory(self, trajectory):
        if len(trajectory) < 2:
            return False

        x0 = trajectory[0]["x"]
        y0 = trajectory[0]["y"]
        z0 = trajectory[0]["z"]
        max_displacement = 0.0
        for ref in trajectory[1:]:
            dx = ref["x"] - x0
            dy = ref["y"] - y0
            dz = ref["z"] - z0
            max_displacement = max(max_displacement, math.sqrt(dx * dx + dy * dy + dz * dz))

        return max_displacement > self.moving_trajectory_position_threshold

    def _compute_path_heading(self, trajectory):
        if len(trajectory) < 2:
            return None

        x0 = trajectory[0]["x"]
        y0 = trajectory[0]["y"]
        for ref in trajectory[1:]:
            dx = ref["x"] - x0
            dy = ref["y"] - y0
            if math.hypot(dx, dy) > 1e-3:
                return math.atan2(dy, dx)

        return None

    def _build_gate_hold_reference(self, trajectory):
        if self.last_published_ref is not None:
            hold_ref = dict(self.last_published_ref)
        else:
            hold_ref = dict(trajectory[0])

        if self.gate_heading_source == "trajectory":
            hold_ref["heading"] = trajectory[0]["heading"]
        elif self.gate_heading_source == "path":
            path_heading = self._compute_path_heading(trajectory)
            if path_heading is not None:
                hold_ref["heading"] = path_heading

        return hold_ref

    def publish_reference(self, ref):
        heading = ref["heading"]
        allow_best_view_heading = not (
            self.motion_gate_waiting and self.disable_best_view_during_gate
        )
        look_at_heading = self._compute_best_view_heading(ref) if allow_best_view_heading else None
        if look_at_heading is not None:
            heading = look_at_heading
        elif (
            self.use_best_view_heading
            and self.active_trajectory_is_moving
            and self.ignore_trajectory_heading_for_moving_trajectory
            and self.last_published_ref is not None
        ):
            heading = self.last_published_ref["heading"]

        msg = ReferenceStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.control_frame
        msg.reference.position.x = ref["x"]
        msg.reference.position.y = ref["y"]
        z_ref = self.fixed_altitude if self.use_fixed_altitude else ref["z"]
        msg.reference.position.z = z_ref
        msg.reference.heading = heading
        self.pub.publish(msg)
        self.last_published_ref = {
            "x": ref["x"],
            "y": ref["y"],
            "z": z_ref,
            "heading": heading,
        }

    def _compute_best_view_heading(self, ref):
        if not self.use_best_view_heading or self.latest_best_view is None:
            return None

        if not self._ensure_camera_yaw_offset():
            return None

        try:
            best_view_control = self._transform_point(self.latest_best_view)
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
            tf2_ros.TransformException,
        ) as exc:
            rospy.logwarn_throttle(
                1.0,
                "[multidof_to_mrs_reference] TF %s -> %s failed for best_view_point: %s",
                self.latest_best_view.header.frame_id,
                self.control_frame,
                str(exc),
            )
            return None

        dx = best_view_control.point.x - ref["x"]
        dy = best_view_control.point.y - ref["y"]
        if math.hypot(dx, dy) < self.best_view_min_xy_dist:
            return None

        psi_target = math.atan2(dy, dx)
        return wrap_pi(psi_target - self.camera_yaw_offset)

    def _ensure_camera_yaw_offset(self):
        if not self.use_best_view_heading:
            return False
        if not self.use_camera_yaw_offset:
            self.camera_yaw_offset = 0.0
            self.have_camera_yaw_offset = True
            return True
        if self.have_camera_yaw_offset:
            return True

        try:
            tf_body_camera = self.tf_buffer.lookup_transform(
                self.body_frame,
                self.camera_optical_frame,
                rospy.Time(0),
                timeout=rospy.Duration(self.transform_timeout),
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
            tf2_ros.TransformException,
        ) as exc:
            rospy.logwarn_throttle(
                1.0,
                "[multidof_to_mrs_reference] TF %s -> %s failed for camera yaw offset: %s",
                self.body_frame,
                self.camera_optical_frame,
                str(exc),
            )
            return False

        q = tf_body_camera.transform.rotation
        rotation = quaternion_matrix([q.x, q.y, q.z, q.w])

        # In ROS optical frames the viewing axis is +Z.
        forward_in_body = rotation.dot([0.0, 0.0, 1.0, 0.0])
        fx = float(forward_in_body[0])
        fy = float(forward_in_body[1])
        if abs(fx) < 1e-6 and abs(fy) < 1e-6:
            return False

        self.camera_yaw_offset = math.atan2(fy, fx)
        self.have_camera_yaw_offset = True
        return True

    def _transform_point(self, point: PointStamped) -> PointStamped:
        if not self.use_tf or point.header.frame_id == self.control_frame:
            point_out = PointStamped()
            point_out.header.stamp = point.header.stamp
            point_out.header.frame_id = self.control_frame
            point_out.point = point.point
            return point_out

        try:
            point_latest = PointStamped()
            point_latest.header.frame_id = point.header.frame_id
            point_latest.header.stamp = rospy.Time(0)
            point_latest.point = point.point
            return self.tf_buffer.transform(
                point_latest,
                self.control_frame,
                timeout=rospy.Duration(self.transform_timeout),
            )
        except tf2_ros.ExtrapolationException:
            if not self.use_latest_tf_fallback:
                raise

            point_latest = PointStamped()
            point_latest.header.frame_id = point.header.frame_id
            point_latest.header.stamp = rospy.Time(0)
            point_latest.point = point.point
            return self.tf_buffer.transform(
                point_latest,
                self.control_frame,
                timeout=rospy.Duration(self.transform_timeout),
            )

    def _transform_pose(self, pose: PoseStamped) -> PoseStamped:
        if not self.use_tf or pose.header.frame_id == self.control_frame:
            pose_out = PoseStamped()
            pose_out.header.stamp = pose.header.stamp
            pose_out.header.frame_id = self.control_frame
            pose_out.pose = pose.pose
            return pose_out

        try:
            return self.tf_buffer.transform(
                pose, self.control_frame, timeout=rospy.Duration(self.transform_timeout)
            )
        except tf2_ros.ExtrapolationException:
            if not self.use_latest_tf_fallback:
                raise

            pose_latest = PoseStamped()
            pose_latest.header.stamp = rospy.Time(0)
            pose_latest.header.frame_id = pose.header.frame_id
            pose_latest.pose = pose.pose
            return self.tf_buffer.transform(
                pose_latest,
                self.control_frame,
                timeout=rospy.Duration(self.transform_timeout),
            )


if __name__ == "__main__":
    rospy.init_node("multidof_to_mrs_reference")
    MultiDofToMrsReferenceBridge()
    rospy.spin()
