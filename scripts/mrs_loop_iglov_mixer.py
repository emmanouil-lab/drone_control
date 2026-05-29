#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import rospy

from geometry_msgs.msg import PointStamped
from mrs_msgs.msg import ReferenceStamped, TrajectoryReference, Reference
from std_msgs.msg import Bool

import tf2_ros
import tf2_geometry_msgs
from tf.transformations import quaternion_matrix


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class LoopIglovMixer:
    """
    Input:
      - loop ReferenceStamped (position command) on /uav1/loop/reference
      - best view point on /best_view_point (PointStamped)

    Output:
      - TrajectoryReference on /uav1/control_manager/trajectory_reference
        in frame uav1/world_origin
    """

    def __init__(self):
        rospy.init_node("mrs_loop_iglov_mixer")

        self.uav = rospy.get_param("~uav_name", "uav1")

        # topics
        self.loop_ref_topic = rospy.get_param("~loop_ref_topic", f"/{self.uav}/loop/reference")
        self.best_view_topic = rospy.get_param("~best_view_topic", "/best_view_point")
        self.traj_topic = rospy.get_param("~traj_topic", f"/{self.uav}/control_manager/trajectory_reference")
        self.pause_topic = rospy.get_param("~pause_topic", f"/{self.uav}/debug/pause_motion")

        # frames
        self.control_frame = rospy.get_param("~control_frame", f"{self.uav}/world_origin")
        self.body_frame = rospy.get_param("~body_frame", f"{self.uav}/fcu_untilted")
        self.camera_optical_frame = rospy.get_param("~camera_optical_frame", f"{self.uav}/front_rgbd/color_optical")

        # publish/trajectory settings
        self.publish_hz = float(rospy.get_param("~publish_hz", 10.0))
        self.dt = float(rospy.get_param("~dt", 0.1))
        self.min_xy_dist = float(rospy.get_param("~min_xy_dist", 0.05))

        # make MPC happy: always send a 2-point segment (prev->curr)
        self.use_prev_point = bool(rospy.get_param("~use_prev_point", True))
        self.eps_if_no_prev = float(rospy.get_param("~eps_if_no_prev", 0.02))  # meters

        # state
        self.latest_loop = None  # ReferenceStamped
        self.latest_best = None  # PointStamped

        self.prev_ctrl_ref = None  # mrs_msgs/Reference
        self.input_id = 1
        self.paused = False

        # tf
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        # camera yaw offset alpha (body->camera optical)
        self.alpha = 0.0
        self.have_alpha = False

        # ROS
        rospy.Subscriber(self.loop_ref_topic, ReferenceStamped, self.cb_loop, queue_size=10)
        rospy.Subscriber(self.best_view_topic, PointStamped, self.cb_best, queue_size=10)
        rospy.Subscriber(self.pause_topic, Bool, self.cb_pause, queue_size=1)
        self.pub_traj = rospy.Publisher(self.traj_topic, TrajectoryReference, queue_size=10)

    def cb_loop(self, msg: ReferenceStamped):
        self.latest_loop = msg

    def cb_best(self, msg: PointStamped):
        self.latest_best = msg

    def cb_pause(self, msg: Bool):
        new_paused = bool(msg.data)
        if new_paused == self.paused:
            return
        self.paused = new_paused
        rospy.loginfo("[mrs_loop_iglov_mixer] %s command output.",
                      "Paused" if self.paused else "Resumed")

    @staticmethod
    def _copy_reference(src: Reference) -> Reference:
        dst = Reference()
        dst.position.x = src.position.x
        dst.position.y = src.position.y
        dst.position.z = src.position.z
        dst.heading = src.heading
        return dst

    def _publish_hold(self, hold_ref: Reference):
        traj = TrajectoryReference()
        traj.header.stamp = rospy.Time.now()
        traj.header.frame_id = self.control_frame
        traj.input_id = self.input_id
        traj.use_heading = True
        traj.fly_now = True
        traj.loop = False
        traj.dt = self.dt
        traj.points = [self._copy_reference(hold_ref), self._copy_reference(hold_ref)]
        self.pub_traj.publish(traj)
        self.input_id += 1

    def _hold_from_latest_loop(self):
        if self.latest_loop is None:
            return None

        try:
            cmd_ctrl = self._transform_point(
                self.latest_loop.header.frame_id,
                self.latest_loop.reference.position.x,
                self.latest_loop.reference.position.y,
                self.latest_loop.reference.position.z,
                self.control_frame
            )
        except Exception:
            return None

        hold_ref = Reference()
        hold_ref.position.x = cmd_ctrl.point.x
        hold_ref.position.y = cmd_ctrl.point.y
        hold_ref.position.z = cmd_ctrl.point.z
        hold_ref.heading = self.latest_loop.reference.heading
        return hold_ref

    def _ensure_alpha(self) -> bool:
        if self.have_alpha:
            return True
        try:
            tf_b_c = self.tf_buffer.lookup_transform(
                self.body_frame, self.camera_optical_frame, rospy.Time(0),
                timeout=rospy.Duration(0.4)
            )
        except Exception:
            return False

        q = tf_b_c.transform.rotation
        R = quaternion_matrix([q.x, q.y, q.z, q.w])

        # optical forward = +Z
        f_b = R.dot([0.0, 0.0, 1.0, 0.0])
        fx, fy = float(f_b[0]), float(f_b[1])

        if abs(fx) < 1e-6 and abs(fy) < 1e-6:
            return False

        self.alpha = math.atan2(fy, fx)
        self.have_alpha = True
        return True

    def _transform_point(self, frame_id: str, x: float, y: float, z: float, target_frame: str) -> PointStamped:
        pt = PointStamped()
        pt.header.frame_id = frame_id
        pt.header.stamp = rospy.Time(0)
        pt.point.x, pt.point.y, pt.point.z = x, y, z
        return self.tf_buffer.transform(pt, target_frame, timeout=rospy.Duration(0.4))

    def spin(self):
        rate = rospy.Rate(self.publish_hz)

        while not rospy.is_shutdown():
            if self.paused:
                hold_ref = self.prev_ctrl_ref if self.prev_ctrl_ref is not None else self._hold_from_latest_loop()
                if hold_ref is not None:
                    self._publish_hold(hold_ref)
                rate.sleep()
                continue

            if self.latest_loop is None or self.latest_best is None:
                rate.sleep()
                continue

            if not self._ensure_alpha():
                rate.sleep()
                continue

            loop = self.latest_loop

            # 1) loop commanded position -> control_frame
            try:
                cmd_ctrl = self._transform_point(
                    loop.header.frame_id,
                    loop.reference.position.x,
                    loop.reference.position.y,
                    loop.reference.position.z,
                    self.control_frame
                )
            except Exception:
                rate.sleep()
                continue

            # 2) best view point -> control_frame
            try:
                best_ctrl = self._transform_point(
                    self.latest_best.header.frame_id,
                    self.latest_best.point.x,
                    self.latest_best.point.y,
                    self.latest_best.point.z,
                    self.control_frame
                )
            except Exception:
                rate.sleep()
                continue

            dx = best_ctrl.point.x - cmd_ctrl.point.x
            dy = best_ctrl.point.y - cmd_ctrl.point.y

            if math.hypot(dx, dy) < self.min_xy_dist:
                rate.sleep()
                continue

            psi_target = math.atan2(dy, dx)
            heading_cmd = wrap_pi(psi_target - self.alpha)

            # 3) TrajectoryReference (2-point)
            traj = TrajectoryReference()
            traj.header.stamp = rospy.Time.now()
            traj.header.frame_id = self.control_frame
            traj.input_id = self.input_id
            traj.use_heading = True
            traj.fly_now = True
            traj.loop = False
            traj.dt = self.dt

            curr = Reference()
            curr.position.x = cmd_ctrl.point.x
            curr.position.y = cmd_ctrl.point.y
            curr.position.z = cmd_ctrl.point.z
            curr.heading = heading_cmd

            if self.use_prev_point and self.prev_ctrl_ref is not None:
                traj.points = [self.prev_ctrl_ref, curr]
            else:
                # fallback: tiny segment so MPC sees motion
                p0 = Reference()
                p0.position.x = curr.position.x
                p0.position.y = curr.position.y
                p0.position.z = curr.position.z
                p0.heading = curr.heading

                p1 = Reference()
                p1.position.x = curr.position.x + self.eps_if_no_prev
                p1.position.y = curr.position.y
                p1.position.z = curr.position.z
                p1.heading = curr.heading

                traj.points = [p0, p1]

            self.pub_traj.publish(traj)

            self.prev_ctrl_ref = curr
            self.input_id += 1

            rate.sleep()


if __name__ == "__main__":
    try:
        LoopIglovMixer().spin()
    except rospy.ROSInterruptException:
        pass
