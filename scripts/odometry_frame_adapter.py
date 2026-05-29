#!/usr/bin/env python3

import copy

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_inverse, quaternion_matrix, quaternion_multiply


class OdometryFrameAdapter:
    def __init__(self):
        self.in_topic = rospy.get_param(
            "~in_topic", "/uav1/estimation_manager/odom_main"
        )
        self.out_topic = rospy.get_param(
            "~out_topic", "/active_3d_planning/odometry"
        )
        self.target_frame = rospy.get_param("~target_frame", "odom")
        self.target_child_frame = rospy.get_param("~target_child_frame", "")
        self.rebase_to_initial_pose = bool(
            rospy.get_param("~rebase_to_initial_pose", True)
        )
        self.rebase_with_rotation = bool(
            rospy.get_param("~rebase_with_rotation", True)
        )

        self.initial_position = None
        self.initial_quaternion = None
        self.initial_quaternion_inv = None
        self.initial_rotation_inv = None

        self.pub = rospy.Publisher(self.out_topic, Odometry, queue_size=10)
        self.sub = rospy.Subscriber(self.in_topic, Odometry, self.callback, queue_size=10)

        rospy.loginfo(
            "[odometry_frame_adapter] %s -> %s (frame=%s, child=%s, rebase=%s)",
            self.in_topic,
            self.out_topic,
            self.target_frame,
            self.target_child_frame or "<preserve>",
            self.rebase_to_initial_pose,
        )
        rospy.loginfo(
            "[odometry_frame_adapter] rebase_with_rotation=%s",
            self.rebase_with_rotation,
        )

    def callback(self, msg: Odometry):
        odom = copy.deepcopy(msg)
        if self.rebase_to_initial_pose:
            self._rebase_odometry(odom)
        odom.header.frame_id = self.target_frame
        if self.target_child_frame:
            odom.child_frame_id = self.target_child_frame
        self.pub.publish(odom)

    def _rebase_odometry(self, odom: Odometry):
        current_position = np.array(
            [
                odom.pose.pose.position.x,
                odom.pose.pose.position.y,
                odom.pose.pose.position.z,
            ],
            dtype=float,
        )
        current_quaternion = np.array(
            [
                odom.pose.pose.orientation.x,
                odom.pose.pose.orientation.y,
                odom.pose.pose.orientation.z,
                odom.pose.pose.orientation.w,
            ],
            dtype=float,
        )

        if self.initial_position is None:
            self.initial_position = current_position
            if self.rebase_with_rotation:
                self.initial_quaternion = current_quaternion
                self.initial_quaternion_inv = quaternion_inverse(current_quaternion)
                self.initial_rotation_inv = quaternion_matrix(
                    self.initial_quaternion_inv
                )[:3, :3]
            rospy.loginfo(
                "[odometry_frame_adapter] Latched initial pose for local odom frame."
            )

        if self.rebase_with_rotation:
            relative_position = self.initial_rotation_inv.dot(
                current_position - self.initial_position
            )
            relative_quaternion = quaternion_multiply(
                self.initial_quaternion_inv, current_quaternion
            )
        else:
            relative_position = current_position - self.initial_position
            relative_quaternion = current_quaternion

        odom.pose.pose.position.x = float(relative_position[0])
        odom.pose.pose.position.y = float(relative_position[1])
        odom.pose.pose.position.z = float(relative_position[2])
        odom.pose.pose.orientation.x = float(relative_quaternion[0])
        odom.pose.pose.orientation.y = float(relative_quaternion[1])
        odom.pose.pose.orientation.z = float(relative_quaternion[2])
        odom.pose.pose.orientation.w = float(relative_quaternion[3])

        linear_velocity = np.array(
            [
                odom.twist.twist.linear.x,
                odom.twist.twist.linear.y,
                odom.twist.twist.linear.z,
            ],
            dtype=float,
        )
        angular_velocity = np.array(
            [
                odom.twist.twist.angular.x,
                odom.twist.twist.angular.y,
                odom.twist.twist.angular.z,
            ],
            dtype=float,
        )
        if self.rebase_with_rotation:
            relative_linear_velocity = self.initial_rotation_inv.dot(linear_velocity)
            relative_angular_velocity = self.initial_rotation_inv.dot(angular_velocity)
        else:
            relative_linear_velocity = linear_velocity
            relative_angular_velocity = angular_velocity

        odom.twist.twist.linear.x = float(relative_linear_velocity[0])
        odom.twist.twist.linear.y = float(relative_linear_velocity[1])
        odom.twist.twist.linear.z = float(relative_linear_velocity[2])
        odom.twist.twist.angular.x = float(relative_angular_velocity[0])
        odom.twist.twist.angular.y = float(relative_angular_velocity[1])
        odom.twist.twist.angular.z = float(relative_angular_velocity[2])


if __name__ == "__main__":
    rospy.init_node("odometry_frame_adapter")
    OdometryFrameAdapter()
    rospy.spin()
