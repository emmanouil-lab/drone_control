#!/usr/bin/env python3

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry


class OdometryToTF:
    def __init__(self):
        self.odom_topic = rospy.get_param(
            "~odom_topic", "/active_3d_planning/odometry"
        )
        self.parent_frame = rospy.get_param("~parent_frame", "odom")
        self.child_frame = rospy.get_param("~child_frame", "uav1/fcu")

        self.br = tf2_ros.TransformBroadcaster()
        self.sub = rospy.Subscriber(self.odom_topic, Odometry, self.callback, queue_size=50)

        rospy.loginfo(
            "[odometry_to_tf] %s -> TF %s -> %s",
            self.odom_topic,
            self.parent_frame,
            self.child_frame,
        )

    def callback(self, msg: Odometry):
        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = self.parent_frame
        transform.child_frame_id = self.child_frame
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = msg.pose.pose.orientation
        self.br.sendTransform(transform)


if __name__ == "__main__":
    rospy.init_node("odometry_to_tf")
    OdometryToTF()
    rospy.spin()
