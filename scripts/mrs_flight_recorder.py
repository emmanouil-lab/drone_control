#!/usr/bin/env python3

import csv
import json
import os
import time

import rospy
import tf
from mrs_msgs.msg import ReferenceStamped, TrajectoryReference
from nav_msgs.msg import Odometry


def expand_path(path):
    return os.path.abspath(os.path.expandvars(os.path.expanduser(path)))


class MrsFlightRecorder(object):
    def __init__(self):
        rospy.init_node("mrs_flight_recorder")

        self.uav_name = rospy.get_param("~uav_name", "uav1")
        self.odom_topic = rospy.get_param(
            "~odom_topic", "/%s/estimation_manager/odom_main" % self.uav_name
        )
        self.reference_topic = rospy.get_param(
            "~reference_topic", "/%s/control_manager/reference" % self.uav_name
        )
        self.loop_reference_topic = rospy.get_param(
            "~loop_reference_topic", "/%s/loop/reference" % self.uav_name
        )
        self.trajectory_reference_topic = rospy.get_param(
            "~trajectory_reference_topic",
            "/%s/control_manager/trajectory_reference" % self.uav_name,
        )
        self.target_frame = rospy.get_param("~target_frame", "%s/local_origin" % self.uav_name)
        self.child_frame = rospy.get_param("~child_frame", "%s/fcu" % self.uav_name)
        self.output_dir = expand_path(
            rospy.get_param("~output_dir", "/workspaces/View_planning_ws/flight_records")
        )
        self.run_name = rospy.get_param("~run_name", "")
        self.duration_sec = float(rospy.get_param("~duration_sec", 300.0))
        self.sample_hz = float(rospy.get_param("~sample_hz", 20.0))

        self.last_write_time = 0.0
        self.last_tf_write_time = 0.0
        self.odom_rows = 0
        self.tf_rows = 0
        self.reference_rows = 0
        self.loop_reference_rows = 0
        self.trajectory_rows = 0
        self.files = []
        self.odom_file = None
        self.odom_writer = None
        self.tf_file = None
        self.tf_writer = None
        self.reference_file = None
        self.reference_writer = None
        self.loop_reference_file = None
        self.loop_reference_writer = None
        self.trajectory_file = None
        self.trajectory_writer = None
        self.tf_listener = tf.TransformListener()

        rospy.on_shutdown(self.close_file)
        self.odom_sub = rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=100)
        self.reference_sub = rospy.Subscriber(
            self.reference_topic, ReferenceStamped, self.reference_cb, queue_size=100
        )
        self.loop_reference_sub = rospy.Subscriber(
            self.loop_reference_topic, ReferenceStamped, self.loop_reference_cb, queue_size=100
        )
        self.trajectory_sub = rospy.Subscriber(
            self.trajectory_reference_topic,
            TrajectoryReference,
            self.trajectory_reference_cb,
            queue_size=100,
        )

    def init_output(self):
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        if not self.run_name:
            self.run_name = "flight_%s" % timestamp

        self.run_dir = os.path.join(self.output_dir, self.run_name)
        os.makedirs(self.run_dir, exist_ok=True)

        metadata = {
            "uav_name": self.uav_name,
            "odom_topic": self.odom_topic,
            "reference_topic": self.reference_topic,
            "loop_reference_topic": self.loop_reference_topic,
            "trajectory_reference_topic": self.trajectory_reference_topic,
            "target_frame": self.target_frame,
            "child_frame": self.child_frame,
            "duration_sec": self.duration_sec,
            "sample_hz": self.sample_hz,
            "started_wall_time": timestamp,
        }
        with open(os.path.join(self.run_dir, "metadata.json"), "w") as handle:
            json.dump(metadata, handle, indent=2, sort_keys=True)

        self.odom_file = self.open_csv("executed_odom.csv")
        self.odom_writer = csv.writer(self.odom_file)
        self.odom_writer.writerow(
            [
                "wall_time",
                "ros_time",
                "x",
                "y",
                "z",
                "qx",
                "qy",
                "qz",
                "qw",
                "roll",
                "pitch",
                "yaw",
                "vx",
                "vy",
                "vz",
                "wx",
                "wy",
                "wz",
                "frame_id",
                "child_frame_id",
            ]
        )

        self.tf_file = self.open_csv("tf_pose.csv")
        self.tf_writer = csv.writer(self.tf_file)
        self.tf_writer.writerow(
            [
                "wall_time",
                "ros_time",
                "x",
                "y",
                "z",
                "qx",
                "qy",
                "qz",
                "qw",
                "roll",
                "pitch",
                "yaw",
                "target_frame",
                "child_frame",
            ]
        )

        self.reference_file = self.open_csv("control_manager_reference.csv")
        self.reference_writer = csv.writer(self.reference_file)
        self.reference_writer.writerow(
            ["wall_time", "ros_time", "x", "y", "z", "heading", "frame_id"]
        )

        self.loop_reference_file = self.open_csv("loop_reference.csv")
        self.loop_reference_writer = csv.writer(self.loop_reference_file)
        self.loop_reference_writer.writerow(
            ["wall_time", "ros_time", "x", "y", "z", "heading", "frame_id"]
        )

        self.trajectory_file = self.open_csv("trajectory_reference.csv")
        self.trajectory_writer = csv.writer(self.trajectory_file)
        self.trajectory_writer.writerow(
            [
                "wall_time",
                "ros_time",
                "input_id",
                "point_index",
                "x",
                "y",
                "z",
                "heading",
                "frame_id",
                "dt",
                "use_heading",
                "fly_now",
                "loop",
            ]
        )

        rospy.loginfo("[mrs_flight_recorder] Recording odom from %s", self.odom_topic)
        rospy.loginfo(
            "[mrs_flight_recorder] Recording TF pose %s -> %s",
            self.target_frame,
            self.child_frame,
        )
        rospy.loginfo(
            "[mrs_flight_recorder] Recording command topics: %s, %s, %s",
            self.reference_topic,
            self.loop_reference_topic,
            self.trajectory_reference_topic,
        )
        rospy.loginfo("[mrs_flight_recorder] Writing CSV to %s", self.run_dir)

    def open_csv(self, filename):
        handle = open(os.path.join(self.run_dir, filename), "w")
        self.files.append(handle)
        return handle

    def odom_cb(self, msg):
        if self.odom_writer is None:
            return

        now = time.time()
        if self.sample_hz > 0.0:
            period = 1.0 / self.sample_hz
            if now - self.last_write_time < period:
                return
        self.last_write_time = now

        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        lin = msg.twist.twist.linear
        ang = msg.twist.twist.angular
        roll, pitch, yaw = tf.transformations.euler_from_quaternion(
            (ori.x, ori.y, ori.z, ori.w)
        )

        self.odom_writer.writerow(
            [
                "%.6f" % now,
                "%.6f" % msg.header.stamp.to_sec(),
                "%.6f" % pos.x,
                "%.6f" % pos.y,
                "%.6f" % pos.z,
                "%.9f" % ori.x,
                "%.9f" % ori.y,
                "%.9f" % ori.z,
                "%.9f" % ori.w,
                "%.6f" % roll,
                "%.6f" % pitch,
                "%.6f" % yaw,
                "%.6f" % lin.x,
                "%.6f" % lin.y,
                "%.6f" % lin.z,
                "%.6f" % ang.x,
                "%.6f" % ang.y,
                "%.6f" % ang.z,
                msg.header.frame_id,
                msg.child_frame_id,
            ]
        )
        self.odom_rows += 1
        if self.odom_rows % 50 == 0:
            self.odom_file.flush()

    def reference_cb(self, msg):
        if self.reference_writer is None:
            return
        self.write_reference(self.reference_writer, msg)
        self.reference_rows += 1
        if self.reference_rows % 50 == 0:
            self.reference_file.flush()

    def loop_reference_cb(self, msg):
        if self.loop_reference_writer is None:
            return
        self.write_reference(self.loop_reference_writer, msg)
        self.loop_reference_rows += 1
        if self.loop_reference_rows % 50 == 0:
            self.loop_reference_file.flush()

    def write_reference(self, writer, msg):
        ref = msg.reference
        writer.writerow(
            [
                "%.6f" % time.time(),
                "%.6f" % msg.header.stamp.to_sec(),
                "%.6f" % ref.position.x,
                "%.6f" % ref.position.y,
                "%.6f" % ref.position.z,
                "%.6f" % ref.heading,
                msg.header.frame_id,
            ]
        )

    def trajectory_reference_cb(self, msg):
        if self.trajectory_writer is None:
            return

        now = time.time()
        ros_time = msg.header.stamp.to_sec()
        for point_index, point in enumerate(msg.points):
            self.trajectory_writer.writerow(
                [
                    "%.6f" % now,
                    "%.6f" % ros_time,
                    msg.input_id,
                    point_index,
                    "%.6f" % point.position.x,
                    "%.6f" % point.position.y,
                    "%.6f" % point.position.z,
                    "%.6f" % point.heading,
                    msg.header.frame_id,
                    "%.6f" % msg.dt,
                    int(bool(msg.use_heading)),
                    int(bool(msg.fly_now)),
                    int(bool(msg.loop)),
                ]
            )
            self.trajectory_rows += 1

        if self.trajectory_rows % 50 == 0:
            self.trajectory_file.flush()

    def log_tf_pose(self):
        if self.tf_writer is None:
            return

        now = time.time()
        if self.sample_hz > 0.0:
            period = 1.0 / self.sample_hz
            if now - self.last_tf_write_time < period:
                return
        self.last_tf_write_time = now

        try:
            trans, rot = self.tf_listener.lookupTransform(
                self.target_frame, self.child_frame, rospy.Time(0)
            )
        except (tf.Exception, tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            return

        roll, pitch, yaw = tf.transformations.euler_from_quaternion(rot)
        self.tf_writer.writerow(
            [
                "%.6f" % now,
                "%.6f" % rospy.Time.now().to_sec(),
                "%.6f" % trans[0],
                "%.6f" % trans[1],
                "%.6f" % trans[2],
                "%.9f" % rot[0],
                "%.9f" % rot[1],
                "%.9f" % rot[2],
                "%.9f" % rot[3],
                "%.6f" % roll,
                "%.6f" % pitch,
                "%.6f" % yaw,
                self.target_frame,
                self.child_frame,
            ]
        )
        self.tf_rows += 1
        if self.tf_rows % 50 == 0:
            self.tf_file.flush()

    def run(self):
        self.init_output()
        start_time = rospy.Time.now()
        rate = rospy.Rate(10.0)

        while not rospy.is_shutdown():
            if self.duration_sec > 0.0:
                elapsed = (rospy.Time.now() - start_time).to_sec()
                if elapsed >= self.duration_sec:
                    break
            self.log_tf_pose()
            rate.sleep()

        rospy.loginfo(
            "[mrs_flight_recorder] Finished. Saved odom=%d tf=%d ref=%d loop_ref=%d traj_points=%d in %s",
            self.odom_rows,
            self.tf_rows,
            self.reference_rows,
            self.loop_reference_rows,
            self.trajectory_rows,
            self.run_dir,
        )

    def close_file(self):
        for handle in self.files:
            if handle is not None and not handle.closed:
                handle.flush()
                handle.close()


if __name__ == "__main__":
    try:
        MrsFlightRecorder().run()
    except rospy.ROSInterruptException:
        pass
