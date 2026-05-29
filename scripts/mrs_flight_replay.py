#!/usr/bin/env python3

import csv
import math
import os
import sys

import rospy
import tf
from geometry_msgs.msg import Point

script_dir = os.path.dirname(os.path.abspath(__file__))
if script_dir not in sys.path:
    sys.path.insert(0, script_dir)
else:
    sys.path.remove(script_dir)
    sys.path.insert(0, script_dir)

from flight_record_filter import filter_record_rows, set_path_heading
from mrs_msgs.msg import Reference, ReferenceStamped, TrajectoryReference


def expand_path(path):
    return os.path.abspath(os.path.expandvars(os.path.expanduser(path)))


def as_bool(value, default=False):
    if value is None or value == "":
        return default
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def as_float(row, key, default=0.0):
    value = row.get(key, "")
    if value == "":
        return default
    return float(value)


def wrap_pi(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def heading_from_row(row):
    if row.get("heading", ""):
        return as_float(row, "heading")
    if row.get("yaw", ""):
        return as_float(row, "yaw")
    if all(row.get(key, "") for key in ("qx", "qy", "qz", "qw")):
        quat = (
            as_float(row, "qx"),
            as_float(row, "qy"),
            as_float(row, "qz"),
            as_float(row, "qw", 1.0),
        )
        _, _, yaw = tf.transformations.euler_from_quaternion(quat)
        return yaw
    return 0.0


class MrsFlightReplay(object):
    def __init__(self):
        rospy.init_node("mrs_flight_replay")

        self.uav_name = rospy.get_param("~uav_name", "uav1")
        self.input_file = expand_path(rospy.get_param("~input_file", ""))
        self.mode = rospy.get_param("~mode", "auto")
        self.topic = rospy.get_param("~topic", "")
        self.frame_id_override = rospy.get_param("~frame_id", "")
        self.default_frame_id = rospy.get_param("~default_frame_id", "%s/local_origin" % self.uav_name)
        self.speed_scale = float(rospy.get_param("~speed_scale", 1.0))
        self.start_delay = float(rospy.get_param("~start_delay", 0.0))
        self.loop = as_bool(rospy.get_param("~loop", False))
        self.yaw_offset = float(rospy.get_param("~yaw_offset", 0.0))
        self.relative_to_current = as_bool(rospy.get_param("~relative_to_current", False))
        self.target_frame = rospy.get_param("~target_frame", "%s/local_origin" % self.uav_name)
        self.child_frame = rospy.get_param("~child_frame", "%s/fcu" % self.uav_name)
        self.altitude_source = rospy.get_param("~altitude_source", "csv").strip().lower()
        self.fixed_altitude = float(rospy.get_param("~fixed_altitude", 1.5))
        self.filter_enabled = as_bool(rospy.get_param("~filter_enabled", False))
        self.filter_min_distance = float(rospy.get_param("~filter_min_distance", 0.25))
        self.filter_simplify_tolerance = float(
            rospy.get_param("~filter_simplify_tolerance", 0.10)
        )
        self.filter_max_distance = float(rospy.get_param("~filter_max_distance", 0.50))
        self.filter_smoothing_window = int(
            float(rospy.get_param("~filter_smoothing_window", 3))
        )
        self.filter_smoothing_passes = int(
            float(rospy.get_param("~filter_smoothing_passes", 1))
        )
        self.filter_retime = as_bool(rospy.get_param("~filter_retime", True))
        self.filter_speed_mps = float(rospy.get_param("~filter_speed_mps", 0.5))
        self.filter_heading_mode = rospy.get_param("~filter_heading_mode", "preserve").strip().lower()
        configured_heading_mode = rospy.get_param("~heading_mode", "")
        self.heading_mode = (
            configured_heading_mode.strip().lower()
            if configured_heading_mode
            else (self.filter_heading_mode.strip().lower() if self.filter_enabled else "preserve")
        )
        self.heading_rate_limit = float(rospy.get_param("~heading_rate_limit", 0.0))
        self.filter_stats_logged = False
        self.relative_offset = None
        self.tf_listener = tf.TransformListener() if self.relative_to_current else None

        if not self.input_file:
            raise RuntimeError("Set ~input_file to a recorded CSV file")
        if not os.path.isfile(self.input_file):
            raise RuntimeError("Input file does not exist: %s" % self.input_file)
        if self.speed_scale <= 0.0:
            raise RuntimeError("speed_scale must be > 0")
        if self.altitude_source not in ("csv", "fixed"):
            raise RuntimeError("altitude_source must be 'csv' or 'fixed'")
        if self.filter_enabled:
            if self.filter_min_distance < 0.0:
                raise RuntimeError("filter_min_distance must be >= 0")
            if self.filter_simplify_tolerance < 0.0:
                raise RuntimeError("filter_simplify_tolerance must be >= 0")
            if self.filter_max_distance < 0.0:
                raise RuntimeError("filter_max_distance must be >= 0")
            if self.filter_smoothing_window < 1:
                raise RuntimeError("filter_smoothing_window must be >= 1")
            if self.filter_smoothing_passes < 0:
                raise RuntimeError("filter_smoothing_passes must be >= 0")
            if self.filter_retime and self.filter_speed_mps <= 0.0:
                raise RuntimeError("filter_speed_mps must be > 0 when filter_retime is true")
            if self.filter_heading_mode not in ("preserve", "path"):
                raise RuntimeError("filter_heading_mode must be 'preserve' or 'path'")
        if self.heading_mode not in ("preserve", "path"):
            raise RuntimeError("heading_mode must be 'preserve' or 'path'")
        if self.heading_rate_limit < 0.0:
            raise RuntimeError("heading_rate_limit must be >= 0")

        if self.mode == "auto":
            self.mode = self.detect_mode()

        if self.filter_enabled and self.mode != "reference":
            raise RuntimeError("filter_enabled currently supports reference/tf_pose replay only")
        if self.heading_mode == "path" and self.mode != "reference":
            raise RuntimeError("heading_mode=path currently supports reference/tf_pose replay only")

        if self.mode == "trajectory":
            if not self.topic:
                self.topic = "/%s/control_manager/trajectory_reference" % self.uav_name
            self.pub = rospy.Publisher(self.topic, TrajectoryReference, queue_size=10)
        elif self.mode == "reference":
            if not self.topic:
                self.topic = "/%s/control_manager/reference" % self.uav_name
            self.pub = rospy.Publisher(self.topic, ReferenceStamped, queue_size=10)
        else:
            raise RuntimeError("Unsupported mode: %s" % self.mode)

        rospy.loginfo("[mrs_flight_replay] input_file=%s", self.input_file)
        rospy.loginfo("[mrs_flight_replay] mode=%s topic=%s", self.mode, self.topic)
        if self.altitude_source == "fixed":
            rospy.loginfo(
                "[mrs_flight_replay] overriding replay altitude with z=%.2f",
                self.fixed_altitude,
            )
        if self.filter_enabled:
            rospy.loginfo(
                "[mrs_flight_replay] filtering enabled: min_distance=%.2f m, "
                "simplify_tolerance=%.2f m, max_distance=%.2f m, "
                "smoothing_window=%d, retime=%s, speed=%.2f m/s, effective_speed=%.2f m/s",
                self.filter_min_distance,
                self.filter_simplify_tolerance,
                self.filter_max_distance,
                self.filter_smoothing_window,
                self.filter_retime,
                self.filter_speed_mps,
                self.filter_speed_mps * self.speed_scale,
            )
        if self.heading_mode == "path":
            rospy.loginfo("[mrs_flight_replay] heading_mode=path: yaw follows replay path direction")
        if self.heading_rate_limit > 0.0:
            rospy.loginfo(
                "[mrs_flight_replay] heading_rate_limit=%.2f rad/s",
                self.heading_rate_limit,
            )

    def detect_mode(self):
        with open(self.input_file, "r") as handle:
            reader = csv.DictReader(handle)
            names = reader.fieldnames or []
        if "point_index" in names and "input_id" in names:
            return "trajectory"
        return "reference"

    def read_rows(self):
        with open(self.input_file, "r") as handle:
            rows = list(csv.DictReader(handle))
        if self.filter_enabled:
            rows = self.filter_rows(rows)
        rows = self.apply_relative_offset(rows)
        if self.heading_mode == "path":
            rows = set_path_heading(rows)
        return rows

    def filter_rows(self, rows):
        filtered, stats = filter_record_rows(
            rows,
            min_distance=self.filter_min_distance,
            simplify_tolerance=self.filter_simplify_tolerance,
            max_distance=self.filter_max_distance,
            smoothing_window=self.filter_smoothing_window,
            smoothing_passes=self.filter_smoothing_passes,
            retime=self.filter_retime,
            speed_mps=self.filter_speed_mps,
            heading_mode="preserve",
        )

        if not self.filter_stats_logged:
            rospy.loginfo(
                "[mrs_flight_replay] Filtered %d rows -> %d rows, distance %.2f m -> %.2f m",
                stats.get("input_rows", 0),
                stats.get("output_rows", 0),
                stats.get("input_distance_m", 0.0),
                stats.get("output_distance_m", 0.0),
            )
            self.filter_stats_logged = True

        return filtered

    def apply_relative_offset(self, rows):
        if not self.relative_to_current or not rows:
            return rows

        if self.relative_offset is None:
            first = rows[0]
            rospy.loginfo(
                "[mrs_flight_replay] Waiting for TF %s -> %s",
                self.target_frame,
                self.child_frame,
            )
            self.tf_listener.waitForTransform(
                self.target_frame, self.child_frame, rospy.Time(0), rospy.Duration(10.0)
            )
            trans, rot = self.tf_listener.lookupTransform(
                self.target_frame, self.child_frame, rospy.Time(0)
            )
            _, _, current_yaw = tf.transformations.euler_from_quaternion(rot)
            heading_offset = 0.0
            if self.heading_mode != "path":
                heading_offset = current_yaw - heading_from_row(first)
            self.relative_offset = {
                "x": trans[0] - as_float(first, "x"),
                "y": trans[1] - as_float(first, "y"),
                "z": trans[2] - as_float(first, "z"),
                "yaw": heading_offset,
            }
            rospy.loginfo(
                "[mrs_flight_replay] Relative replay offset dx=%.2f dy=%.2f dz=%.2f dyaw=%.1f deg",
                self.relative_offset["x"],
                self.relative_offset["y"],
                self.relative_offset["z"],
                self.relative_offset["yaw"] * 180.0 / 3.141592653589793,
            )

        shifted = []
        for row in rows:
            item = dict(row)
            item["x"] = str(as_float(row, "x") + self.relative_offset["x"])
            item["y"] = str(as_float(row, "y") + self.relative_offset["y"])
            item["z"] = str(as_float(row, "z") + self.relative_offset["z"])
            item["heading"] = str(wrap_pi(heading_from_row(row) + self.relative_offset["yaw"]))
            item["frame_id"] = self.target_frame
            item["target_frame"] = self.target_frame
            shifted.append(item)
        return shifted

    def row_time(self, row):
        if row.get("ros_time", ""):
            return float(row["ros_time"])
        if row.get("wall_time", ""):
            return float(row["wall_time"])
        return None

    def sleep_until_next(self, previous_time, current_time):
        if previous_time is None or current_time is None:
            return current_time
        dt = (current_time - previous_time) / self.speed_scale
        if dt > 0.0:
            rospy.sleep(dt)
        return current_time

    def time_delta(self, previous_time, current_time):
        if previous_time is None or current_time is None:
            return None
        dt = (current_time - previous_time) / self.speed_scale
        if dt <= 0.0:
            return None
        return dt

    def limit_heading_step(self, previous_heading, target_heading, dt):
        if previous_heading is None or dt is None or self.heading_rate_limit <= 0.0:
            return target_heading
        max_step = self.heading_rate_limit * dt
        error = wrap_pi(target_heading - previous_heading)
        return wrap_pi(previous_heading + clamp(error, -max_step, max_step))

    def reference_from_row(self, row):
        z_ref = self.fixed_altitude if self.altitude_source == "fixed" else as_float(row, "z")
        ref = Reference()
        ref.position = Point(
            as_float(row, "x"),
            as_float(row, "y"),
            z_ref,
        )
        ref.heading = wrap_pi(heading_from_row(row) + self.yaw_offset)
        return ref

    def frame_from_row(self, row):
        return (
            self.frame_id_override
            or row.get("frame_id", "")
            or row.get("target_frame", "")
            or self.default_frame_id
        )

    def replay_reference_once(self):
        rows = self.read_rows()
        if not rows:
            rospy.logwarn("[mrs_flight_replay] No rows in %s", self.input_file)
            return

        previous_time = None
        previous_heading = None
        published = 0
        for row in rows:
            if rospy.is_shutdown():
                break

            current_time = self.row_time(row)
            dt = self.time_delta(previous_time, current_time)
            if dt is not None:
                rospy.sleep(dt)
            previous_time = current_time

            msg = ReferenceStamped()
            msg.header.stamp = rospy.Time.now()
            msg.header.frame_id = self.frame_from_row(row)
            msg.reference = self.reference_from_row(row)
            msg.reference.heading = self.limit_heading_step(
                previous_heading,
                msg.reference.heading,
                dt,
            )
            previous_heading = msg.reference.heading
            self.pub.publish(msg)
            published += 1

        rospy.loginfo("[mrs_flight_replay] Published %d ReferenceStamped messages", published)

    def trajectory_messages(self):
        rows = self.read_rows()
        messages = []
        current_key = None
        current_rows = []

        for row in rows:
            key = (row.get("ros_time", ""), row.get("input_id", ""))
            if current_key is None:
                current_key = key
            if key != current_key:
                messages.append(self.build_trajectory_message(current_rows))
                current_rows = []
                current_key = key
            current_rows.append(row)

        if current_rows:
            messages.append(self.build_trajectory_message(current_rows))

        return [item for item in messages if item is not None]

    def build_trajectory_message(self, rows):
        if not rows:
            return None

        first = rows[0]
        msg = TrajectoryReference()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame_from_row(first)
        msg.input_id = int(float(first.get("input_id", "1") or 1))
        msg.dt = as_float(first, "dt", 0.1)
        msg.use_heading = as_bool(first.get("use_heading", ""), True)
        msg.fly_now = as_bool(first.get("fly_now", ""), True)
        msg.loop = as_bool(first.get("loop", ""), False)
        msg.points = [self.reference_from_row(row) for row in rows]
        return {
            "time": self.row_time(first),
            "msg": msg,
        }

    def replay_trajectory_once(self):
        messages = self.trajectory_messages()
        if not messages:
            rospy.logwarn("[mrs_flight_replay] No trajectory messages in %s", self.input_file)
            return

        previous_time = None
        published = 0
        for item in messages:
            if rospy.is_shutdown():
                break

            previous_time = self.sleep_until_next(previous_time, item["time"])
            msg = item["msg"]
            msg.header.stamp = rospy.Time.now()
            self.pub.publish(msg)
            published += 1

        rospy.loginfo("[mrs_flight_replay] Published %d TrajectoryReference messages", published)

    def run(self):
        if self.start_delay > 0.0:
            rospy.loginfo("[mrs_flight_replay] Waiting %.1f sec before replay", self.start_delay)
            rospy.sleep(self.start_delay)

        rospy.sleep(1.0)
        while not rospy.is_shutdown():
            if self.mode == "trajectory":
                self.replay_trajectory_once()
            else:
                self.replay_reference_once()

            if not self.loop:
                break


if __name__ == "__main__":
    try:
        MrsFlightReplay().run()
    except rospy.ROSInterruptException:
        pass
