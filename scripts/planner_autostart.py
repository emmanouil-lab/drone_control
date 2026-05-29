#!/usr/bin/env python3

import rospy
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool


class PlannerAutostart:
    def __init__(self):
        self.service_topic = rospy.get_param(
            "~service_topic", "/active_3d_planning/planner_node/toggle_running"
        )
        self.wait_for_topic = rospy.get_param("~wait_for_topic", "")
        self.wait_for_service_timeout = float(
            rospy.get_param("~wait_for_service_timeout", 30.0)
        )
        self.wait_for_topic_timeout = float(
            rospy.get_param("~wait_for_topic_timeout", 30.0)
        )
        self.startup_delay = float(rospy.get_param("~startup_delay", 3.0))
        self.wait_for_min_altitude = float(
            rospy.get_param("~wait_for_min_altitude", 0.0)
        )
        self.wait_for_altitude_topic = rospy.get_param(
            "~wait_for_altitude_topic", self.wait_for_topic
        )

    def _wait_for_message(self, topic_name: str, timeout: float):
        if not topic_name:
            return

        rospy.loginfo("[planner_autostart] Waiting for topic: %s", topic_name)
        if timeout > 0.0:
            rospy.wait_for_message(topic_name, rospy.AnyMsg, timeout=timeout)
        else:
            rospy.wait_for_message(topic_name, rospy.AnyMsg)

    def _wait_for_service(self, topic_name: str, timeout: float):
        rospy.loginfo("[planner_autostart] Waiting for service: %s", topic_name)
        if timeout > 0.0:
            rospy.wait_for_service(topic_name, timeout=timeout)
        else:
            rospy.wait_for_service(topic_name)

    def _wait_for_altitude(self, topic_name: str, min_altitude: float, timeout: float):
        if not topic_name or min_altitude <= 0.0:
            return

        rospy.loginfo(
            "[planner_autostart] Waiting for altitude %.2f m on topic: %s",
            min_altitude,
            topic_name,
        )
        deadline = None if timeout <= 0.0 else rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown():
            remaining = None
            if deadline is not None:
                remaining = (deadline - rospy.Time.now()).to_sec()
                if remaining <= 0.0:
                    raise rospy.ROSException(
                        "Timed out waiting for altitude threshold on {}".format(
                            topic_name
                        )
                    )
            msg = rospy.wait_for_message(
                topic_name, Odometry, timeout=remaining if remaining is not None else None
            )
            z = msg.pose.pose.position.z
            if z >= min_altitude:
                rospy.loginfo(
                    "[planner_autostart] Altitude gate passed: z=%.2f m >= %.2f m",
                    z,
                    min_altitude,
                )
                return

    def run(self):
        try:
            self._wait_for_message(self.wait_for_topic, self.wait_for_topic_timeout)
            self._wait_for_altitude(
                self.wait_for_altitude_topic,
                self.wait_for_min_altitude,
                self.wait_for_topic_timeout,
            )
            self._wait_for_service(
                self.service_topic, self.wait_for_service_timeout
            )
        except rospy.ROSException as exc:
            rospy.logerr("[planner_autostart] Startup wait failed: %s", str(exc))
            return

        if self.startup_delay > 0.0:
            rospy.loginfo(
                "[planner_autostart] Delaying planner start by %.2f s",
                self.startup_delay,
            )
            rospy.sleep(self.startup_delay)

        try:
            toggle_running = rospy.ServiceProxy(self.service_topic, SetBool)
            response = toggle_running(True)
            if response.success:
                rospy.loginfo("[planner_autostart] Planner started.")
            else:
                rospy.logwarn(
                    "[planner_autostart] Planner service returned success=false: %s",
                    response.message,
                )
        except rospy.ServiceException as exc:
            rospy.logerr("[planner_autostart] Service call failed: %s", str(exc))


if __name__ == "__main__":
    rospy.init_node("planner_autostart")
    PlannerAutostart().run()
