#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy

from std_msgs.msg import Bool
from std_srvs.srv import SetBool, SetBoolResponse, Trigger, TriggerResponse


class PauseToggleNode(object):
    def __init__(self):
        rospy.init_node("mrs_pause_toggle")

        self.pause_topic = rospy.get_param("~pause_topic", "/uav1/debug/pause_motion")
        self.paused = bool(rospy.get_param("~start_paused", False))

        self.pause_pub = rospy.Publisher(self.pause_topic, Bool, queue_size=1, latch=True)
        self.pause_pub.publish(Bool(data=self.paused))

        self.toggle_srv = rospy.Service("~toggle", Trigger, self.handle_toggle)
        self.set_pause_srv = rospy.Service("~set_pause", SetBool, self.handle_set_pause)
        self.state_srv = rospy.Service("~state", Trigger, self.handle_state)

        rospy.loginfo("[mrs_pause_toggle] pause_topic=%s initial_state=%s",
                      self.pause_topic, "paused" if self.paused else "running")

    def _publish_state(self):
        self.pause_pub.publish(Bool(data=self.paused))

    def handle_toggle(self, _req):
        self.paused = not self.paused
        self._publish_state()
        state = "paused" if self.paused else "running"
        rospy.loginfo("[mrs_pause_toggle] Toggled pause state -> %s", state)
        return TriggerResponse(success=True, message=state)

    def handle_set_pause(self, req):
        self.paused = bool(req.data)
        self._publish_state()
        state = "paused" if self.paused else "running"
        rospy.loginfo("[mrs_pause_toggle] Set pause state -> %s", state)
        return SetBoolResponse(success=True, message=state)

    def handle_state(self, _req):
        state = "paused" if self.paused else "running"
        return TriggerResponse(success=True, message=state)

    def spin(self):
        rospy.spin()


if __name__ == "__main__":
    try:
        PauseToggleNode().spin()
    except rospy.ROSInterruptException:
        pass
