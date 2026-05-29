#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import select
import sys
import termios
import tty

import rospy

from std_srvs.srv import Trigger


class PauseKeyboardNode(object):
    def __init__(self):
        rospy.init_node("mrs_pause_keyboard")

        self.toggle_service = rospy.get_param("~toggle_service", "mrs_pause_toggle/toggle")
        self.state_service = rospy.get_param("~state_service", "mrs_pause_toggle/state")
        self.poll_dt = float(rospy.get_param("~poll_dt", 0.1))

        rospy.loginfo("[mrs_pause_keyboard] waiting for services: %s, %s",
                      self.toggle_service, self.state_service)
        rospy.wait_for_service(self.toggle_service)
        rospy.wait_for_service(self.state_service)

        self.toggle_cli = rospy.ServiceProxy(self.toggle_service, Trigger)
        self.state_cli = rospy.ServiceProxy(self.state_service, Trigger)

    def _print_help(self):
        sys.stdout.write(
            "\n"
            "[mrs_pause_keyboard] controls:\n"
            "  p or SPACE : toggle pause/resume\n"
            "  s          : print current state\n"
            "  q          : quit keyboard node\n\n"
        )
        sys.stdout.flush()

    def spin(self):
        if not sys.stdin.isatty():
            rospy.logerr("[mrs_pause_keyboard] stdin is not a TTY. Run this node in a real terminal.")
            return

        self._print_help()

        fd = sys.stdin.fileno()
        old_attrs = termios.tcgetattr(fd)

        try:
            tty.setcbreak(fd)
            while not rospy.is_shutdown():
                ready, _, _ = select.select([sys.stdin], [], [], self.poll_dt)
                if not ready:
                    continue

                key = sys.stdin.read(1)
                if key in ("p", " "):
                    try:
                        resp = self.toggle_cli()
                        rospy.loginfo("[mrs_pause_keyboard] state -> %s", resp.message)
                    except rospy.ServiceException as exc:
                        rospy.logwarn("[mrs_pause_keyboard] toggle failed: %s", exc)
                elif key == "s":
                    try:
                        resp = self.state_cli()
                        rospy.loginfo("[mrs_pause_keyboard] state = %s", resp.message)
                    except rospy.ServiceException as exc:
                        rospy.logwarn("[mrs_pause_keyboard] state query failed: %s", exc)
                elif key == "q":
                    rospy.loginfo("[mrs_pause_keyboard] exiting")
                    break
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_attrs)


if __name__ == "__main__":
    try:
        PauseKeyboardNode().spin()
    except rospy.ROSInterruptException:
        pass
