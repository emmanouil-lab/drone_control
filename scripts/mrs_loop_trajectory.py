#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import math
import tf
from nav_msgs.msg import Odometry
from mrs_msgs.msg import ReferenceStamped
from geometry_msgs.msg import Point
from std_msgs.msg import Bool

class LoopTrajectoryNode(object):
    def __init__(self):
        rospy.init_node("view_loop_trajectory_node")

        # === Parameters ===
        self.loop_size = rospy.get_param("~loop_size", 2.0)      # δεν το χρησιμοποιείς τώρα, οκ
        self.z_ref     = rospy.get_param("~z_ref", 1.5)          # ύψος πτήσης
        self.speed     = rospy.get_param("~speed", 0.5)          # m/s
        self.rate_hz   = rospy.get_param("~rate", 20.0)          # Hz

        self.odom_topic = rospy.get_param("~odom_topic", "/uav1/estimation_manager/odom_main")
        self.ref_topic  = rospy.get_param("~reference_topic", "/uav1/loop/reference")
        self.pause_topic = rospy.get_param("~pause_topic", "/uav1/debug/pause_motion")
        self.frame_id_param = rospy.get_param("~frame_id", "")
        self.child_frame_id = rospy.get_param("~child_frame_id", "uav1/fcu")

        # === State ===
        self.odom = None
        self.have_init_pose = False
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_z = 0.0
        self.start_yaw = 0.0

        self.yaw_current = None
        self.yaw_rate = rospy.get_param("~yaw_rate", 1.5)  # rad/s (μέγιστη ταχύτητα αλλαγής yaw)


        self.waypoints_world = []   # [(x,y), ...] στο world frame
        self.current_segment = 0
        self.s_along_segment = 0.0  # απόσταση πάνω στο τρέχον segment [m]
        self.paused = False

        # === ROS I/O ===
        self.odom_sub = rospy.Subscriber(self.odom_topic, Odometry, self.odom_cb, queue_size=1)
        self.pause_sub = rospy.Subscriber(self.pause_topic, Bool, self.pause_cb, queue_size=1)
        self.ref_pub  = rospy.Publisher(self.ref_topic, ReferenceStamped, queue_size=1)

        self.tf_listener = tf.TransformListener()
        self.rate = rospy.Rate(self.rate_hz)

    def odom_cb(self, msg):
        self.odom = msg

    def pause_cb(self, msg):
        new_paused = bool(msg.data)
        if new_paused == self.paused:
            return
        self.paused = new_paused
        rospy.loginfo("[view_loop_trajectory] %s loop progression.",
                      "Paused" if self.paused else "Resumed")

    def wait_for_odom(self):
        rospy.loginfo("[view_loop_trajectory] Waiting for odom on %s...", self.odom_topic)
        while not rospy.is_shutdown() and self.odom is None:
            rospy.sleep(0.05)
        rospy.loginfo("[view_loop_trajectory] Got first odom.")

    def init_start_pose_and_waypoints(self):
        pos = self.odom.pose.pose.position
        ori = self.odom.pose.pose.orientation

        self.frame_id = self.frame_id_param or self.odom.header.frame_id

        if self.frame_id_param and self.frame_id != self.odom.header.frame_id:
            child_frame = self.odom.child_frame_id or self.child_frame_id

            try:
                self.tf_listener.waitForTransform(self.frame_id, child_frame, rospy.Time(0), rospy.Duration(5.0))
                trans, rot = self.tf_listener.lookupTransform(self.frame_id, child_frame, rospy.Time(0))

                self.start_x, self.start_y, self.start_z = trans
                _, _, self.start_yaw = tf.transformations.euler_from_quaternion(rot)

                rospy.loginfo("[view_loop_trajectory] Using frame_id from param: %s (child: %s)",
                              self.frame_id, child_frame)
            except (tf.Exception, tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException) as exc:
                rospy.logwarn("[view_loop_trajectory] Failed to transform %s into %s (%s). Falling back to odom frame.",
                              child_frame, self.frame_id, exc)
                self.frame_id = self.odom.header.frame_id
                self.start_x = pos.x
                self.start_y = pos.y
                self.start_z = pos.z

                quaternion = (ori.x, ori.y, ori.z, ori.w)
                _, _, self.start_yaw = tf.transformations.euler_from_quaternion(quaternion)
                rospy.loginfo("[view_loop_trajectory] Using frame_id from odom: %s", self.frame_id)
        else:
            self.start_x = pos.x
            self.start_y = pos.y
            self.start_z = pos.z

            quaternion = (ori.x, ori.y, ori.z, ori.w)
            _, _, self.start_yaw = tf.transformations.euler_from_quaternion(quaternion)
            rospy.loginfo("[view_loop_trajectory] Using frame_id from odom: %s", self.frame_id)

        rospy.loginfo("[view_loop_trajectory] Start pose: x=%.2f, y=%.2f, z=%.2f, yaw=%.2f deg",
                      self.start_x, self.start_y, self.start_z, math.degrees(self.start_yaw))

        if self.z_ref <= 0.0:
            self.z_ref = self.start_z

        # === Waypoints σε BODY frame (εσύ τα έχεις custom, τα κρατάω) ===
        wp_body = [

            # trajectory small house
        #    (0.0, 0.0),
        #    (8, 1.0),
        #    (8, -1.5),
        # #    (9.0, -2),
        # #    (10.0, -1.5),
        # #    (15.0, 0.0),
        # #    (15.0, 1.0),
        # #    (11, 1),
        # #    (11, -1.5),
        # #    (9.0, -2),
        # #    (12.0, -3),
        # #    (12.5, -4.5),
        # #    (15.0, -4.5),
        # #    (14.5, -2.7),
        # #    (12.0, -2.7),
        # #    (10.0, -2.7),
        # #    (10.0, -2.7),
        #    (8.2, -2.5),
        #    (8.2 , -5.5),
        #    (5.2 , -6.5),
        #    (5.2 , -4.5),
        #    (2.2, -4.5),
        #    (0.0, 0.0),

            (0.0, 0.0),
    (8, 1.0),
    (8, -1.5),
    (8.2, -2.5),
    (8.2, -5.5),
    (5.2, -6.5),
    (5.2, -4.5),
    (2.2, -4.5),

    # smooth epistrofi sto 0,0
    (1.7, -4.35),
    (1.25, -3.8),
    (0.9, -3.0),
    (0.6, -2.1),
    (0.35, -1.25),
    (0.15, -0.55),
    (0.0, 0.0),

        # (0,0),
        # (30,0),

        # (0,0),
        # (1,0),
        # (1,2),
        # (-1,2),
        # (-1,0),
        # (0,0),      


        # (8.0, 0.0),
        # (8.0, -4.0),
        # (0.0, -4.0),
        # (0.0, 0.0)


        # (0,0),
        # (3,0),
        # (3,-4),
        # (0,-4),
        # (0,0),


        # (0.0, 0.0),
        # (3.0, 2.0),
        # (7.0, 3.0),
        # (7.0, 5.0),
        # (3.0, 3.0),
        # (0.0 , 0.0),

        #mrs city trajectory big loop    

        #    (0.0, 0.0),
        #     (10.0, 0.0),
        #     (13.0, 0.0),
        #     (14.0, 1.0),
        #     (15.0, 2.5),
        #     (16.0, 3.5),
        #     (17.0, 4.5),
        #     (17.5, 5.5), 
        #     (18.0, 6.5),
        #     (18.0, 10), 
        #     (23.0, 10.0),  
        #     (25.0, 7.0), 
        #     (30.0, 7.0),    
        #     (44.0, 10.0),
        #     (44.0, 24.0),
        #     (30.0, 21.0),
        #     (20.0, 21.0),
        #     (-5, 24.0),
        #     (-5.0, 0.0),
        #     (0.0, 0.0), 
        #     (0.0, 0.0),
            

    # # Smooth έξοδος προς δεξιά (κρατάμε)
    # (4.0, 0.0),
    # (8.0, 0.0),
    # (11.0, 0.02),
    # (13.0, 0.10),

    # # ΠΙΟ ΝΩΡΙΤΕΡΗ ΣΤΡΟΦΗ προς πάνω (αντί να “κολλήσει” στο x=17)
    # (14.2, 0.30),
    # (15.2, 0.70),
    # (16.0, 1.30),
    # (16.5, 2.10),
    # (16.8, 3.10),

    # # Άνοδος με μικρή μεταβολή x (όχι τέλεια κάθετη)
    # (16.9, 4.5),
    # (16.95, 6.5),
    # (16.98, 9.0),
    # (16.98, 11.5),
    # (16.90, 14.0),
    # (16.70, 16.0),
    # (16.30, 17.6),
    # (15.70, 18.8),

    # # Πιο στρογγυλή κορυφή προς y≈20.5 (με "πλατιά" στροφή)
    # (14.8, 19.6),
    # (13.5, 20.15),
    # (12.0, 21.55),
    # (10.2, 22.85),
    # (8.6, 22.05),
    # (7.0, 22.15),

    # # Πάνω "ευθεία" αλλά με ελαφριά καμπύλη (όχι απόλυτα flat y)
    # (4.0, 21.25),
    # (1.0, 21.35),
    # (-2.5, 21.45),
    # (-6.0, 21.50),
    # (-8.5, 21.45),
    # (-10.0, 21.30),

    # # Πιο νωρίς στροφή προς τα κάτω (με τόξο)
    # (-10.8, 20.85),
    # (-11.5, 20.10),
    # (-12.1, 19.05),
    # (-12.6, 17.70),
    # (-12.85, 16.10),
    # (-13.0, 14.2),

    # # Κάθοδος με “σπάσιμο” καμπυλότητας (όχι μονοκόμματη κάθετη)
    # (-12.95, 12.0),
    # (-12.85, 9.8),
    # (-12.70, 7.8),
    # (-12.40, 6.1),
    # (-11.90, 4.9),
    # (-11.10, 4.2),
    # (-10.0, 4.0),

    # # Smooth επιστροφή στο origin (πιο “κυκλικό”)
    # (-8.8, 3.6),
    # (-7.5, 2.9),
    # (-6.0, 2.0),
    # (-4.6, 1.3),
    # (-3.2, 0.8),
    # (-2.0, 0.45),
    # (-1.0, 0.20),
    # (0.0, 0.0),


    #trajectory bookstore
    # (0.0, 0.0),
    # (3.0, 0.0),
    # (6.0, 0.0),
    # (9, 0.0),
    # (10, 3.0),
    # (12.1, 4.8),
    # (12.0, 7.0),
    # (11.0, 10.0),
    # (6.0, 10.0),
    # (6.0, -2.0),
    # (12.0 , -2.0),
    # (9.0, -2.0),
    # (9.0, 0.0),
    # (10.0, 3.0),
    # (6.0, 3.0),
    # (0.0 , 0.0),



    #trajectory factory 
    # (0.0, 0.0),
    # (5.0, 0.0),
    # (8.0, 0.0),
    # (8.0, -3.0),
    # (16.0, -3.0),
    # (16.0, -7.0),
    # (19.0, -7.0),
    # (22.0, -8.0),
    # (24.0, -4.0),
    # (24.0, -3.0),
    # (24.0, 0.0),
    # (30.0, 1.0),
    # (33.0, 1.0),
    # (33.0, 6.0),
    # (24.0, 3.0),
    # (19.0, 4.0),
    # (16.0, -4.0),
    # (8.0, -3.0),
    # (8.0, 0.0),
    # (5.0, 0.0),
    # (0.0, 0.0),


    #big dynamic city
   
    # (0,0),
    # (15,0),
    # (15,50),
    # (37,50),
    # (45,50),
    
    





    

        ]
        # (το append (0,0) είναι λίγο περιττό, αλλά δεν πειράζει)
        #wp_body.append((0.0, 0.0))

        # === Μετατροπή σε WORLD frame με βάση start pose + yaw ===
        self.waypoints_world = []
        cos_y = math.cos(self.start_yaw)
        sin_y = math.sin(self.start_yaw)

        for (bx, by) in wp_body:
            wx = self.start_x + cos_y * bx - sin_y * by
            wy = self.start_y + sin_y * bx + cos_y * by
            self.waypoints_world.append((wx, wy))

        rospy.loginfo("[view_loop_trajectory] Generated %d waypoints in world frame.", len(self.waypoints_world))

        self.current_segment = 0
        self.s_along_segment = 0.0
        self.yaw_current = self.start_yaw   # αρχικό yaw    
        self.have_init_pose = True

    def run(self):
        self.wait_for_odom()
        self.init_start_pose_and_waypoints()

        if len(self.waypoints_world) < 2:
            rospy.logerr("[view_loop_trajectory] Need at least 2 waypoints, got %d.", len(self.waypoints_world))
            return

        dt = 1.0 / self.rate_hz

        while not rospy.is_shutdown():
            if not self.have_init_pose:
                self.rate.sleep()
                continue

            
            

            i = self.current_segment
            j = (self.current_segment + 1) % len(self.waypoints_world) #loop
            j = self.current_segment + 1
            if j >= len(self.waypoints_world):
                rospy.loginfo("[view_loop_trajectory] Finished all waypoints. Stopping node.")
                rospy.signal_shutdown("Trajectory complete")
                break



            x0, y0 = self.waypoints_world[i]
            x1, y1 = self.waypoints_world[j]

            dx = x1 - x0
            dy = y1 - y0
            seg_len = math.sqrt(dx*dx + dy*dy)

            if seg_len < 1e-3:
                self.current_segment = j
                self.s_along_segment = 0.0
                self.rate.sleep()
                continue

            if not self.paused:
                self.s_along_segment += self.speed * dt

                if self.s_along_segment > seg_len:
                    self.s_along_segment -= seg_len
                    self.current_segment = j
                    self.rate.sleep()
                    continue

            t = self.s_along_segment / seg_len
            x_cmd = x0 + t * dx
            y_cmd = y0 + t * dy
            z_cmd = self.z_ref

            # yaw_cmd = self.start_yaw  # προς το παρόν, σταθερό (IGLOV θα το αλλάξει downstream)

            yaw_des = math.atan2(dy, dx)

            # wrap diff στο [-pi, pi]
            yaw_err = math.atan2(math.sin(yaw_des - self.yaw_current),
                                math.cos(yaw_des - self.yaw_current))

            # limit ρυθμού αλλαγής yaw
            max_step = self.yaw_rate * dt
            yaw_step = max(-max_step, min(max_step, yaw_err))

            self.yaw_current += yaw_step
            yaw_cmd = self.yaw_current


            ref = ReferenceStamped()
            ref.header.stamp = rospy.Time.now()
            ref.header.frame_id = self.frame_id

            ref.reference.position = Point(x_cmd, y_cmd, z_cmd)
            ref.reference.heading = yaw_cmd
            # Αν έχεις use_* flags, βάλε:
            # ref.reference.use_position = True
            # ref.reference.use_heading  = True

            self.ref_pub.publish(ref)
            self.rate.sleep()


if __name__ == "__main__":
    try:
        node = LoopTrajectoryNode()
        node.run()
    except rospy.ROSInterruptException:
        pass
