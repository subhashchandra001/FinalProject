#!/usr/bin/env python2
# -*- coding: utf-8 -*-

from __future__ import print_function

import math
import rospy
import tf
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import Twist


class PathFollower(object):
    def __init__(self):
        rospy.loginfo("PathFollower: initializing...")

        # Parameters
        self.linear_speed = rospy.get_param("~linear_speed", 0.25)
        self.lookahead_dist = rospy.get_param("~lookahead_dist", 0.3)
        self.goal_tolerance = rospy.get_param("~goal_tolerance", 0.2)

        # Internal state
        self.current_path = []
        self.current_index = 0
        self.pose = None

        # Path-following state
        self.path_active = False          # True while following a path
        self.pausing_at_goal = False      # True during 5s pause at current waypoint
        self.pause_end_time = None        # rospy.Time when pause should end

        # Publisher and subscribers
        self.cmd_pub = rospy.Publisher("/cmd_vel_nav", Twist, queue_size=10)
        self.path_sub = rospy.Subscriber("/planned_path", Path, self.path_callback)
        self.odom_sub = rospy.Subscriber("/odom", Odometry, self.odom_callback)

        rospy.loginfo("PathFollower: node is up (subscribing to /planned_path and /odom).")

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def path_callback(self, msg):
        """Called when a new path is published by the planner."""
        self.current_path = list(msg.poses)
        self.current_index = 0

        # If the path has at least one waypoint, activate following.
        self.path_active = len(self.current_path) > 0
        self.pausing_at_goal = False
        self.pause_end_time = None

        rospy.loginfo("PathFollower: received new path with %d waypoints.", len(self.current_path))

        if not self.path_active:
            rospy.loginfo("PathFollower: empty path; publishing STOP.")
            self.publish_stop()

    def odom_callback(self, msg):
        """Called whenever odometry is updated; we use this to drive along the path."""
        self.pose = msg.pose.pose
        self.follow_path_step()

    # ------------------------------------------------------------------
    # Core path-following logic
    # ------------------------------------------------------------------
    def follow_path_step(self):
        # 1) Handle pause-at-waypoint behavior first
        if self.pausing_at_goal:
            now = rospy.Time.now()
            if now < self.pause_end_time:
                # Still in the 5-second pause window -> keep publishing STOP
                self.publish_stop()
                return
            else:
                # Pause finished; clear flags and either:
                #  - continue to next waypoint if path_active is True, or
                #  - remain stopped if path_active is False (final waypoint).
                rospy.loginfo("PathFollower: 5-second pause at waypoint finished.")
                self.pausing_at_goal = False
                self.pause_end_time = None
                self.publish_stop()
                # Do not issue motion here; next odom update will continue if path_active
                # is still True.

        # 2) If no active path, do nothing
        if not self.path_active:
            return

        # 3) Need pose to do anything
        if self.pose is None:
            return

        # 4) If we've already consumed all waypoints, stop
        if self.current_index >= len(self.current_path):
            rospy.loginfo_throttle(2.0, "PathFollower: path finished; stopping.")
            self.publish_stop()
            self.path_active = False
            return

        # Current robot pose
        x = self.pose.position.x
        y = self.pose.position.y

        # Orientation (quaternion -> yaw)
        q = self.pose.orientation
        yaw = self.quaternion_to_yaw(q)

        # Target waypoint
        target_pose_stamped = self.current_path[self.current_index]
        tx = target_pose_stamped.pose.position.x
        ty = target_pose_stamped.pose.position.y

        dx = tx - x
        dy = ty - y
        dist = math.sqrt(dx * dx + dy * dy)

        # If close enough to this waypoint, pause here for 5 seconds
        if dist < self.goal_tolerance:
            reached_index = self.current_index
            rospy.loginfo("PathFollower: reached waypoint %d at (%.2f, %.2f).",
                          reached_index, tx, ty)

            # Advance index to the next waypoint
            self.current_index += 1

            # If this was the last waypoint, mark path as finished
            if self.current_index >= len(self.current_path):
                rospy.loginfo("PathFollower: final waypoint reached; will stop after pause.")
                self.path_active = False

            # Start a 5-second pause at the current waypoint
            self.pausing_at_goal = True
            self.pause_end_time = rospy.Time.now() + rospy.Duration.from_sec(5.0)
            self.publish_stop()
            return

        # Otherwise, drive toward the current waypoint
        target_heading = math.atan2(dy, dx)
        heading_error = self.normalize_angle(target_heading - yaw)

        # Simple proportional control
        twist = Twist()
        twist.linear.x = self.linear_speed
        twist.angular.z = 2.0 * heading_error  # P-gain on heading

        self.cmd_pub.publish(twist)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def publish_stop(self):
        twist = Twist()
        self.cmd_pub.publish(twist)

    @staticmethod
    def quaternion_to_yaw(q):
        """Convert geometry_msgs/Quaternion to yaw (heading)."""
        quat = [q.x, q.y, q.z, q.w]
        (roll, pitch, yaw) = tf.transformations.euler_from_quaternion(quat)
        return yaw

    @staticmethod
    def normalize_angle(angle):
        """Wrap angle to [-pi, pi]."""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle


def main():
    rospy.init_node("path_follower")
    follower = PathFollower()
    rospy.spin()


if __name__ == "__main__":
    main()

