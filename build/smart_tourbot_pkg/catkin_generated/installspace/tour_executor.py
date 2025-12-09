#!/usr/bin/env python2
# -*- coding: utf-8 -*-

"""
tour_executor.py

High-level tour and P2P executor for SMART-TourBot.

Behavior:
  * Maintains a list of tour stops (semantic node names).
  * Acts as a small state machine with states:
      IDLE -> WAIT_PATH -> PRESENT (pause 5s) -> NEXT_STOP -> ...
  * Publishes /tour_goal (std_msgs/String) to trigger A* planning.
  * Subscribes to /planned_path (nav_msgs/Path) to know when a path is ready.
  * Logs what it is doing (for debugging and for your report).

New in this version:
  * At each stop, the robot "presents" for 5 seconds.
  * Console output clearly states which destination we are at and that we are pausing.
"""

import rospy
from std_msgs.msg import String, Bool
from nav_msgs.msg import Path


class TourExecutor(object):
    def __init__(self):
        rospy.loginfo("TourExecutor: initializing...")

        # Parameters
        self.mode = rospy.get_param("~mode", "tour")  # "tour" or "p2p"
        self.frame_id = rospy.get_param("~frame_id", "map")

        # Fixed tour order.
        # These names must match semantic node names used in world_model and route_planner.
        self.tour_stops = [
            "REPF_BAYS",
            "REPF_UPPER_WALKWAY",
            "DEH_ATRIUM",
            "DEH_CS_OFFICE",
            "HIGHLIGHT_HOUGEN",
        ]

        self.current_index = 0
        self.current_goal = None

        # State machine: IDLE, WAIT_PATH, PRESENT, NEXT_STOP, DONE
        self.state = "IDLE"

        # Whether the user/group is OK (from group_monitor, later)
        self.user_ok = True

        # Latest path received
        self.latest_path = None

        # Time when we entered PRESENT state
        self.present_start_time = None
        # How long to pause at each destination (seconds)
        self.present_duration = rospy.get_param("~present_duration", 10.0)

        # Publishers
        self.tour_goal_pub = rospy.Publisher("tour_goal",
                                             String,
                                             queue_size=1)

        # Subscribers
        self.path_sub = rospy.Subscriber("planned_path",
                                         Path,
                                         self.path_callback,
                                         queue_size=1)

        self.user_ok_sub = rospy.Subscriber("user_ok",
                                            Bool,
                                            self.user_ok_callback,
                                            queue_size=1)

        # Timer to drive the state machine at a fixed rate
        self.timer = rospy.Timer(rospy.Duration(1.0), self.update_state)

        rospy.loginfo("TourExecutor: initialized in state '%s', mode '%s'.",
                      self.state, self.mode)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def path_callback(self, msg):
        """Called when a new planned path is received from the planner."""
        rospy.loginfo("TourExecutor: received planned path with %d poses.",
                      len(msg.poses))
        self.latest_path = msg

        if self.state == "WAIT_PATH":
            rospy.loginfo("TourExecutor: path ready for goal '%s'.", self.current_goal)
            # Enter PRESENT state; PathFollower will execute the path.
            # We treat PRESENT as "we are at/arriving at the goal and narrating".
            self.state = "PRESENT"
            self.present_start_time = None  # will be set on first update_state in PRESENT

    def user_ok_callback(self, msg):
        """Called when group monitor updates whether user is following."""
        self.user_ok = msg.data
        if not self.user_ok:
            rospy.logwarn("TourExecutor: user/group may be lost or too far behind.")
        else:
            rospy.loginfo("TourExecutor: user/group is OK.")

    # ------------------------------------------------------------------
    # State machine update
    # ------------------------------------------------------------------
    def update_state(self, event):
        """Timer callback driving the high-level state machine."""
        if self.mode != "tour":
            # For now we only implement 'tour' mode.
            return

        if self.state == "IDLE":
            # Start the tour.
            if self.current_index < len(self.tour_stops):
                self.current_goal = self.tour_stops[self.current_index]
                rospy.loginfo("TourExecutor[IDLE]: starting tour. First stop: %s",
                              self.current_goal)
                self.request_plan(self.current_goal)
                self.state = "WAIT_PATH"
            else:
                rospy.loginfo("TourExecutor: no tour stops defined.")
                self.state = "DONE"

        elif self.state == "WAIT_PATH":
            # Just wait for path_callback to switch to PRESENT.
            rospy.loginfo_throttle(5.0,
                                   "TourExecutor[WAIT_PATH]: waiting for planned path...")

        elif self.state == "PRESENT":
            # At a highlight: pause here, narrate for present_duration seconds.
            if self.present_start_time is None:
                # First time we enter PRESENT for this stop
                self.present_start_time = rospy.Time.now()
                rospy.loginfo("TourExecutor[PRESENT]: robot is at '%s'. "
                              "Pausing %.1f seconds here.",
                              self.current_goal, self.present_duration)
                rospy.loginfo("TourExecutor[PRESENT]: narrating about this location "
                              "(placeholder: audio / screen text could go here).")
            else:
                elapsed = (rospy.Time.now() - self.present_start_time).to_sec()
                if elapsed >= self.present_duration:
                    # Done presenting at this stop; go to NEXT_STOP.
                    self.state = "NEXT_STOP"

        elif self.state == "NEXT_STOP":
            self.current_index += 1
            if self.current_index >= len(self.tour_stops):
                rospy.loginfo("TourExecutor[NEXT_STOP]: tour complete! No more highlights.")
                self.state = "DONE"
            else:
                self.current_goal = self.tour_stops[self.current_index]
                rospy.loginfo("TourExecutor[NEXT_STOP]: next tour stop is '%s'.",
                              self.current_goal)
                self.request_plan(self.current_goal)
                self.state = "WAIT_PATH"

        elif self.state == "DONE":
            rospy.loginfo_throttle(10.0,
                                   "TourExecutor[DONE]: tour finished. Waiting...")

        else:
            rospy.logwarn("TourExecutor: unknown state '%s'. Resetting to IDLE.",
                          self.state)
            self.state = "IDLE"

    # ------------------------------------------------------------------
    # Helper methods
    # ------------------------------------------------------------------
    def request_plan(self, goal_name):
        """Publish a tour_goal to trigger A* planning."""
        if not goal_name:
            rospy.logwarn("TourExecutor: cannot request plan for empty goal.")
            return
        msg = String()
        msg.data = goal_name
        rospy.loginfo("TourExecutor: requesting plan to '%s'.", goal_name)
        self.tour_goal_pub.publish(msg)


def main():
    rospy.init_node("tour_executor")
    node = TourExecutor()
    rospy.loginfo("TourExecutor node is up.")
    rospy.spin()


if __name__ == "__main__":
    main()

