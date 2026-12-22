#!/usr/bin/env python3
"""Send the goals of one scenario to move_base, record the controller's evaluation messages, stop at the end.

Goal sequencing follows the authors' mpc_nav_evaluator.py (nullspace_mpc repository): the next goal is sent
when the controller reports goal_reached away from the previous goal.
"""
import csv
import json
import math
import os
import sys

import rospy
import yaml
from gazebo_msgs.msg import ContactsState
from geometry_msgs.msg import PoseStamped
from mppi_eval_msgs.msg import MPPIEval
from nav_msgs.msg import Path

FIELDS = ["state_cost", "global_x", "global_y", "global_yaw", "cmd_vx", "cmd_vy", "cmd_yawrate",
          "cmd_steer_fl", "cmd_steer_fr", "cmd_steer_rl", "cmd_steer_rr",
          "cmd_rotor_fl", "cmd_rotor_fr", "cmd_rotor_rl", "cmd_rotor_rr", "calc_time_ms"]
GOAL_RADIUS = 0.5  # m, as upstream
CONTACT_LINKS = ("base_link", "front_left_wheel_rotor", "front_right_wheel_rotor",
                 "rear_left_wheel_rotor", "rear_right_wheel_rotor")
RESEND_AFTER = float(os.environ.get("RESEND_AFTER", "0"))  # s, 0 = send every goal once, as the authors do
START_DELAY = 5.0  # s, as in the authors' evaluator


class Episode:
    def __init__(self, scenario, csv_path, limit):
        with open(scenario) as stream:
            self.goals = [(g["goal_x"], g["goal_y"]) for g in yaml.safe_load(stream)["goals"]]
        self.limit = limit
        self.reached = 0
        self.last = (0.0, 0.0)
        self.first_stamp = None
        self.status = None
        self.touched = {}
        self.sent_at = None
        self.plan_end = None
        self.resent = 0
        self.stream = open(csv_path, "w", newline="")
        self.writer = csv.writer(self.stream)
        self.writer.writerow(["stamp", "mode"] + FIELDS + ["goals"])
        self.pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        for link in CONTACT_LINKS:  # one topic per sensor: with a shared topic Gazebo only delivered the body's
            rospy.Subscriber("/demo/contacts/" + link, ContactsState, self.on_contact, queue_size=50)
        rospy.Subscriber("/move_base/NavfnROS/plan", Path, self.on_plan, queue_size=1)
        rospy.Subscriber("/mppi/eval_info", MPPIEval, self.on_eval, queue_size=50)

    def send(self):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y = self.goals[self.reached]
        msg.pose.orientation.w = 1.0
        self.pub.publish(msg)
        self.sent_at = rospy.Time.now().to_sec()

    def on_plan(self, msg):
        if msg.poses:
            self.plan_end = (msg.poses[-1].pose.position.x, msg.poses[-1].pose.position.y)

    def resend_if_ignored(self):
        """move_base can drop a goal that arrives while it replans the previous one; send it again."""
        if self.status or rospy.Time.now().to_sec() - self.sent_at < RESEND_AFTER:
            return
        goal = self.goals[min(self.reached, len(self.goals) - 1)]
        if self.plan_end is None or math.hypot(self.plan_end[0] - goal[0], self.plan_end[1] - goal[1]) > 0.3:
            self.resent += 1
            self.send()

    def on_contact(self, msg):
        for state in msg.states:
            names = (state.collision1_name, state.collision2_name)
            other = [n for n in names if not n.startswith("fwids::")]
            if other and not other[0].startswith("ground_plane") and self.first_stamp is not None:
                key = other[0].split("::")[0]
                self.touched[key] = self.touched.get(key, 0) + 1

    def on_eval(self, msg):
        if self.status:
            return
        stamp = msg.header.stamp.to_sec()
        if self.first_stamp is None:
            self.first_stamp = stamp
        here = (msg.global_x, msg.global_y)
        if msg.goal_reached and math.hypot(here[0] - self.last[0], here[1] - self.last[1]) >= GOAL_RADIUS:
            self.reached += 1
            self.last = here
            if self.reached < len(self.goals):
                self.send()
            else:
                self.status = "all_goals"
        self.writer.writerow([stamp, msg.header.frame_id] + [getattr(msg, f) for f in FIELDS] + [self.reached])
        if not self.status and stamp - self.first_stamp > self.limit:
            self.status = "time_limit"

    def run(self):
        while rospy.Time.now().to_sec() < START_DELAY or self.pub.get_num_connections() == 0:
            rospy.sleep(0.1)
        rospy.wait_for_message("/move_base/local_costmap/costmap", rospy.AnyMsg)
        self.send()
        while not self.status and not rospy.is_shutdown():
            rospy.sleep(0.05)
            if RESEND_AFTER > 0:
                self.resend_if_ignored()
        self.stream.close()
        return {"status": self.status, "goals": self.reached, "total": len(self.goals), "touched": self.touched,
                "resent": self.resent}


def main():
    scenario, csv_path, json_path, limit = sys.argv[1:5]
    rospy.init_node("demo_episode")
    result = Episode(scenario, csv_path, float(limit)).run()
    with open(json_path, "w") as stream:
        json.dump(result, stream)


if __name__ == "__main__":
    main()
