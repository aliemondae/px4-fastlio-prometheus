#!/usr/bin/env python3
"""Bounded, repeatable MARSIM/FAST-LIO/PX4 motion measurement.

Run this in a ROS Noetic environment with the estimator-only stack already
running. It publishes an absolute MARSIM ``/goal`` when requested, waits for
the commanded state to settle, then emits medians of independently stamped
reference, FAST-LIO, bridge, and PX4 odometry samples as JSON.

It never records a rosbag, changes PX4 parameters, arms a vehicle, or commands
PX4. MARSIM and PX4 are intentionally separate simulations in this project.
"""
import argparse
import json
import statistics
import time

import rospy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry


TOPICS = {
    "marsim_reference": ("/quad_0/lidar_slam/odom", Odometry),
    "fastlio": ("/Odometry", Odometry),
    "bridge": ("/mavros/vision_pose/pose_cov", PoseWithCovarianceStamped),
    "px4_local": ("/mavros/local_position/odom", Odometry),
}


def position(msg):
    pose = msg.pose.pose
    return (pose.position.x, pose.position.y, pose.position.z)


def median_position(samples):
    return [round(statistics.median(axis), 4) for axis in zip(*samples)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--goal", type=float, nargs=3, metavar=("X", "Y", "Z"))
    parser.add_argument("--settle-seconds", type=float, default=6.0)
    parser.add_argument("--sample-seconds", type=float, default=2.0)
    args = parser.parse_args()

    rospy.init_node("week2_motion_probe", anonymous=True)
    latest = {}
    samples = {name: [] for name in TOPICS}

    def make_callback(name):
        def callback(msg):
            latest[name] = msg
        return callback

    for name, (topic, msg_type) in TOPICS.items():
        rospy.Subscriber(topic, msg_type, make_callback(name), queue_size=10)
    goal_pub = rospy.Publisher("/goal", PoseStamped, queue_size=10)

    deadline = time.monotonic() + 30.0
    while len(latest) != len(TOPICS) and time.monotonic() < deadline and not rospy.is_shutdown():
        rospy.sleep(0.05)
    if len(latest) != len(TOPICS):
        missing = sorted(set(TOPICS) - set(latest))
        raise RuntimeError("missing fresh messages from: " + ", ".join(missing))

    if args.goal:
        goal = PoseStamped()
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = args.goal
        goal.pose.orientation.w = 1.0
        end_publish = time.monotonic() + 1.0
        while time.monotonic() < end_publish and not rospy.is_shutdown():
            goal.header.stamp = rospy.Time.now()
            goal_pub.publish(goal)
            rospy.sleep(0.05)
        rospy.sleep(args.settle_seconds)

    sample_end = time.monotonic() + args.sample_seconds
    while time.monotonic() < sample_end and not rospy.is_shutdown():
        for name, msg in latest.items():
            samples[name].append(position(msg))
        rospy.sleep(0.05)

    result = {
        "goal": args.goal,
        "medians_m": {name: median_position(values) for name, values in samples.items()},
        "sample_count": min(len(values) for values in samples.values()),
        "ros_time": rospy.Time.now().to_sec(),
    }
    print(json.dumps(result, sort_keys=True))


if __name__ == "__main__":
    main()
