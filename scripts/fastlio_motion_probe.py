#!/usr/bin/env python3
"""Bounded, repeatable MARSIM/FAST-LIO/PX4 motion measurement.

Run this in a ROS Noetic environment with the estimator-only stack already
running. It publishes an absolute MARSIM ``/goal`` when requested, waits for
the commanded state to settle, then emits medians of unique incoming reference,
FAST-LIO, bridge, and PX4 odometry messages as JSON.

It never records a rosbag, changes PX4 parameters, arms a vehicle, or commands
PX4. MARSIM and PX4 are intentionally separate simulations in this project.
"""
import argparse
import json
import statistics
import threading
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


def message_key(msg):
    """Return a per-topic key that identifies one ROS message delivery.

    Every topic used here has a standard Header. Sequence numbers are useful
    when supplied, while the complete timestamp keeps a repeated sequence
    value from collapsing distinct messages.
    """
    stamp = msg.header.stamp
    return (msg.header.seq, stamp.secs, stamp.nsecs)


def observed_rate_hz(stamps):
    """Calculate a rate from unique ROS header timestamps when possible."""
    if len(stamps) < 2:
        return None
    duration = stamps[-1] - stamps[0]
    if duration <= 0.0:
        return None
    return round((len(stamps) - 1) / duration, 3)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--goal", type=float, nargs=3, metavar=("X", "Y", "Z"))
    parser.add_argument("--settle-seconds", type=float, default=6.0)
    parser.add_argument("--sample-seconds", type=float, default=2.0)
    args = parser.parse_args()

    rospy.init_node("fastlio_motion_probe", anonymous=True)
    latest = {}
    samples = {name: [] for name in TOPICS}
    sample_stamps = {name: [] for name in TOPICS}
    seen_keys = {name: set() for name in TOPICS}
    lock = threading.Lock()
    collecting = False

    def make_callback(name):
        def callback(msg):
            nonlocal collecting
            with lock:
                latest[name] = msg
                key = message_key(msg)
                if collecting and key not in seen_keys[name]:
                    seen_keys[name].add(key)
                    samples[name].append(position(msg))
                    sample_stamps[name].append(msg.header.stamp.to_sec())
        return callback

    for name, (topic, msg_type) in TOPICS.items():
        rospy.Subscriber(topic, msg_type, make_callback(name), queue_size=10)
    goal_pub = rospy.Publisher("/goal", PoseStamped, queue_size=10)

    deadline = time.monotonic() + 30.0
    while time.monotonic() < deadline and not rospy.is_shutdown():
        with lock:
            ready = len(latest) == len(TOPICS)
        if ready:
            break
        rospy.sleep(0.05)
    with lock:
        missing = sorted(set(TOPICS) - set(latest))
    if missing:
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

    with lock:
        for name in TOPICS:
            samples[name].clear()
            sample_stamps[name].clear()
            seen_keys[name].clear()
        collecting = True
    rospy.sleep(args.sample_seconds)
    with lock:
        collecting = False
        captured_samples = {name: list(values) for name, values in samples.items()}
        captured_stamps = {name: list(values) for name, values in sample_stamps.items()}

    missing_samples = sorted(name for name, values in captured_samples.items() if not values)
    if missing_samples:
        raise RuntimeError("no unique messages during sample window from: " + ", ".join(missing_samples))

    result = {
        "goal": args.goal,
        "medians_m": {name: median_position(values) for name, values in captured_samples.items()},
        "observed_message_rates_hz": {
            name: observed_rate_hz(stamps) for name, stamps in captured_stamps.items()
        },
        "sample_counts": {name: len(values) for name, values in captured_samples.items()},
        "sample_window_seconds": args.sample_seconds,
        "ros_time": rospy.Time.now().to_sec(),
    }
    print(json.dumps(result, sort_keys=True))


if __name__ == "__main__":
    main()
