#!/usr/bin/env python3
"""Bounded measurement probe for the PX4-controlled Gazebo FAST-LIO path.

This tool never sends commands, changes PX4 parameters, arms a vehicle, or
uses Gazebo ground truth as localization input. Move the PX4-controlled Gazebo
vehicle by an independently chosen simulation-safe method, then run this tool
at each settled state and compare its diagnostic Gazebo truth displacement with
FAST-LIO and PX4 output displacements.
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
    "gazebo_ground_truth_enu": ("/gazebo_fastlio/ground_truth_pose", PoseStamped),
    "fastlio_enu": ("/Odometry", Odometry),
    "bridge_enu": ("/mavros/vision_pose/pose_cov", PoseWithCovarianceStamped),
    "px4_local_enu": ("/mavros/local_position/odom", Odometry),
}


def position(message):
    pose = message.pose.pose if hasattr(message.pose, "pose") else message.pose
    return (pose.position.x, pose.position.y, pose.position.z)


def key(message):
    stamp = message.header.stamp
    return (message.header.seq, stamp.secs, stamp.nsecs)


def median(values):
    return [round(statistics.median(axis), 4) for axis in zip(*values)]


def rate(stamps):
    if len(stamps) < 2 or stamps[-1] <= stamps[0]:
        return None
    return round((len(stamps) - 1) / (stamps[-1] - stamps[0]), 3)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sample-seconds", type=float, default=3.0)
    args = parser.parse_args()
    if args.sample_seconds <= 0:
        raise ValueError("--sample-seconds must be positive")

    rospy.init_node("gazebo_fastlio_motion_probe", anonymous=True)
    samples = {name: [] for name in TOPICS}
    stamps = {name: [] for name in TOPICS}
    seen = {name: set() for name in TOPICS}
    lock = threading.Lock()
    collecting = {"enabled": False}

    def callback_for(name):
        def callback(message):
            with lock:
                if not collecting["enabled"]:
                    return
                message_id = key(message)
                if message_id in seen[name]:
                    return
                seen[name].add(message_id)
                samples[name].append(position(message))
                stamps[name].append(message.header.stamp.to_sec())
        return callback

    for name, (topic, message_type) in TOPICS.items():
        rospy.Subscriber(topic, message_type, callback_for(name), queue_size=20)

    # Let subscriptions connect without polling and duplicating samples.
    rospy.sleep(1.0)
    with lock:
        collecting["enabled"] = True
    rospy.sleep(args.sample_seconds)
    with lock:
        collecting["enabled"] = False
        snapshot = {name: list(values) for name, values in samples.items()}
        stamp_snapshot = {name: list(values) for name, values in stamps.items()}

    missing = sorted(name for name, values in snapshot.items() if not values)
    if missing:
        raise RuntimeError("no unique messages from: " + ", ".join(missing))
    print(json.dumps({
        "sample_window_seconds": args.sample_seconds,
        "sample_counts": {name: len(values) for name, values in snapshot.items()},
        "observed_message_rates_hz": {name: rate(values) for name, values in stamp_snapshot.items()},
        "medians_m": {name: median(values) for name, values in snapshot.items()},
        "frame_note": "Gazebo truth is diagnostic only; compare displacements, not absolute origins.",
    }, sort_keys=True))


if __name__ == "__main__":
    main()
