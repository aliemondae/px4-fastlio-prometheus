#!/usr/bin/env python3
"""Bounded PX4/Gazebo-only offboard position step for validation.

This is intentionally separate from the passive measurement probe. It publishes
MAVROS local-position setpoints to the PX4 instance controlling the project
Gazebo model; it never talks to MARSIM and never uses Gazebo truth as an input.
It is simulation-only tooling, not real-aircraft flight software.
"""
import argparse

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.srv import CommandBool, SetMode


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--x", type=float, required=True, help="target local ENU east [m]")
    parser.add_argument("--y", type=float, required=True, help="target local ENU north [m]")
    parser.add_argument("--z", type=float, required=True, help="target local ENU up [m]")
    parser.add_argument("--warmup-seconds", type=float, default=3.0,
                        help="pre-offboard setpoint stream duration")
    parser.add_argument("--hold-seconds", type=float, default=5.0,
                        help="setpoint hold after OFFBOARD/arming request")
    parser.add_argument("--no-arm", action="store_true",
                        help="request OFFBOARD but do not request arming")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.warmup_seconds <= 0 or args.hold_seconds <= 0:
        raise ValueError("warmup and hold durations must be positive")

    rospy.init_node("gazebo_px4_offboard_step")
    publisher = rospy.Publisher("/mavros/setpoint_position/local", PoseStamped, queue_size=10)
    message = PoseStamped()
    message.header.frame_id = "map"
    message.pose.position.x = args.x
    message.pose.position.y = args.y
    message.pose.position.z = args.z
    message.pose.orientation.w = 1.0
    rate = rospy.Rate(20)

    def publish_for(seconds):
        deadline = rospy.Time.now() + rospy.Duration(seconds)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            message.header.stamp = rospy.Time.now()
            publisher.publish(message)
            rate.sleep()

    publish_for(args.warmup_seconds)
    rospy.wait_for_service("/mavros/set_mode", timeout=5.0)
    mode_result = rospy.ServiceProxy("/mavros/set_mode", SetMode)(0, "OFFBOARD")
    rospy.loginfo("OFFBOARD request: mode_sent=%s", mode_result.mode_sent)
    if not args.no_arm:
        rospy.wait_for_service("/mavros/cmd/arming", timeout=5.0)
        arm_result = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)(True)
        rospy.loginfo("arming request: success=%s result=%s", arm_result.success, arm_result.result)
    publish_for(args.hold_seconds)


if __name__ == "__main__":
    main()
