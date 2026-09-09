#!/usr/bin/env python3
"""Publish FAST-LIO's local ENU/FLU pose to MAVROS external vision.

MAVROS performs the ENU->NED and FLU->FRD conversion when it emits
VISION_POSITION_ESTIMATE. This node deliberately does not duplicate it.
"""
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped

SUB_TOPIC = "/Odometry"
PUB_TOPIC = "/mavros/vision_pose/pose_cov"


def callback(msg):
    # FAST-LIO camera_init is a local initialization frame, established in the
    # MARSIM ENU-aligned sensor/body axes. Pose-only EV has no child frame ID;
    # map identifies a local world pose, not an optical-camera frame.
    out = PoseWithCovarianceStamped()
    out.header.stamp = msg.header.stamp
    out.header.frame_id = "map"
    out.pose = msg.pose
    pub.publish(out)


if __name__ == "__main__":
    rospy.init_node("fastlio_to_mavros")
    pub = rospy.Publisher(PUB_TOPIC, PoseWithCovarianceStamped, queue_size=10)
    rospy.Subscriber(SUB_TOPIC, Odometry, callback, queue_size=10)
    rospy.loginfo("FAST-LIO local ENU pose -> MAVROS vision_pose/pose_cov")
    rospy.spin()
