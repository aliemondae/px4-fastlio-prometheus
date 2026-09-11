#!/usr/bin/env python3
"""Bounded PX4/Gazebo OFFBOARD motion validation with unique measurements.

This simulation-only tool commands the PX4 instance controlling the project
Gazebo model.  It never contacts MARSIM and never supplies Gazebo ground truth
to PX4.  Ground truth is subscribed only to compare its displacement with the
FAST-LIO-derived external-localization path.
"""
import argparse
import json
import statistics
import threading
import time

import rospy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry


TOPICS = {
    "gazebo_ground_truth_enu": ("/gazebo_fastlio/ground_truth_pose", PoseStamped),
    "fastlio_enu": ("/Odometry", Odometry),
    "bridge_enu": ("/mavros/vision_pose/pose_cov", PoseWithCovarianceStamped),
    "px4_local_enu": ("/mavros/local_position/odom", Odometry),
}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--warmup-seconds", type=float, default=3.0)
    parser.add_argument("--rise-m", type=float, default=0.7)
    parser.add_argument("--x-step-m", type=float, default=0.6)
    parser.add_argument("--rise-hold-seconds", type=float, default=3.0)
    parser.add_argument("--x-hold-seconds", type=float, default=4.0)
    parser.add_argument("--return-hold-seconds", type=float, default=3.0)
    parser.add_argument("--state-timeout-seconds", type=float, default=5.0)
    return parser.parse_args()


def pose_position(message):
    pose = message.pose.pose if hasattr(message.pose, "pose") else message.pose
    return (pose.position.x, pose.position.y, pose.position.z)


def message_key(message):
    stamp = message.header.stamp
    return (message.header.seq, stamp.secs, stamp.nsecs)


def median(samples):
    return [round(statistics.median(axis), 4) for axis in zip(*samples)]


def observed_rate(stamps):
    if len(stamps) < 2 or stamps[-1] <= stamps[0]:
        return None
    return round((len(stamps) - 1) / (stamps[-1] - stamps[0]), 3)


class MotionValidation:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.state = State()
        self.latest = {}
        self.active_phase = None
        self.phase_samples = {}
        self.phase_stamps = {}
        self.phase_seen = {}
        self.publisher = rospy.Publisher("/mavros/setpoint_position/local", PoseStamped,
                                         queue_size=10)
        self.setpoint = PoseStamped()
        self.setpoint.header.frame_id = "map"
        self.setpoint.pose.orientation.w = 1.0
        self.rate = rospy.Rate(20)
        rospy.Subscriber("/mavros/state", State, self.state_callback, queue_size=20)
        for name, (topic, message_type) in TOPICS.items():
            rospy.Subscriber(topic, message_type, self.topic_callback(name), queue_size=50)

    def state_callback(self, message):
        with self.lock:
            self.state = message

    def topic_callback(self, name):
        def callback(message):
            with self.lock:
                self.latest[name] = pose_position(message)
                if self.active_phase is None:
                    return
                key = message_key(message)
                seen = self.phase_seen[self.active_phase][name]
                if key in seen:
                    return
                seen.add(key)
                self.phase_samples[self.active_phase][name].append(pose_position(message))
                self.phase_stamps[self.active_phase][name].append(message.header.stamp.to_sec())
        return callback

    def publish(self, target):
        self.setpoint.header.stamp = rospy.Time.now()
        self.setpoint.pose.position.x = target[0]
        self.setpoint.pose.position.y = target[1]
        self.setpoint.pose.position.z = target[2]
        self.publisher.publish(self.setpoint)

    def wait_for(self, predicate, target, description):
        # Gazebo can advance faster than wall time during startup.  This is a
        # connection/health timeout, so it must not expire before ROS TCPROS
        # subscriptions have a chance to establish.  Sensor and phase stamps
        # remain Gazebo simulation time.
        deadline = time.monotonic() + self.args.state_timeout_seconds
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            self.publish(target)
            with self.lock:
                if predicate(self.state):
                    return True
            self.rate.sleep()
        rospy.logerr("timeout waiting for %s", description)
        return False

    def run_phase(self, name, target, duration):
        with self.lock:
            self.active_phase = name
            self.phase_samples[name] = {topic: [] for topic in TOPICS}
            self.phase_stamps[name] = {topic: [] for topic in TOPICS}
            self.phase_seen[name] = {topic: set() for topic in TOPICS}
        deadline = rospy.Time.now() + rospy.Duration(duration)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            self.publish(target)
            self.rate.sleep()
        with self.lock:
            self.active_phase = None

    def phase_summary(self, name):
        samples = self.phase_samples[name]
        missing = [topic for topic, values in samples.items() if not values]
        if missing:
            raise RuntimeError("phase %s has no unique messages from: %s" %
                               (name, ", ".join(missing)))
        return {
            "sample_counts": {topic: len(values) for topic, values in samples.items()},
            "observed_message_rates_hz": {
                topic: observed_rate(self.phase_stamps[name][topic]) for topic in TOPICS
            },
            "medians_m": {topic: median(values) for topic, values in samples.items()},
        }

    def run(self):
        # Establish subscriptions and a current PX4-local reference before
        # sending setpoints. This is a state condition, not a fixed delay.
        deadline = time.monotonic() + self.args.state_timeout_seconds
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            with self.lock:
                base = self.latest.get("px4_local_enu")
            if base is not None:
                break
            self.rate.sleep()
        else:
            raise RuntimeError("no PX4 local-position sample before timeout")

        self.run_phase("baseline", base, self.args.warmup_seconds)
        rospy.wait_for_service("/mavros/set_mode", timeout=5.0)
        mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)(0, "OFFBOARD")
        if not mode.mode_sent:
            raise RuntimeError("PX4 rejected OFFBOARD mode request")
        if not self.wait_for(lambda state: state.mode == "OFFBOARD", base, "OFFBOARD state"):
            raise RuntimeError("OFFBOARD was not reached")

        rospy.wait_for_service("/mavros/cmd/arming", timeout=5.0)
        arm = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)(True)
        if not arm.success:
            raise RuntimeError("PX4 rejected normal arming request (result=%s)" % arm.result)
        if not self.wait_for(lambda state: state.armed, base, "armed state"):
            raise RuntimeError("arming acknowledgement did not reach MAVROS state")

        rise = (base[0], base[1], base[2] + self.args.rise_m)
        x_step = (base[0] + self.args.x_step_m, base[1], base[2] + self.args.rise_m)
        self.run_phase("rise", rise, self.args.rise_hold_seconds)
        self.run_phase("x_step", x_step, self.args.x_hold_seconds)
        self.run_phase("return", rise, self.args.return_hold_seconds)

        # AUTO.LAND is a normal PX4 mode request. No force disarm or safety
        # check suppression is used if it is unavailable.
        land = rospy.ServiceProxy("/mavros/set_mode", SetMode)(0, "AUTO.LAND")
        return {
            "base_px4_local_enu_m": [round(value, 4) for value in base],
            "targets_px4_local_enu_m": {
                "rise": [round(value, 4) for value in rise],
                "x_step": [round(value, 4) for value in x_step],
                "return": [round(value, 4) for value in rise],
            },
            "offboard_mode_sent": bool(mode.mode_sent),
            "arm_success": bool(arm.success),
            "arm_result": int(arm.result),
            "auto_land_mode_sent": bool(land.mode_sent),
            "phases": {name: self.phase_summary(name)
                       for name in ("baseline", "rise", "x_step", "return")},
            "frame_note": (
                "Gazebo truth is diagnostic only. FAST-LIO is the sole external "
                "localization input; compare displacement between phase medians."
            ),
        }


def main():
    args = parse_args()
    if min(args.warmup_seconds, args.rise_hold_seconds, args.x_hold_seconds,
           args.return_hold_seconds, args.state_timeout_seconds) <= 0:
        raise ValueError("all duration arguments must be positive")
    rospy.init_node("gazebo_px4_offboard_motion_validation")
    validation = MotionValidation(args)
    try:
        print(json.dumps(validation.run(), sort_keys=True))
    except Exception as error:
        rospy.logerr("motion validation failed: %s", error)
        raise


if __name__ == "__main__":
    main()
