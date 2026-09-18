#!/usr/bin/env python3
"""Bounded, state-gated Prometheus Version-1 simulation mission.

This is intentionally a project-owned ROS publisher rather than an upstream
tutorial. It uses only Prometheus command/setup interfaces, derives targets
from the fused MAVROS/PX4 local frame, and sends no PX4 parameter writes.
"""

import json
import math
import sys
import threading
import time

import rospy
from mavros_msgs.msg import State as MavrosState
from prometheus_msgs.msg import UAVCommand, UAVControlState, UAVSetup, UAVState
from std_msgs.msg import Bool

from px4_parameter_guard import PX4ParameterGuard, ParameterGuardError
from task_guard import validate_task


TAKEOFF_HEIGHT = 1.0
ROUTE_WAYPOINTS = [
    ("A", 0.80, 0.00, 1.00),
    ("B", 0.80, 0.80, 1.00),
    ("C", 0.00, 0.80, 1.30),
    ("D", -0.60, 0.40, 1.30),
    ("E", -0.60, -0.40, 1.00),
    ("F", 0.00, 0.00, 1.00)
]
ROUTES = {"demo_route_v1": ROUTE_WAYPOINTS}
TASK_REQUEST = {
    "task_id": "task-001",
    "route_id": "demo_route_v1",
    "max_altitude": 1.3,
    "max_speed": 1.0,
    "approved": True,
}
INTERRUPTION_WAYPOINT = "C"
POSITION_TOLERANCE = 0.18
VELOCITY_TOLERANCE = 0.25
STABLE_UNIQUE_SAMPLES = 10
class MissionFailure(RuntimeError):
    pass


class Version1Mission:
    def __init__(self):
        self.lock = threading.Lock()
        self.uav_state = None
        self.control_state = None
        self.mavros_state = None
        self.stop_control_state = None
        self.command_id = 0
        self.events = []
        self.command_pub = rospy.Publisher("/uav1/prometheus/command", UAVCommand, queue_size=10)
        self.setup_pub = rospy.Publisher("/uav1/prometheus/setup", UAVSetup, queue_size=10)
        rospy.Subscriber("/uav1/prometheus/state", UAVState, self._uav_state_cb, queue_size=20)
        rospy.Subscriber("/uav1/prometheus/control_state", UAVControlState, self._control_cb, queue_size=20)
        rospy.Subscriber("/mavros/state", MavrosState, self._mavros_cb, queue_size=20)
        rospy.Subscriber("/uav1/prometheus/stop_control_state", Bool, self._stop_cb, queue_size=20)
        self.parameter_guard = PX4ParameterGuard()
        self.parameter_snapshot_path = None
        self.parameter_snapshot = None
        self.parameter_restore_verified = False

    def _uav_state_cb(self, msg):
        with self.lock:
            self.uav_state = msg

    def _control_cb(self, msg):
        with self.lock:
            self.control_state = msg

    def _mavros_cb(self, msg):
        with self.lock:
            self.mavros_state = msg

    def _stop_cb(self, msg):
        with self.lock:
            self.stop_control_state = msg.data

    def snapshot(self):
        with self.lock:
            return self.uav_state, self.control_state, self.mavros_state, self.stop_control_state

    def event(self, name, **fields):
        record = {"event": name, "wall_monotonic": round(time.monotonic(), 3), **fields}
        self.events.append(record)
        print("MISSION_EVENT " + json.dumps(record, sort_keys=True), flush=True)

    @staticmethod
    def state_token(state):
        return (state.header.seq, state.header.stamp.secs, state.header.stamp.nsecs)

    @staticmethod
    def pos(state):
        return tuple(float(v) for v in state.position)

    @staticmethod
    def vel_norm(state):
        return math.sqrt(sum(float(v) * float(v) for v in state.velocity))

    @staticmethod
    def distance(a, b):
        return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))

    def wait_for(self, label, predicate, timeout_s, enforce_health=False):
        deadline = time.monotonic() + timeout_s
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            state, control, mavros, stop = self.snapshot()
            if state is not None and enforce_health:
                self.check_health(state, control, mavros)
            if predicate(state, control, mavros, stop):
                self.event("WAIT_OK", label=label, state=self.state_summary(state, control, mavros, stop))
                return state, control, mavros, stop
            rate.sleep()
        raise MissionFailure("timeout waiting for " + label)

    def check_health(self, state, control, mavros):
        if not state.connected:
            raise MissionFailure("Prometheus state lost PX4 connection")
        if not state.odom_valid:
            raise MissionFailure("Prometheus odom_valid became false")
        if control is None or control.failsafe:
            raise MissionFailure("Prometheus failsafe became true or control state vanished")
        if mavros is None or not mavros.connected:
            raise MissionFailure("MAVROS connection became unavailable")

    def state_summary(self, state, control, mavros, stop=None):
        if state is None:
            return {"available": False}
        return {
            "available": True,
            "armed": bool(state.armed),
            "location_source": int(state.location_source),
            "odom_valid": bool(state.odom_valid),
            "position": [round(v, 4) for v in self.pos(state)],
            "velocity_norm": round(self.vel_norm(state), 4),
            "prometheus_mode": state.mode,
            "control_state": None if control is None else int(control.control_state),
            "failsafe": None if control is None else bool(control.failsafe),
            "mavros_mode": None if mavros is None else mavros.mode,
            "mavros_connected": None if mavros is None else bool(mavros.connected),
            "stop_control_state": stop,
        }

    def publish_setup(self, cmd, *, arming=False, control_state=""):
        msg = UAVSetup()
        msg.header.stamp = rospy.Time.now()
        msg.cmd = cmd
        msg.arming = arming
        msg.control_state = control_state
        self.setup_pub.publish(msg)
        self.event("SETUP_PUBLISHED", cmd=int(cmd), arming=arming, control_state=control_state)

    def publish_command(self, agent_cmd, control_level=UAVCommand.DEFAULT_CONTROL,
                        move_mode=UAVCommand.XYZ_POS, position=None, yaw=0.0, label=""):
        self.command_id += 1
        msg = UAVCommand()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "ENU"
        msg.Agent_CMD = agent_cmd
        msg.Control_Level = control_level
        msg.Move_mode = move_mode
        if position is not None:
            msg.position_ref = list(position)
        msg.yaw_ref = yaw
        msg.Yaw_Rate_Mode = False
        msg.yaw_rate_ref = 0.0
        msg.Command_ID = self.command_id
        self.command_pub.publish(msg)
        self.event("COMMAND_PUBLISHED", label=label, command_id=self.command_id,
                   agent_cmd=int(agent_cmd), control_level=int(control_level),
                   move_mode=int(move_mode), position=None if position is None else [round(v, 4) for v in position])
        return self.command_id

    def parameter_diagnostic(self, label):
        try:
            values = self.parameter_guard.read_parameters(
                tuple(self.parameter_snapshot["control_parameters"].keys()) +
                tuple(self.parameter_snapshot["ekf_regression_parameters"].keys())
            )
        except ParameterGuardError as exc:
            values = {"query_error": str(exc)}
        self.event("PARAM_DIAGNOSTIC", label=label, values=values)
        return values

    def verify_ekf_regression(self):
        try:
            observed = self.parameter_guard.read_parameters(
                self.parameter_snapshot["ekf_regression_parameters"].keys()
            )
        except ParameterGuardError as exc:
            raise MissionFailure("could not read EKF regression parameters: %s" % exc)
        expected = self.parameter_snapshot["ekf_regression_parameters"]
        unchanged = observed == expected
        self.event("EKF_REGRESSION", expected=expected, observed=observed, unchanged=unchanged)
        if not unchanged:
            raise MissionFailure("EKF regression parameters changed during the mission")

    def capture_parameter_baseline(self):
        try:
            self.parameter_snapshot_path, self.parameter_snapshot = self.parameter_guard.capture_snapshot()
        except ParameterGuardError as exc:
            raise MissionFailure("PX4 baseline snapshot failed before mission control: %s" % exc)
        self.event(
            "PARAM_SNAPSHOT_PERSISTED",
            snapshot_path=str(self.parameter_snapshot_path),
            control_values=self.parameter_snapshot["control_parameters"],
            ekf_values=self.parameter_snapshot["ekf_regression_parameters"],
        )

    def restore_after_normal_completion(self):
        if self.parameter_snapshot_path is None:
            raise MissionFailure("no parameter snapshot exists for restoration")
        try:
            result_path, result = self.parameter_guard.restore_snapshot(self.parameter_snapshot_path)
        except ParameterGuardError as exc:
            raise MissionFailure(
                "PX4 parameter restore could not start; manual recovery required: %s" % exc
            )
        self.event(
            "PARAM_RESTORE_RESULT",
            snapshot_path=str(self.parameter_snapshot_path),
            result_path=str(result_path),
            verified=bool(result["verified"]),
            readback=result["readback"],
        )
        if not result["verified"]:
            raise MissionFailure(
                "PX4 parameter restore was not verified; run scripts/restore_px4_parameters.py "
                "with snapshot %s" % self.parameter_snapshot_path
            )
        self.parameter_restore_verified = True

    def settle(self, label, goal, timeout_s):
        deadline = time.monotonic() + timeout_s
        rate = rospy.Rate(20)
        stable = 0
        last_token = None
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            state, control, mavros, stop = self.snapshot()
            if state is None:
                rate.sleep()
                continue
            self.check_health(state, control, mavros)
            if control.control_state != UAVControlState.COMMAND_CONTROL or mavros.mode != "OFFBOARD":
                raise MissionFailure(label + " left COMMAND_CONTROL/OFFBOARD")
            token = self.state_token(state)
            if token != last_token:
                last_token = token
                error = self.distance(self.pos(state), goal)
                if error <= POSITION_TOLERANCE and self.vel_norm(state) <= VELOCITY_TOLERANCE:
                    stable += 1
                else:
                    stable = 0
                if stable >= STABLE_UNIQUE_SAMPLES:
                    self.event("SETTLED", label=label, goal=[round(v, 4) for v in goal],
                               reached=[round(v, 4) for v in self.pos(state)],
                               error=round(error, 4), unique_stable_samples=stable,
                               state=self.state_summary(state, control, mavros, stop))
                    return self.pos(state)
            rate.sleep()
        raise MissionFailure("timeout settling " + label)

    def wait_stop_state(self, desired, timeout_s):
        return self.wait_for("stop_control_state=%s" % desired,
                             lambda _s, _c, _m, stop: stop is desired, timeout_s, enforce_health=True)

    def interruption_test(self, target):
        state, control, mavros, stop = self.snapshot()
        self.check_health(state, control, mavros)
        hold = self.pos(state)
        self.publish_command(UAVCommand.Current_Pos_Hover, UAVCommand.ABSOLUTE_CONTROL,
                             position=hold, label="absolute_hover_interrupt")
        self.wait_stop_state(True, 5.0)
        self.publish_command(UAVCommand.Move, UAVCommand.DEFAULT_CONTROL, UAVCommand.XYZ_POS,
                             position=target, yaw=state.attitude[2], label="suppressed_lower_priority_move")
        deadline = time.monotonic() + 3.0
        max_displacement = 0.0
        rate = rospy.Rate(20)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            current, current_control, current_mavros, current_stop = self.snapshot()
            self.check_health(current, current_control, current_mavros)
            if current_control.control_state != UAVControlState.COMMAND_CONTROL or current_mavros.mode != "OFFBOARD":
                raise MissionFailure("interruption test left COMMAND_CONTROL/OFFBOARD")
            max_displacement = max(max_displacement, self.distance(self.pos(current), hold))
            if max_displacement > 0.15:
                raise MissionFailure("suppressed lower-priority command moved more than 0.15 m")
            rate.sleep()
        self.event("INTERRUPTION_HOLD", hold=[round(v, 4) for v in hold],
                   suppressed_target=[round(v, 4) for v in target],
                   max_displacement=round(max_displacement, 4), stop_control_state=True)
        self.publish_command(UAVCommand.Current_Pos_Hover, UAVCommand.EXIT_ABSOLUTE_CONTROL,
                             position=hold, label="exit_absolute_hover")
        self.wait_stop_state(False, 5.0)
        self.event("INTERRUPTION_EXIT", stop_control_state=False)

    def land(self):
        self.publish_command(UAVCommand.Land, label="land")
        deadline = time.monotonic() + 90.0
        rate = rospy.Rate(20)
        saw_land_control = False
        saw_auto_land = False
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            state, control, mavros, stop = self.snapshot()
            if state is None or control is None or mavros is None:
                rate.sleep()
                continue
            if not state.connected or not mavros.connected or not state.odom_valid:
                raise MissionFailure("localization/MAVROS unhealthy during landing")
            saw_land_control = saw_land_control or control.control_state == UAVControlState.LAND_CONTROL
            saw_auto_land = saw_auto_land or mavros.mode == "AUTO.LAND"
            if not state.armed and saw_land_control and saw_auto_land:
                self.event("LANDED_DISARMED", state=self.state_summary(state, control, mavros, stop),
                           saw_land_control=saw_land_control, saw_auto_land=saw_auto_land)
                return
            rate.sleep()
        raise MissionFailure("timeout waiting for normal landing/disarm")

    def safe_land_after_failure(self, reason):
        state, control, _mavros, _stop = self.snapshot()
        if state is not None and control is not None and state.armed and control.control_state == UAVControlState.COMMAND_CONTROL:
            self.event("FAILSAFE_RECOVERY_LAND", reason=reason)
            self.publish_command(UAVCommand.Land, label="failure_recovery_land")

    def run_with_arming(self):
        # Request arming at a bounded rate; PX4 remains responsible for all health checks.
        deadline = time.monotonic() + 35.0
        rate = rospy.Rate(10)
        next_request = 0.0
        while time.monotonic() < deadline and not rospy.is_shutdown():
            state, control, mavros, stop = self.snapshot()
            if state is not None and state.armed:
                self.event("ARMED", state=self.state_summary(state, control, mavros, stop))
                return
            if state is not None:
                self.check_health(state, control, mavros)
            if time.monotonic() >= next_request:
                self.publish_setup(UAVSetup.ARMING, arming=True)
                next_request = time.monotonic() + 0.5
            rate.sleep()
        raise MissionFailure("normal arming was not accepted")

    def execute(self):
        self.event("MISSION_START", takeoff_height=TAKEOFF_HEIGHT, waypoint_count=len(ROUTE_WAYPOINTS))
        state, control, mavros, stop = self.wait_for(
            "initial vehicle state",
            lambda s, c, m, _stop: s is not None and c is not None and m is not None and
            s.connected and not s.armed and s.location_source == UAVState.OPTICAL_FLOW and
            c.pos_controller == UAVControlState.PX4_ORIGIN and m.connected, 20.0
        )

        vehicle_state = {"connected": state.connected and mavros.connected,
                         "odom_valid": state.odom_valid, "failsafe": control.failsafe}
        validation = validate_task(TASK_REQUEST, vehicle_state, ROUTES)
        self.event("TASK_VALIDATION", task_id=TASK_REQUEST["task_id"], route_id=TASK_REQUEST["route_id"],
                   accepted=validation["accepted"], reason=validation["reason"])
        if not validation["accepted"]:
            raise MissionFailure(f"task rejected: {validation['reason']}")

        origin = self.pos(state)
        self.event("ORIGIN_CAPTURED", origin=[round(v, 4) for v in origin],
                   state=self.state_summary(state, control, mavros, stop))
        # This must precede arming and COMMAND_CONTROL so it is the actual
        # pre-Prometheus-control PX4 baseline, not a set of assumed defaults.
        self.capture_parameter_baseline()
        self.run_with_arming()

        # Origin is intentionally the pre-command MAVROS/PX4 local pose, not FAST-LIO camera_init.
        deadline = time.monotonic() + 35.0
        rate = rospy.Rate(10)
        next_request = 0.0
        while time.monotonic() < deadline and not rospy.is_shutdown():
            state, control, mavros, stop = self.snapshot()
            self.check_health(state, control, mavros)
            if control.control_state == UAVControlState.COMMAND_CONTROL and mavros.mode == "OFFBOARD":
                self.event("COMMAND_CONTROL_ENTERED", state=self.state_summary(state, control, mavros, stop))
                break
            if time.monotonic() >= next_request:
                self.publish_setup(UAVSetup.SET_CONTROL_MODE, control_state="COMMAND_CONTROL")
                next_request = time.monotonic() + 0.5
            rate.sleep()
        else:
            raise MissionFailure("COMMAND_CONTROL/OFFBOARD was not reached")

        self.parameter_diagnostic("during_command_control_entry")
        takeoff_goal = (origin[0], origin[1], origin[2] + TAKEOFF_HEIGHT)
        self.publish_command(UAVCommand.Init_Pos_Hover, position=takeoff_goal, label="takeoff")
        self.settle("takeoff", takeoff_goal, 50.0)

        route = ROUTES[TASK_REQUEST["route_id"]]

        for label, dx, dy, dz in route:
            goal = (origin[0] + dx, origin[1] + dy, origin[2] + dz)
            point_label = f"point_{label.lower()}"

            if label == INTERRUPTION_WAYPOINT:
                self.interruption_test(goal)

            self.publish_command(UAVCommand.Move, position=goal, yaw=0.0, label=point_label)
            self.settle(point_label, goal, 40.0)

        self.land()
        self.event("MISSION_LANDED_DISARMED")


def main():
    rospy.init_node("prometheus_version1_mission", anonymous=False)
    mission = Version1Mission()
    try:
        mission.execute()
        mission.restore_after_normal_completion()
        mission.parameter_diagnostic("after_verified_restore")
        mission.verify_ekf_regression()
        mission.event("MISSION_COMPLETE")
    except MissionFailure as exc:
        mission.event("MISSION_BLOCKED", reason=str(exc))
        mission.safe_land_after_failure(str(exc))
        if mission.parameter_snapshot_path is not None and not mission.parameter_restore_verified:
            mission.event(
                "RESTORE_REQUIRED",
                snapshot_path=str(mission.parameter_snapshot_path),
                command="python3 /opt/prometheus-deployment/scripts/restore_px4_parameters.py --snapshot %s"
                % mission.parameter_snapshot_path,
            )
        sys.exit(1)
    except KeyboardInterrupt:
        mission.event("MISSION_INTERRUPTED")
        if mission.parameter_snapshot_path is not None and not mission.parameter_restore_verified:
            mission.event(
                "RESTORE_REQUIRED",
                snapshot_path=str(mission.parameter_snapshot_path),
                command="python3 /opt/prometheus-deployment/scripts/restore_px4_parameters.py --snapshot %s"
                % mission.parameter_snapshot_path,
            )
        sys.exit(130)
    except Exception as exc:
        mission.event("MISSION_EXCEPTION", reason=repr(exc))
        mission.safe_land_after_failure(repr(exc))
        if mission.parameter_snapshot_path is not None and not mission.parameter_restore_verified:
            mission.event(
                "RESTORE_REQUIRED",
                snapshot_path=str(mission.parameter_snapshot_path),
                command="python3 /opt/prometheus-deployment/scripts/restore_px4_parameters.py --snapshot %s"
                % mission.parameter_snapshot_path,
            )
        raise


if __name__ == "__main__":
    main()
