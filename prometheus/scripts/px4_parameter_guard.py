#!/usr/bin/env python3
"""Project-owned PX4 parameter snapshot and restore support.

The guard deliberately uses the existing root MAVROS services.  It never
contains PX4 defaults: the exact MAVROS ``ParamValue`` representation returned
at snapshot time is what it later writes and verifies.
"""

import json
import os
from datetime import datetime, timezone
from pathlib import Path

import rospy
from mavros_msgs.msg import ParamValue
from mavros_msgs.srv import ParamGet, ParamSet


CONTROL_PARAMETERS = (
    "MPC_XY_VEL_MAX",
    "MPC_ACC_HOR",
    "MPC_VEL_MANUAL",
    "MC_YAWRATE_MAX",
)
EKF_REGRESSION_PARAMETERS = (
    "EKF2_EV_CTRL",
    "EKF2_GPS_CTRL",
    "EKF2_EVP_NOISE",
    "EKF2_EVA_NOISE",
)
SNAPSHOT_SCHEMA = "prometheus-px4-parameter-snapshot/v1"


class ParameterGuardError(RuntimeError):
    """A snapshot or restoration could not be completed and verified."""


def utc_timestamp():
    return datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")


def runtime_records_dir():
    """Return the durable writable runtime-records mount in either context."""
    override = os.environ.get("PX4_PARAMETER_RUNTIME_DIR")
    if override:
        return Path(override)
    local_workspace = Path(__file__).resolve().parents[1] / "workspace" / "runtime_records"
    # The deployment tree is mounted read-only in prometheus_dev, even though
    # its host-side workspace directory is visible below that mount.
    if local_workspace.parent.parent.exists() and os.access(str(local_workspace.parent.parent), os.W_OK):
        return local_workspace
    container_workspace = Path("/root/prometheus_ws/runtime_records")
    if container_workspace.parent.exists():
        return container_workspace
    raise ParameterGuardError(
        "no writable runtime_records directory; set PX4_PARAMETER_RUNTIME_DIR"
    )


def atomic_json_write(path, payload):
    """Persist a record before returning, including the directory entry."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    encoded = json.dumps(payload, indent=2, sort_keys=True) + "\n"
    with temporary.open("w", encoding="utf-8") as stream:
        stream.write(encoded)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(str(temporary), str(path))
    directory_fd = os.open(str(path.parent), os.O_DIRECTORY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)


def value_as_dict(value):
    return {"integer": int(value.integer), "real": float(value.real)}


def values_match(expected, observed):
    """Both MAVLink ParamValue fields are preserved and compared verbatim."""
    return (
        int(expected["integer"]) == int(observed["integer"])
        and float(expected["real"]) == float(observed["real"])
    )


class PX4ParameterGuard:
    """Read, persist, restore, and verify only the scoped control parameters."""

    def __init__(self, get_service="/mavros/param/get", set_service="/mavros/param/set"):
        self.get_service = get_service
        self.set_service = set_service
        self.param_get = rospy.ServiceProxy(get_service, ParamGet)
        self.param_set = rospy.ServiceProxy(set_service, ParamSet)

    def wait_for_read_service(self, timeout_s=5.0):
        try:
            rospy.wait_for_service(self.get_service, timeout=timeout_s)
        except Exception as exc:
            raise ParameterGuardError(
                "MAVROS ParamGet is unavailable; no parameter write was attempted: %s" % exc
            )

    def wait_for_restore_services(self, timeout_s=5.0):
        self.wait_for_read_service(timeout_s)
        try:
            rospy.wait_for_service(self.set_service, timeout=timeout_s)
        except Exception as exc:
            raise ParameterGuardError(
                "MAVROS ParamSet is unavailable; no parameter write was attempted: %s" % exc
            )

    def read_parameter(self, name):
        try:
            response = self.param_get(param_id=name)
        except Exception as exc:
            raise ParameterGuardError("ParamGet failed for %s: %s" % (name, exc))
        if not response.success:
            raise ParameterGuardError("PX4 rejected ParamGet for %s" % name)
        return value_as_dict(response.value)

    def read_parameters(self, names):
        self.wait_for_read_service()
        return {name: self.read_parameter(name) for name in names}

    def capture_snapshot(self, record_path=None):
        """Read every value then atomically record the baseline before control."""
        values = self.read_parameters(CONTROL_PARAMETERS + EKF_REGRESSION_PARAMETERS)
        if record_path is None:
            record_path = runtime_records_dir() / ("px4_parameter_snapshot_" + utc_timestamp() + ".json")
        record = {
            "schema": SNAPSHOT_SCHEMA,
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "control_parameters": {name: values[name] for name in CONTROL_PARAMETERS},
            "ekf_regression_parameters": {
                name: values[name] for name in EKF_REGRESSION_PARAMETERS
            },
            "restore_scope": list(CONTROL_PARAMETERS),
        }
        atomic_json_write(record_path, record)
        return Path(record_path), record

    @staticmethod
    def load_snapshot(path):
        path = Path(path)
        try:
            with path.open(encoding="utf-8") as stream:
                record = json.load(stream)
        except Exception as exc:
            raise ParameterGuardError("cannot read snapshot %s: %s" % (path, exc))
        if record.get("schema") != SNAPSHOT_SCHEMA:
            raise ParameterGuardError("unsupported snapshot schema in %s" % path)
        values = record.get("control_parameters", {})
        missing = [name for name in CONTROL_PARAMETERS if name not in values]
        if missing:
            raise ParameterGuardError("snapshot is missing control parameters: %s" % ", ".join(missing))
        for name in CONTROL_PARAMETERS:
            if set(values[name]) != {"integer", "real"}:
                raise ParameterGuardError("invalid ParamValue representation for %s" % name)
        return record

    def restore_snapshot(self, snapshot_path, result_path=None):
        """Restore all scoped values and read every one back.

        Availability and a full read pass are required before the first write,
        so an unavailable MAVROS/PX4 never receives a speculative ParamSet.
        """
        snapshot_path = Path(snapshot_path)
        snapshot = self.load_snapshot(snapshot_path)
        expected = snapshot["control_parameters"]
        self.wait_for_restore_services()
        before_restore = self.read_parameters(CONTROL_PARAMETERS)

        writes = {}
        for name in CONTROL_PARAMETERS:
            value = expected[name]
            try:
                response = self.param_set(
                    param_id=name,
                    value=ParamValue(integer=int(value["integer"]), real=float(value["real"])),
                )
                writes[name] = {
                    "success": bool(response.success),
                    "returned": value_as_dict(response.value),
                }
            except Exception as exc:
                writes[name] = {"success": False, "error": repr(exc)}

        readback = {}
        readback_error = None
        try:
            readback = self.read_parameters(CONTROL_PARAMETERS)
        except ParameterGuardError as exc:
            readback_error = str(exc)
        verified = (
            readback_error is None
            and all(writes.get(name, {}).get("success") for name in CONTROL_PARAMETERS)
            and all(values_match(expected[name], readback[name]) for name in CONTROL_PARAMETERS)
        )
        result = {
            "schema": "prometheus-px4-parameter-restore/v1",
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "snapshot_path": str(snapshot_path),
            "expected": expected,
            "before_restore": before_restore,
            "writes": writes,
            "readback": readback,
            "readback_error": readback_error,
            "verified": verified,
        }
        if result_path is None:
            result_path = runtime_records_dir() / ("px4_parameter_restore_" + utc_timestamp() + ".json")
        atomic_json_write(result_path, result)
        return Path(result_path), result
