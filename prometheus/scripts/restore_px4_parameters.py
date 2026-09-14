#!/usr/bin/env python3
"""Restore a PX4 baseline captured by ``px4_parameter_guard.py``.

Run this only against the existing simulation MAVROS graph, for example:
``python3 /opt/prometheus-deployment/scripts/restore_px4_parameters.py --snapshot /root/prometheus_ws/runtime_records/<snapshot>.json``.
"""

import argparse
import json
import sys

import rospy

from px4_parameter_guard import PX4ParameterGuard, ParameterGuardError


def main():
    parser = argparse.ArgumentParser(description="Restore a recorded PX4 parameter baseline")
    parser.add_argument("--snapshot", required=True, help="durable snapshot JSON produced before mission control")
    args = parser.parse_args()
    rospy.init_node("restore_px4_parameters", anonymous=True)
    guard = PX4ParameterGuard()
    try:
        result_path, result = guard.restore_snapshot(args.snapshot)
    except ParameterGuardError as exc:
        print("RESTORE_FAILED " + json.dumps({"snapshot": args.snapshot, "reason": str(exc)}), flush=True)
        return 2
    print("RESTORE_RESULT " + json.dumps({
        "snapshot": args.snapshot,
        "result": str(result_path),
        "verified": result["verified"],
    }, sort_keys=True), flush=True)
    return 0 if result["verified"] else 3


if __name__ == "__main__":
    sys.exit(main())
