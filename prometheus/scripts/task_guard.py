#!/usr/bin/env python3

ALLOWED_TASK_KEYS = {
    "task_id",
    "route_id",
    "max_altitude",
    "max_speed",
    "approved",
}

ALLOWED_ROUTE_IDS = {
    "demo_route_v1",
}

GLOBAL_MAX_ALTITUDE = 1.5
FIXED_CONTROLLER_SPEED = 1.0

FENCE_X = 1.0
FENCE_Y = 1.0


def reject(reason):
    return {
        "accepted": False,
        "reason": reason,
    }


def validate_task(task, vehicle_state, routes):
    missing = ALLOWED_TASK_KEYS - set(task)
    if missing:
        return reject(f"missing task fields: {sorted(missing)}")

    extra = set(task) - ALLOWED_TASK_KEYS
    if extra:
        return reject(f"unsupported task fields: {sorted(extra)}")

    if not task["approved"]:
        return reject("operator approval missing")

    if not vehicle_state["connected"]:
        return reject("vehicle not connected")

    if not vehicle_state["odom_valid"]:
        return reject("localization invalid")

    if vehicle_state["failsafe"]:
        return reject("vehicle failsafe active")

    route_id = task["route_id"]

    if route_id not in ALLOWED_ROUTE_IDS:
        return reject(f"route not allowed: {route_id}")

    if route_id not in routes:
        return reject(f"route not defined: {route_id}")

    max_altitude = task["max_altitude"]

    if max_altitude > GLOBAL_MAX_ALTITUDE:
        return reject(
            f"requested max altitude {max_altitude} exceeds "
            f"allowed {GLOBAL_MAX_ALTITUDE}"
        )

    # This demo does not dynamically rewrite PX4/Prometheus speed parameters.
    # Therefore it only accepts the already-validated controller profile.
    if task["max_speed"] != FIXED_CONTROLLER_SPEED:
        return reject(
            f"unsupported max speed {task['max_speed']}; "
            f"validated profile is {FIXED_CONTROLLER_SPEED}"
        )

    route = routes[route_id]

    for label, dx, dy, dz in route:
        if abs(dx) > FENCE_X or abs(dy) > FENCE_Y:
            return reject(
                f"waypoint {label} outside horizontal fence"
            )

        if dz < 0.0:
            return reject(
                f"waypoint {label} has negative relative altitude"
            )

        if dz > max_altitude:
            return reject(
                f"waypoint {label} altitude {dz} exceeds "
                f"task maximum {max_altitude}"
            )

    return {
        "accepted": True,
        "reason": "task accepted",
        "task_id": task["task_id"],
        "route_id": route_id,
    }

if __name__ == "__main__":
    routes = {
        "demo_route_v1": [
            ("A",  0.80,  0.00, 1.00),
            ("B",  0.80,  0.80, 1.00),
            ("C",  0.00,  0.80, 1.30),
            ("D", -0.60,  0.40, 1.30),
            ("E", -0.60, -0.40, 1.00),
            ("F",  0.00,  0.00, 1.00),
        ]
    }

    healthy_state = {
        "connected": True,
        "odom_valid": True,
        "failsafe": False,
    }

    task = {
        "task_id": "task-001",
        "route_id": "demo_route_v1",
        "max_altitude": 1.3,
        "max_speed": 1.0,
        "approved": True,
    }

    print(validate_task(task, healthy_state, routes))
