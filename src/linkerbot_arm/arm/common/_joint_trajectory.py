"""Synchronized rest-to-rest position waypoints shared by CSP arms."""

import math

from linkerbot_arm.arm.common import _native_planning as native
from linkerbot_arm.arm.common._stream import WAYPOINT_INTERVAL, _JointSamples
from linkerbot_arm.exceptions import StateError


def plan_synchronized_joints(start, target, profiles, *, cancelled):
    """Interpolate validated positions under one scalar velocity profile."""
    try:
        path = native.joint_trajectory.synchronized(
            start, target, profiles, WAYPOINT_INTERVAL
        )
    except ValueError as error:
        raise StateError(str(error)) from error

    def samples():
        for i in range(len(path)):
            if cancelled():
                return
            yield path[i]

    return _JointSamples(samples(), len(path), start, target, path)


def plan_independent_joints(kinetix, start, goal, speeds, ramps, duration):
    """Stretch each P7 trapezoid independently to the common arrival time."""
    steps = max(1, math.ceil(duration / WAYPOINT_INTERVAL))
    try:
        path = native.joint_trajectory.independent(
            start, goal, speeds, ramps, WAYPOINT_INTERVAL
        )
    except ValueError as error:
        raise StateError(str(error)) from error
    # A custom planner may override the SDK's point duration.
    if len(path) == steps and math.isclose(duration, path.duration, rel_tol=1e-12):
        return _JointSamples(iter(path), steps, start, goal, path)

    profiles = [
        kinetix._trap_params(abs(g - s), v, a)
        for s, g, v, a in zip(start, goal, speeds, ramps)
    ]

    def points():
        for step in range(1, steps + 1):
            time = min(step * WAYPOINT_INTERVAL, duration)
            yield [
                end
                if duration == 0
                else begin
                + (end - begin)
                * kinetix._trap_s(
                    time * profile[3] / duration, *profile[:3], a, abs(end - begin)
                )
                for begin, end, a, profile in zip(start, goal, ramps, profiles)
            ]

    return _JointSamples(points(), steps, start, goal)
