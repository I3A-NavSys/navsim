"""
Standard routes as FlightPlan objects: circle, lemniscate (figure of eight) and Lissajous 3:2.

The curves and the initial ramp are the ones of ReferenceGenerator, used to train in IsaacLab. There,
amplitude, speed, phase and height are random; here they are parameters. Its acceleration limit (1.5 m/s^2) is
not applied, so that the routes can be flown faster.
Take-off, final ramp and landing are added so that the UAV can fly the whole plan from the ground.
"""

import numpy as np

from flight_plan.flight_plan import FlightPlan
from flight_plan.waypoint import Waypoint


# {route: (label, speed factor)}. The factor is the maximum speed of the curve, relative to amp * w
ROUTES = {
    "circle": ("Círculo", 1.0),
    "lemniscate": ("Lemniscata (ocho)", 1.5),
    "lissajous": ("Lissajous 3:2", 3.61),
}

DEFAULT_SPEED = 6.0     # m/s
# Speeds offered in the window. With the default amplitude, the fastest ones need up to 46 deg of tilt
ROUTE_SPEEDS = (6.0, 9.0, 12.0, 14.0, 16.0, 18.0, 20.0)


def route_curve(route: str, amp: float, amp_z: float, p: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Returns the point of the curve at phase p, and its first and second derivatives with respect to p."""
    sin, cos = np.sin, np.cos

    if route == "circle":
        xy = [cos(p), sin(p)], [-sin(p), cos(p)], [-cos(p), -sin(p)]
    elif route == "lemniscate":
        xy = [sin(p), 0.5 * sin(2 * p)], [cos(p), cos(2 * p)], [-sin(p), -2 * sin(2 * p)]
    elif route == "lissajous":
        xy = [sin(3 * p), sin(2 * p)], [3 * cos(3 * p), 2 * cos(2 * p)], [-9 * sin(3 * p), -4 * sin(2 * p)]
    else:
        raise ValueError(f"Unknown route: {route}")

    z = sin(0.5 * p), 0.5 * cos(0.5 * p), -0.25 * sin(0.5 * p)
    return tuple(np.array([amp * x, amp * y, amp_z * dz]) for (x, y), dz in zip(xy, z))


def connect_waypoints(fp: FlightPlan):
    """
    Connects the waypoints with quintic polynomials that match position, velocity and acceleration.

    FlightPlan.connect_waypoints() cannot be used because it assumes zero acceleration at the start of each segment.
    """
    for wp1, wp2 in zip(fp.waypoints, fp.waypoints[1:]):
        if np.array_equal(wp1.pos, wp2.pos):
            continue    # Hover: all the derivatives are already zero

        t = wp2.t - wp1.t
        wp1.jerk, wp1.snap, wp1.crakle = np.linalg.solve(
            [
                [t**3 / 6, t**4 / 24, t**5 / 120],
                [t**2 / 2, t**3 / 6, t**4 / 24],
                [t, t**2 / 2, t**3 / 6],
            ],
            [
                wp2.pos - wp1.pos - wp1.vel * t - wp1.acel * t**2 / 2,
                wp2.vel - wp1.vel - wp1.acel * t,
                wp2.acel - wp1.acel,
            ],
        )


def create_route_flightplan(
    route: str,
    start_pos,
    amp: float = 40.0,
    speed: float = DEFAULT_SPEED,
    amp_z: float = 2.0,
    phase: float = 0.0,
    laps: int = 1,
    height: float = 30.0,
    climb_speed: float = 3.0,
    ramp_time: float | None = None,
    hover_time: float = 2.0,
    waypoint_step: float = 2.0,
) -> FlightPlan:
    """
    Creates a flight plan that takes off, flies a route and lands at the starting point.

    Args:
        route: Key of ROUTES.
        start_pos: Position of the UAV on the ground [x, y, z]. The route starts right above it.
        amp: Horizontal amplitude of the curve [m].
        speed: Maximum horizontal speed [m/s].
        amp_z: Amplitude of the height oscillation [m].
        phase: Point of the curve where the route starts [rad].
        laps: Number of laps. The height only closes on itself with phase 0 or an even number of laps.
        height: Height of the start of the route [m].
        climb_speed: Maximum vertical speed of take-off and landing [m/s].
        ramp_time: Time to reach the route speed, and to stop at the end [s]. By default, 5 s or more if it is fast.
        hover_time: Hover before and after the route [s].
        waypoint_step: Maximum time between waypoints of the route [s].
    """
    w = speed / (ROUTES[route][1] * amp)

    ground = np.array(start_pos, dtype=float)
    origin = np.array([ground[0], ground[1], height])
    curve_start = route_curve(route, amp, amp_z, phase)[0]
    # A quintic between two hovers reaches 1.875 times its average speed
    climb_time = 1.875 * abs(height - ground[2]) / climb_speed

    # The phase speed goes 0 -> w -> 0 with linear ramps, and advances exactly the requested laps
    cruise_end = 2.0 * np.pi * laps / w
    if ramp_time is None:
        ramp_time = min(max(5.0, speed / 1.5), cruise_end)
    duration = cruise_end + ramp_time
    if cruise_end < ramp_time:
        raise ValueError("The route is too short for its ramp_time")

    fp = FlightPlan()

    def add(time, pos, vel=(0.0, 0.0, 0.0), acel=(0.0, 0.0, 0.0)):
        fp.set_waypoint(wp=Waypoint(t=float(time), pos=pos, vel=vel, acel=acel))

    # Take-off
    add(0.0, ground)
    add(climb_time, origin)

    # Route
    route_start = climb_time + hover_time
    times = np.concatenate([
        np.linspace(start, end, int(np.ceil((end - start) / waypoint_step)) + 1)[:-1]
        for start, end in ((0.0, ramp_time), (ramp_time, cruise_end), (cruise_end, duration))
        if end > start
    ])
    for t in times:
        if t < ramp_time:
            p, rate, rate_dot = w * t**2 / (2.0 * ramp_time), w * t / ramp_time, w / ramp_time
        elif t < cruise_end:
            p, rate, rate_dot = w * (t - ramp_time / 2.0), w, 0.0
        else:
            left = duration - t
            p, rate, rate_dot = w * (cruise_end - left**2 / (2.0 * ramp_time)), w * left / ramp_time, -w / ramp_time

        point, d_point, dd_point = route_curve(route, amp, amp_z, phase + p)
        add(
            route_start + t,
            origin + point - curve_start,
            d_point * rate,
            dd_point * rate**2 + d_point * rate_dot,
        )

    route_end = route_start + duration
    end_pos = origin + route_curve(route, amp, amp_z, phase + 2.0 * np.pi * laps)[0] - curve_start
    add(route_end, end_pos)

    # Landing
    add(route_end + hover_time, end_pos)
    add(route_end + hover_time + climb_time, ground)

    connect_waypoints(fp)
    return fp
