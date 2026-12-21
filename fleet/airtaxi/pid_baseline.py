"""
Baseline of the PID controller: NumPy version of the baseline used in IsaacLab.

The rotor allocation and the constants are the ones of that baseline. What it reads from the
IsaacLab environment (mass, thrust scale and hover speed) is defined here. The yaw reference is
different on purpose: it follows the headings of the flight plan. The turn rate is limited in pid_control.py.
"""

import numpy as np


GRAVITY = 9.81

MASS = 2000.0                                           # kg, from fleet/airtaxi/model.usd
# Values of the IsaacLab baseline. The ones in fleet/airtaxi/model.usd are [1041.7, 3041.7, 3333.3]
INERTIA_DIAG = np.array([2080.01, 7590.91, 7417.58])    # kg m^2

THRUST_CLAMP_N = 14000.0    # maximum thrust per rotor
THRUST_SCALE = 0.5          # rotor speed range: hover speed * (1 +- THRUST_SCALE), as in ia_control.py


def wrap_to_pi(angle: np.ndarray) -> np.ndarray:
    return np.arctan2(np.sin(angle), np.cos(angle))


class RotorAllocator:
    """
    Converts thrust and body torques into rotor speeds.

    Thrust is allocated first, then roll/pitch and finally yaw, each one scaled to keep the rotors
    within their limits.
    """

    def __init__(self, thrust_coeffs, drag_moment_coeffs, rotor_rx, rotor_ry, w_max: float):
        # Same model as UAVControl.compute_dynamics: [T, tau_x, tau_y, tau_z] = A @ w^2
        yaw_signs = np.array([-1.0, 1.0, 1.0, -1.0])
        self.inverse = np.linalg.inv(np.array([
            thrust_coeffs,
            thrust_coeffs * rotor_ry,
            -thrust_coeffs * rotor_rx,
            drag_moment_coeffs * yaw_signs,
        ], dtype=np.float64))

        square_hover = MASS * GRAVITY * self.inverse[:, 0]
        self.square_min = square_hover * (1.0 - THRUST_SCALE)**2
        self.square_max = np.minimum(square_hover * (1.0 + THRUST_SCALE)**2, THRUST_CLAMP_N / thrust_coeffs)
        self.square_max = np.minimum(self.square_max, w_max**2)

    def __call__(self, thrust: np.ndarray, torques: np.ndarray) -> np.ndarray:
        """Returns the rotor speeds (M, 4) for a thrust (M,) and body torques (M, 3)."""
        square_vel = np.clip(thrust[:, np.newaxis] * self.inverse[:, 0], self.square_min, self.square_max)
        square_vel = self._add_within_limits(square_vel, torques[:, :2] @ self.inverse[:, 1:3].T)
        square_vel = self._add_within_limits(square_vel, torques[:, 2:3] * self.inverse[:, 3])
        return np.sqrt(np.clip(square_vel, self.square_min, self.square_max))

    def _add_within_limits(self, square_vel: np.ndarray, increment: np.ndarray) -> np.ndarray:
        """Adds the largest fraction of the increment that keeps the four rotors within their limits."""
        margin = np.where(increment > 0.0, self.square_max - square_vel, square_vel - self.square_min)
        fraction = np.min(margin / np.maximum(np.abs(increment), 1e-9), axis=1, keepdims=True)
        return square_vel + np.clip(fraction, 0.0, 1.0) * increment


class YawReference:
    """Desired yaw: waypoint heading, or direction of flight if it has none, or current yaw if hovering."""

    MIN_SPEED = 0.1     # m/s

    def __call__(self, headings: np.ndarray, target_vel: np.ndarray, yaw: np.ndarray) -> np.ndarray:
        has_heading = np.any(headings[:, :2] != 0.0, axis=1)
        direction = np.where(has_heading[:, np.newaxis], headings[:, :2], target_vel[:, :2])
        is_defined = has_heading | (np.linalg.norm(target_vel[:, :2], axis=1) > self.MIN_SPEED)
        return np.where(is_defined, np.arctan2(direction[:, 1], direction[:, 0]), yaw)
