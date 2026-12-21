"""
Disturbances of the simulated UAVs: rotor lag and wind.

NumPy version of ActuatorLag and OUWind, used to train in IsaacLab. The controllers do not know
about them: they only change the forces and torques that act on the UAV.
"""

import numpy as np


# Values offered in the window
ROTOR_LAGS = (0.0, 0.05, 0.1, 0.2, 0.3)         # s
WIND_SPEEDS = (0.0, 4.0, 8.0, 12.0, 16.0)       # m/s
GUST_STDS = (0.0, 1.0, 2.0, 4.0, 6.0)           # m/s


class Disturbances:
    """
    Rotor lag of each UAV and wind of the scene, which is the same for all the UAVs.

    Rotor lag: first order filter of the rotor speeds. rotor_lag is its time constant, not a pure delay.
    Wind: constant horizontal wind plus Ornstein-Uhlenbeck gusts in the three axes, in the world frame.
    The gusts only depend on the seed, so they are the same on every Play.
    """

    def __init__(
        self,
        amount_uavs: int,
        rotor_lag: float = 0.0,         # s
        wind_speed: float = 0.0,        # m/s
        wind_direction: float = 0.0,    # deg, where the wind blows to: 0 is +X and 90 is +Y
        gust_std: float = 0.0,          # m/s
        gust_time: float = 3.0,         # s, time scale of the gusts
        seed: int = 0,
    ):
        self.rotor_lag = rotor_lag
        self.gust_std = gust_std
        self.gust_time = gust_time
        self.random = np.random.default_rng(seed)

        angle = np.radians(wind_direction)
        self.mean_wind = wind_speed * np.array([np.cos(angle), np.sin(angle), 0.0])
        self.gust = np.zeros(3)
        self.wind = self.mean_wind.copy()

        self.lag_factor = 0.0
        self.rotors_vel = np.full((amount_uavs, 4), np.nan)     # nan until the first command

    def step(self, step_size: float):
        """Advances the wind. Called once per physics step, before the controllers."""
        self.lag_factor = np.exp(-step_size / self.rotor_lag) if self.rotor_lag > 0.0 else 0.0

        if self.gust_std > 0.0:
            k = step_size / self.gust_time
            self.gust += -self.gust * k + self.gust_std * np.sqrt(2.0 * k) * self.random.standard_normal(3)
        self.wind = self.mean_wind + self.gust

    def lag_rotors(self, uav_physics_indices, commanded_vel: np.ndarray) -> np.ndarray:
        """Returns the actual rotor speeds (M, 4). The first command is reached instantly."""
        previous = self.rotors_vel[uav_physics_indices]
        previous = np.where(np.isnan(previous), commanded_vel, previous)
        actual = self.lag_factor * previous + (1.0 - self.lag_factor) * commanded_vel
        self.rotors_vel[uav_physics_indices] = actual
        return actual
