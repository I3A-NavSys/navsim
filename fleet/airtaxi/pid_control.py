import numpy as np

from .pid_baseline import GRAVITY, INERTIA_DIAG, MASS, RotorAllocator, YawReference, wrap_to_pi


# Taylor series inverse factorials for trajectory evaluation
INV_FACTORIAL_3 = 1.0 / 6.0
INV_FACTORIAL_4 = 1.0 / 24.0
INV_FACTORIAL_5 = 1.0 / 120.0


class UAVControl:
    """
    Cascaded PID controller with the PX4 structure, adapted from the IsaacLab version:

        position (P) -> velocity (PI + feedforward) -> attitude (P) -> angular velocity (PI)

    It does not depend on the other controllers: it only needs pid_baseline.py.
    """

    def __init__(self, rigid_prim_view, uav_ids_to_physics_buffer: dict | None = None):
        self.rigid_prim_view = rigid_prim_view
        self.uav_ids_to_physics_buffer = uav_ids_to_physics_buffer
        self.amount_uavs = self.rigid_prim_view.count
        self.rigid_prim_uav_indices = np.arange(self.amount_uavs)

        # UAV telemetry and kinematics
        self.positions = None
        self.orientations = None
        self.eulers = None
        self.world_linear_vels = None
        self.world_angular_vels = None
        self.local_linear_vels = None
        self.local_angular_vels = None

        # Rotors
        self.w_max = 62.8319                            # rad/s
        self.rotors_vel = np.zeros((self.amount_uavs, 4), dtype=np.float32)
        self.rotor_rx = np.array([0.5, 0.5, -2.5, -2.5], dtype=np.float32)      # m, body frame
        self.rotor_ry = np.array([1.95, -1.95, 1.55, -1.55], dtype=np.float32)  # m, body frame

        # Aerodynamic parameters
        self.thrust_coeffs = np.array([4.6544, 4.6544, 0.9309, 0.9309], dtype=np.float32)
        self.drag_force_coeffs = -np.array([3.0625, 4.0000, 7.8400], dtype=np.float32)
        self.drag_moment_coeffs = np.array([5.9683, 5.9683, 1.4921, 1.4921], dtype=np.float32)
        self.friction_moment_coeffs = -np.array([37.4010, 25.8580, 20.2514], dtype=np.float32)

        self.forces_to_apply = np.zeros((self.amount_uavs, 3), dtype=np.float32)
        self.torques_to_apply = np.zeros((self.amount_uavs, 3), dtype=np.float32)

        # Rotor lag and wind (disturbances.py of the UAV Control Bridge). Without them, ideal rotors and still air
        self.disturbances = None

        # Position / velocity loops (world frame)
        # The position error is corrected in about 2 s. The original gains are
        # (1.0, 1.0, 1.5): they oscillate if INERTIA_DIAG matches the inertia of the simulated UAV
        self.kp_pos = np.array([0.5, 0.5, 0.5])         # (m/s) / m
        self.kp_vel = np.array([1.8, 1.8, 2.5])
        self.ki_vel = np.array([0.3, 0.3, 0.6])
        self.i_vel_max = 3.0                            # m/s^2 provided by the integrator
        self.max_tilt = 0.8                             # rad (46 deg). The original value is 0.5 (29 deg)
        self.a_ff_max = 12.0                            # m/s^2. The original value is 5

        # Attitude (P) / angular velocity (PI) loops (body frame)
        self.k_att = np.array([2.5, 2.5, 1.5])          # (rad/s) / rad
        self.rate_max = np.array([0.8, 0.8, 1.0])       # rad/s
        self.kp_rate = np.array([3.5, 3.5, 2.0])
        self.ki_rate = np.array([0.5, 0.5, 0.2])
        self.i_rate_max = 0.5                           # rad/s^2

        # Manual flight: a smooth reference goes from the current velocity to the joystick command.
        # Its acceleration grows slowly and fades out near the command, like in the linear controller.
        # Limits also keep the rotors away from saturation, where the attitude cannot be controlled
        self.manual_gain = 0.6                              # 1/s, higher = reaches the command sooner
        self.manual_accel_time = 0.5                        # s, higher = softer start and stop
        self.manual_attitude_lag = 0.3                      # s, time the UAV needs to tilt
        self.manual_accel_max = np.array([5.0, 2.5])        # m/s^2, horizontal and vertical
        self.manual_vel_error_max = np.array([2.0, 1.0])    # m/s, horizontal and vertical
        self.manual_vel = np.full((self.amount_uavs, 3), np.nan)    # nan until the first command
        self.manual_accel = np.zeros((self.amount_uavs, 3))

        self.i_vel = np.zeros((self.amount_uavs, 3))
        self.i_rate = np.zeros((self.amount_uavs, 3))

        self.allocate_rotors = RotorAllocator(
            self.thrust_coeffs, self.drag_moment_coeffs, self.rotor_rx, self.rotor_ry, self.w_max
        )
        self.yaw_reference = YawReference()

    # -----------------------
    # -- Control Functions --
    # -----------------------
    def imu(self):
        """
        Reads UAV state from the physics simulation view without unnecessary cloning.
        Queries transforms and combined velocities in single operations.
        """
        self.positions, self.orientations = self.rigid_prim_view.get_world_poses(clone=False)
        self.eulers = self.quaternion_to_euler(self.orientations)

        # Fetch both linear and angular velocities in a single physics view query
        velocities = self.rigid_prim_view.get_velocities(clone=False)
        self.world_linear_vels = velocities[:, :3]
        self.world_angular_vels = velocities[:, 3:6]

        self.local_linear_vels = self.global_to_local_velocity(
            self.world_linear_vels,
            self.orientations,
        )
        self.local_angular_vels = self.global_to_local_velocity(
            self.world_angular_vels,
            self.orientations,
        )

    def navigation(
        self,
        uav_physics_indices,
        current_time,
        fp_times,
        fp_positions,
        fp_velocities,
        fp_accelerations,
        fp_jerks,
        fp_snaps,
        fp_crackels,
        fp_headings,
    ):
        """
        Position loop (P): returns the world velocity setpoint, the acceleration feedforward and the yaw rate setpoint.

        This is the only place where the position error is corrected: target_vel is the one of the flight plan.
        """
        times, *derivatives, headings = self.extract_running_data(
            fp_times,
            fp_positions,
            fp_velocities,
            fp_accelerations,
            fp_jerks,
            fp_snaps,
            fp_crackels,
            fp_headings,
            self.get_running_idx(fp_times, current_time),
        )
        target_pos, target_vel = self.status_at_time(current_time, times, *derivatives)

        velocity_sp = target_vel + self.kp_pos * (target_pos - self.positions[uav_physics_indices])

        yaw = self.eulers[uav_physics_indices, 2]
        yaw_error = wrap_to_pi(self.yaw_reference(headings, target_vel, yaw) - yaw)

        return velocity_sp, self.reference_acceleration(current_time, times, *derivatives[2:]), self.k_att[2] * yaw_error

    def manual_navigation(self, uav_physics_indices, command, step_size: float):
        """Moves the manual reference towards the command. Returns its world velocity and the acceleration to ask for."""
        idx = uav_physics_indices
        velocity = self.world_linear_vels[idx]
        reference = np.where(np.isnan(self.manual_vel[idx]), velocity, self.manual_vel[idx])

        # The acceleration depends on the velocity left to reach the command, so it fades out at the end
        target_accel = self.limit_horizontal_vertical(self.manual_gain * (command - reference), self.manual_accel_max)
        jerk = (target_accel - self.manual_accel[idx]) / self.manual_accel_time
        accel = self.manual_accel[idx] + jerk * step_size

        # The reference never goes far from the real velocity, for example after a collision
        error = self.limit_horizontal_vertical(reference + accel * step_size - velocity, self.manual_vel_error_max)
        self.manual_vel[idx] = velocity + error
        self.manual_accel[idx] = accel

        # Ask for the tilt in advance, because the UAV needs time to tilt. The vertical axis needs no tilt
        lead = np.array([self.manual_attitude_lag, self.manual_attitude_lag, 0.0])
        return self.manual_vel[idx], accel + lead * jerk

    @staticmethod
    def limit_horizontal_vertical(vector: np.ndarray, limits: np.ndarray) -> np.ndarray:
        """Limits the horizontal norm and the vertical component of each vector (M, 3)."""
        norm = np.maximum(np.linalg.norm(vector[:, :2], axis=1, keepdims=True), 1e-6)
        return np.column_stack((
            vector[:, :2] * np.minimum(limits[0] / norm, 1.0),
            np.clip(vector[:, 2], -limits[1], limits[1]),
        ))

    def reference_acceleration(self, current_time, times, accel, jerk, snap, crackel):
        """
        Acceleration of the flight plan, limited to a_ff_max and zero before it starts.

        The original PID differentiates the reference velocity. The polynomial gives the same value
        and does not depend on the time advancing exactly one step between calls.
        """
        dt = (current_time - times)[:, np.newaxis]
        reference = accel + jerk * dt + 0.5 * snap * dt**2 + INV_FACTORIAL_3 * crackel * dt**3
        reference = np.where(dt < 0.0, 0.0, reference)
        norm = np.linalg.norm(reference, axis=1, keepdims=True)
        return reference * np.minimum(self.a_ff_max / np.maximum(norm, 1e-6), 1.0)

    def servo_control(self, uav_physics_indices, velocity_sp, acceleration_ff, yaw_rate_sp, step_size: float):
        """Velocity, attitude and angular velocity loops: sets the rotor speeds that track a world velocity."""
        if len(uav_physics_indices) == 0:
            return

        idx = uav_physics_indices
        roll, pitch, yaw = self.eulers[idx].T

        # Velocity (PI) -> desired acceleration (world), limited by the maximum tilt
        vel_error = velocity_sp - self.world_linear_vels[idx]
        self.i_vel[idx] = np.clip(
            self.i_vel[idx] + self.ki_vel * vel_error * step_size, -self.i_vel_max, self.i_vel_max
        )
        accel = self.kp_vel * vel_error + self.i_vel[idx] + acceleration_ff

        accel_xy_max = GRAVITY * np.tan(self.max_tilt)
        accel_xy_norm = np.linalg.norm(accel[:, :2], axis=1, keepdims=True)
        accel[:, :2] *= np.minimum(accel_xy_max / np.maximum(accel_xy_norm, 1e-6), 1.0)
        accel[:, 2] = np.maximum(accel[:, 2], -0.8 * GRAVITY)

        # Acceleration -> desired thrust direction, in axes aligned with the current yaw
        cos_yaw, sin_yaw = np.cos(yaw), np.sin(yaw)
        direction = np.column_stack((
            cos_yaw * accel[:, 0] + sin_yaw * accel[:, 1],
            -sin_yaw * accel[:, 0] + cos_yaw * accel[:, 1],
            GRAVITY + accel[:, 2],
        ))
        direction /= np.linalg.norm(direction, axis=1, keepdims=True)
        roll_des = np.arcsin(np.clip(-direction[:, 1], -1.0, 1.0))
        pitch_des = np.arctan2(direction[:, 0], direction[:, 2])

        # Thrust: desired force projected on the body Z axis
        force = MASS * (accel + np.array([0.0, 0.0, GRAVITY]))
        body_z = self.local_to_global_velocity(np.tile([0.0, 0.0, 1.0], (len(idx), 1)), self.orientations[idx])
        thrust = np.maximum(np.sum(force * body_z, axis=1), 0.0)

        # Attitude (P) -> angular velocity setpoint
        rate_sp = np.column_stack((
            self.k_att[0] * (roll_des - roll),
            self.k_att[1] * (pitch_des - pitch),
            yaw_rate_sp,
        ))
        rate_sp = np.clip(rate_sp, -self.rate_max, self.rate_max)

        # Angular velocity (PI) -> body torques
        rate_error = rate_sp - self.local_angular_vels[idx]
        self.i_rate[idx] = np.clip(
            self.i_rate[idx] + self.ki_rate * rate_error * step_size, -self.i_rate_max, self.i_rate_max
        )
        torques = INERTIA_DIAG * (self.kp_rate * rate_error + self.i_rate[idx])

        self.rotors_vel[idx] = self.allocate_rotors(thrust, torques)

    def compute_dynamics(self, uav_physics_indices):
        """
        Computes aerodynamic forces and moments using analytical torque derivation.
        Eliminates intermediate 3D tensor allocations and general cross products.
        """
        if len(uav_physics_indices) == 0:
            return

        active_rotors = self.rotors_vel[uav_physics_indices]
        local_wind = 0.0
        if self.disturbances is not None:
            active_rotors = self.disturbances.lag_rotors(uav_physics_indices, active_rotors)
            local_wind = self.global_to_local_velocity(
                self.disturbances.wind[np.newaxis, :], self.orientations[uav_physics_indices]
            )
        square_rotors_vel = active_rotors * active_rotors

        # Rotor thrusts along body Z-axis: shape (M, 4)
        thrust_z = self.thrust_coeffs * square_rotors_vel

        # Body aerodynamic drag forces with realistic velocity bounding to prevent quadratic feedback loop
        active_lin_vel = np.clip(self.local_linear_vels[uav_physics_indices], -25.0, 25.0)
        active_air_vel = active_lin_vel - local_wind
        fd = self.drag_force_coeffs * np.abs(active_air_vel) * active_air_vel

        # Rotor drag moments
        mdr_z = self.drag_moment_coeffs * square_rotors_vel
        mdr_torque_z = mdr_z[:, 1] - mdr_z[:, 0] - mdr_z[:, 3] + mdr_z[:, 2]

        # Body rotational friction moments with realistic angular velocity bounding
        active_ang_vel = np.clip(self.local_angular_vels[uav_physics_indices], -20.0, 20.0)
        md = self.friction_moment_coeffs * np.abs(active_ang_vel) * active_ang_vel

        # Total body-frame forces: fd + sum of rotor thrusts along Z
        self.forces_to_apply[uav_physics_indices, :2] = fd[:, :2]
        self.forces_to_apply[uav_physics_indices, 2] = fd[:, 2] + np.sum(thrust_z, axis=1)

        # Analytical body torques: r_i x [0, 0, T_i] = [r_iy * T_i, -r_ix * T_i, 0]
        torque_thrust_x = np.sum(thrust_z * self.rotor_ry, axis=1)
        torque_thrust_y = -np.sum(thrust_z * self.rotor_rx, axis=1)

        self.torques_to_apply[uav_physics_indices, 0] = torque_thrust_x + md[:, 0]
        self.torques_to_apply[uav_physics_indices, 1] = torque_thrust_y + md[:, 1]
        self.torques_to_apply[uav_physics_indices, 2] = mdr_torque_z + md[:, 2]

    def apply_dynamics(self, uav_to_update_idx):
        """Applies computed forces and torques directly to the simulation rigid body view."""
        if len(uav_to_update_idx) == 0:
            return

        self.rigid_prim_view.apply_forces_and_torques_at_pos(
            forces=self.forces_to_apply[uav_to_update_idx],
            torques=self.torques_to_apply[uav_to_update_idx],
            is_global=False,
            indices=self.rigid_prim_uav_indices[uav_to_update_idx],
        )

    def reset_dynamics(self, uav_to_update_idx):
        """Zeroes forces, torques and integrators for inactive UAVs."""
        mask = np.ones(self.amount_uavs, dtype=bool)
        mask[uav_to_update_idx] = False

        self.forces_to_apply[mask] = 0.0
        self.torques_to_apply[mask] = 0.0
        self.i_vel[mask] = 0.0
        self.i_rate[mask] = 0.0
        self.manual_vel[mask] = np.nan
        self.manual_accel[mask] = 0.0

    def update(self, uav_physics_indices, flightplans, current_time: float, step_size: float):
        """Executes full autonomous flight trajectory loop for the specified UAVs."""
        fp_times = self.adjust_2d_array_shape(flightplans[0])
        fp_vectors = [self.adjust_3d_array_shape(vectors) for vectors in flightplans[1:]]

        self.imu()

        setpoints = self.navigation(uav_physics_indices, current_time, fp_times, *fp_vectors)
        self.servo_control(uav_physics_indices, *setpoints, step_size)
        self.compute_dynamics(uav_physics_indices)
        self.apply_dynamics(uav_physics_indices)
        self.reset_dynamics(uav_physics_indices)

    def update_command(self, uav_physics_indices, cmd_local_linear_vel, cmd_yaw_rotation, step_size: float):
        """
        Executes manual teleoperation loop: there is no target position, so the position loop is not used.

        The commands are in horizontal axes aligned with the yaw. In the axes of the tilted body, moving
        forward would also ask for a descent, which the PID follows until it loses control.
        """
        self.imu()

        if len(uav_physics_indices) > 0:
            command = self.heading_to_global_velocity(cmd_local_linear_vel, self.eulers[uav_physics_indices, 2])
            setpoints = self.manual_navigation(uav_physics_indices, command, step_size)
            self.servo_control(uav_physics_indices, *setpoints, cmd_yaw_rotation, step_size)
            self.compute_dynamics(uav_physics_indices)
            self.apply_dynamics(uav_physics_indices)

        self.reset_dynamics(uav_physics_indices)

    # -------------------------
    # -- Auxiliary Functions --
    # -------------------------
    @staticmethod
    def _fast_cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
        """Fast 3D cross-product on 2D arrays avoiding np.cross overhead."""
        return np.column_stack((
            a[:, 1] * b[:, 2] - a[:, 2] * b[:, 1],
            a[:, 2] * b[:, 0] - a[:, 0] * b[:, 2],
            a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0],
        ))

    def rotate_vector_by_quaternion(self, vector: np.ndarray, quaternion: np.ndarray, conjugate: bool) -> np.ndarray:
        """Rotates 3D vector(s) using unit quaternion with Rodrigues' formulation."""
        is_1d_array = vector.ndim == 1
        if is_1d_array:
            vector = vector[np.newaxis, :]
        if quaternion.ndim == 1:
            quaternion = quaternion[np.newaxis, :]

        w = quaternion[:, 0:1]
        u = -quaternion[:, 1:4] if conjugate else quaternion[:, 1:4]

        t = 2.0 * self._fast_cross(u, vector)
        vector_rotated = vector + w * t + self._fast_cross(u, t)

        return vector_rotated[0] if is_1d_array else vector_rotated

    def local_to_global_velocity(self, vector: np.ndarray, quaternion: np.ndarray) -> np.ndarray:
        """Transforms body velocity vector to world frame."""
        return self.rotate_vector_by_quaternion(vector, quaternion, conjugate=False)

    def global_to_local_velocity(self, vector: np.ndarray, quaternion: np.ndarray) -> np.ndarray:
        """Transforms world velocity vector to body frame."""
        return self.rotate_vector_by_quaternion(vector, quaternion, conjugate=True)

    @staticmethod
    def heading_to_global_velocity(vector: np.ndarray, yaw: np.ndarray) -> np.ndarray:
        """Transforms velocities in horizontal axes aligned with the yaw to world frame."""
        cos_yaw, sin_yaw = np.cos(yaw), np.sin(yaw)
        return np.column_stack((
            cos_yaw * vector[:, 0] - sin_yaw * vector[:, 1],
            sin_yaw * vector[:, 0] + cos_yaw * vector[:, 1],
            vector[:, 2],
        ))

    def quaternion_to_euler(self, quaternion: np.ndarray) -> np.ndarray:
        """Converts quaternion [w, x, y, z] to Euler angles [roll, pitch, yaw] in-place."""
        is_1d_array = quaternion.ndim == 1
        if is_1d_array:
            quaternion = quaternion[np.newaxis, :]

        w = quaternion[:, 0]
        x = quaternion[:, 1]
        y = quaternion[:, 2]
        z = quaternion[:, 3]

        euler = np.empty((quaternion.shape[0], 3), dtype=quaternion.dtype)

        # Roll (X-axis)
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        euler[:, 0] = np.arctan2(sinr_cosp, cosr_cosp)

        # Pitch (Y-axis) with in-place clipping against numerical precision overflow
        sinp = 2.0 * (w * y - z * x)
        np.clip(sinp, -1.0, 1.0, out=sinp)
        euler[:, 1] = np.arcsin(sinp)

        # Yaw (Z-axis)
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        euler[:, 2] = np.arctan2(siny_cosp, cosy_cosp)

        return euler[0] if is_1d_array else euler

    def adjust_2d_array_shape(self, array: list[list[float]]) -> np.ndarray:
        """Pre-allocates and converts jagged 2D lists into a contiguous NumPy array padded with np.inf."""
        num_rows = len(array)
        max_length = max(len(row) for row in array)
        matrix = np.full((num_rows, max_length), np.inf, dtype=np.float32)

        for i, row in enumerate(array):
            matrix[i, : len(row)] = row

        return matrix

    def adjust_3d_array_shape(self, array: list[list[np.ndarray]]) -> np.ndarray:
        """Pre-allocates and converts jagged lists of coordinate vectors into a 3D NumPy array padded with np.inf."""
        num_rows = len(array)
        max_length = max(len(path) for path in array)
        num_dimensions = len(array[0][0])

        matrix = np.full((num_rows, max_length, num_dimensions), np.inf, dtype=np.float32)

        for i, path in enumerate(array):
            matrix[i, : len(path), :] = path

        return matrix

    def get_running_idx(self, array: np.ndarray, value: float) -> np.ndarray:
        """Vectorized lookup of active waypoint index across all flight paths."""
        indices = np.sum(array <= value, axis=1) - 1
        return np.clip(indices, 0, None)

    def extract_running_data(
        self,
        times: np.ndarray,
        positions: np.ndarray,
        velocities: np.ndarray,
        accelerations: np.ndarray,
        jerks: np.ndarray,
        snaps: np.ndarray,
        crackels: np.ndarray,
        headings: np.ndarray,
        target_indices: np.ndarray,
    ) -> list[np.ndarray]:
        """Extracts active trajectory setpoints using integer array indexing."""
        path_indices = np.arange(times.shape[0])

        return [
            times[path_indices, target_indices],
            positions[path_indices, target_indices],
            velocities[path_indices, target_indices],
            accelerations[path_indices, target_indices],
            jerks[path_indices, target_indices],
            snaps[path_indices, target_indices],
            crackels[path_indices, target_indices],
            headings[path_indices, target_indices],
        ]

    def status_at_time(
        self,
        current_time: float,
        running_times: np.ndarray,
        running_pos: np.ndarray,
        running_vel: np.ndarray,
        running_accel: np.ndarray,
        running_jerk: np.ndarray,
        running_snap: np.ndarray,
        running_crackel: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Computes current position and velocity along minimum-snap trajectory polynomials."""
        dt = np.clip(current_time - running_times, 0.0, None)[:, np.newaxis]

        dt_2 = dt * dt
        dt_3 = dt_2 * dt
        dt_4 = dt_3 * dt
        dt_5 = dt_4 * dt

        pos = (
            running_pos
            + running_vel * dt
            + 0.5 * running_accel * dt_2
            + INV_FACTORIAL_3 * running_jerk * dt_3
            + INV_FACTORIAL_4 * running_snap * dt_4
            + INV_FACTORIAL_5 * running_crackel * dt_5
        )

        vel = (
            running_vel
            + running_accel * dt
            + 0.5 * running_jerk * dt_2
            + INV_FACTORIAL_3 * running_snap * dt_3
            + INV_FACTORIAL_4 * running_crackel * dt_4
        )

        return pos, vel
