import carb
import numpy as np


class PoseRecovery:
    """
    Returns the UAVs to a safe pose, whichever controller flies them: when their player asks for it
    and when their coordinates diverge. It keeps the last stable poses of each UAV.
    """

    def __init__(self, rigid_prim_view, uav_control):
        self.rigid_prim_view = rigid_prim_view
        self.uav_control = uav_control
        self.amount_uavs = self.rigid_prim_view.count

        # Cache initial spawn poses to enable fallback reset
        init_positions, init_orientations = self.rigid_prim_view.get_world_poses(clone=True)
        self.initial_positions = np.array(init_positions, dtype=np.float32, copy=True)
        self.initial_orientations = np.array(init_orientations, dtype=np.float32, copy=True)

        # Ring buffer tracking safe flight poses (~1.0s history at 60 Hz) prior to physics destabilization
        self.healthy_buffer_size = 60
        self.healthy_positions = np.zeros((self.amount_uavs, self.healthy_buffer_size, 3), dtype=np.float32)
        self.healthy_orientations = np.zeros((self.amount_uavs, self.healthy_buffer_size, 4), dtype=np.float32)
        self.healthy_buffer_count = np.full(self.amount_uavs, self.healthy_buffer_size, dtype=np.int32)
        self.healthy_buffer_idx = np.zeros(self.amount_uavs, dtype=np.int32)
        self.is_destabilized = np.zeros(self.amount_uavs, dtype=bool)
        self.healthy_recovery_frames = np.zeros(self.amount_uavs, dtype=np.int32)
        self.prev_world_linear_vels = np.zeros((self.amount_uavs, 3), dtype=np.float32)

        # Prime the buffer with initial spawn poses
        for uav_idx in range(self.amount_uavs):
            self.healthy_positions[uav_idx, :] = self.initial_positions[uav_idx]
            self.healthy_orientations[uav_idx, :] = self.initial_orientations[uav_idx]

    def update(self):
        """Recovers the UAVs that diverged and records the current poses. Called once per physics step, before the controller."""
        self.positions, self.orientations = self.rigid_prim_view.get_world_poses(clone=False)

        # Telemetry watchdog: detect coordinate divergence before reaching RTX BVH limits (2^40)
        invalid_mask = np.isnan(self.positions).any(axis=1) | np.isinf(self.positions).any(axis=1)
        oob_mask = (
            (np.abs(self.positions[:, 0]) > 20000.0)
            | (np.abs(self.positions[:, 1]) > 20000.0)
            | (self.positions[:, 2] > 10000.0)
            | (self.positions[:, 2] < -500.0)
        )
        rogue_indices = np.where(invalid_mask | oob_mask)[0]
        if len(rogue_indices) > 0:
            carb.log_warn(
                f"[PoseRecovery] Watchdog intercepted divergent UAV coordinates for indices: {rogue_indices.tolist()}. "
                "Executing emergency reset to last stable pose before physics divergence."
            )
            self.reset_pose(rogue_indices.tolist())
            self.positions, self.orientations = self.rigid_prim_view.get_world_poses(clone=False)

        velocities = self.rigid_prim_view.get_velocities(clone=False)
        self.world_linear_vels = velocities[:, :3]
        self.world_angular_vels = velocities[:, 3:6]

        self._update_healthy_pose_buffer()

    def _update_healthy_pose_buffer(self):
        """Records valid, stable flight poses into ring buffers to enable pre-divergence resets."""
        lin_speeds = np.linalg.norm(self.world_linear_vels, axis=1)
        ang_speeds = np.linalg.norm(self.world_angular_vels, axis=1)

        # Body-up alignment in world coordinates: 1.0 - 2.0 * (qx^2 + qy^2)
        up_alignments = 1.0 - 2.0 * (self.orientations[:, 1] ** 2 + self.orientations[:, 2] ** 2)

        # Velocity change magnitude between steps to detect sudden collision impact impulses
        delta_v_mags = np.linalg.norm(self.world_linear_vels - self.prev_world_linear_vels, axis=1)
        self.prev_world_linear_vels[:] = self.world_linear_vels

        for i in range(self.amount_uavs):
            is_physically_wild = (
                lin_speeds[i] > 20.0
                or ang_speeds[i] > 12.0
                or up_alignments[i] < 0.2
                or delta_v_mags[i] > 3.0
                or np.isnan(lin_speeds[i])
                or np.isinf(lin_speeds[i])
            )

            if is_physically_wild:
                # Freeze buffer immediately upon impact/anomaly to preserve the pre-crash flight state
                self.is_destabilized[i] = True
                self.healthy_recovery_frames[i] = 0
            elif self.is_destabilized[i]:
                # Require 1 second (60 consecutive frames) of steady, upright flight to confirm recovery
                if lin_speeds[i] < 15.0 and ang_speeds[i] < 5.0 and up_alignments[i] > 0.7 and delta_v_mags[i] < 1.0:
                    self.healthy_recovery_frames[i] += 1
                    if self.healthy_recovery_frames[i] >= 60:
                        self.is_destabilized[i] = False
                        self.healthy_recovery_frames[i] = 0
                else:
                    self.healthy_recovery_frames[i] = 0

            # Only record safe poses while flight physics is well-behaved
            if not self.is_destabilized[i]:
                slot = self.healthy_buffer_idx[i]
                self.healthy_positions[i, slot] = self.positions[i]
                self.healthy_orientations[i, slot] = self.orientations[i]
                self.healthy_buffer_idx[i] = (slot + 1) % self.healthy_buffer_size
                if self.healthy_buffer_count[i] < self.healthy_buffer_size:
                    self.healthy_buffer_count[i] += 1

    def reset_pose(self, uav_indices: list[int] | None = None):
        """
        Resets pose, velocity, dynamic states, and forces for the requested UAVs back to
        the position and heading they had before physics destabilized / diverged.
        """
        if uav_indices is None:
            uav_indices = list(range(self.amount_uavs))

        uav_amount = len(uav_indices)
        if uav_amount == 0:
            return

        # Zero the forces and integrators that the controller keeps for these UAVs
        others = np.setdiff1d(np.arange(self.amount_uavs), uav_indices)
        self.uav_control.reset_dynamics(others)

        reset_positions = np.zeros((uav_amount, 3), dtype=np.float32)
        reset_orientations = np.zeros((uav_amount, 4), dtype=np.float32)

        for out_idx, uav_idx in enumerate(uav_indices):
            count = self.healthy_buffer_count[uav_idx]
            if count > 0:
                # Select a pose from ~0.5s prior to destabilization to guarantee free-air obstacle clearance
                offset = min(self.healthy_buffer_size // 2, count - 1)
                safe_slot = (self.healthy_buffer_idx[uav_idx] - 1 - offset) % self.healthy_buffer_size
                target_pos = self.healthy_positions[uav_idx, safe_slot].copy()
                target_rot = self.healthy_orientations[uav_idx, safe_slot].copy()
            else:
                target_pos = self.initial_positions[uav_idx].copy()
                target_rot = self.initial_orientations[uav_idx].copy()

            # Ensure minimum elevation clearance above spawn ground level
            min_safe_z = self.initial_positions[uav_idx, 2] + 0.05
            if target_pos[2] < min_safe_z:
                target_pos[2] = min_safe_z

            # Extract yaw while leveling roll and pitch to 0 for an upright, level hover recovery
            w, x, y, z = target_rot
            yaw = np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
            half_yaw = yaw * 0.5
            level_rot = np.array([np.cos(half_yaw), 0.0, 0.0, np.sin(half_yaw)], dtype=np.float32)

            reset_positions[out_idx] = target_pos
            reset_orientations[out_idx] = level_rot

            # Clear destabilization state and re-prime history with the clean recovery state
            self.is_destabilized[uav_idx] = False
            self.healthy_recovery_frames[uav_idx] = 0
            self.healthy_positions[uav_idx, :] = target_pos
            self.healthy_orientations[uav_idx, :] = level_rot
            self.healthy_buffer_count[uav_idx] = self.healthy_buffer_size
            self.healthy_buffer_idx[uav_idx] = 0
            self.prev_world_linear_vels[uav_idx] = 0.0

        new_velocities = np.zeros((uav_amount, 6), dtype=np.float32)

        carb.log_info(
            f"[PoseRecovery] Resetting UAV pose for indices {uav_indices} "
            f"to pre-destabilization position: {reset_positions.tolist()}"
        )

        self.rigid_prim_view.set_world_poses(
            positions=reset_positions,
            orientations=reset_orientations,
            indices=uav_indices,
            usd=False,
        )

        self.rigid_prim_view.set_velocities(
            velocities=new_velocities,
            indices=uav_indices,
        )
