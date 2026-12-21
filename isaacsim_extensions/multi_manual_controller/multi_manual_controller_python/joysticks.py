import warnings
import numpy as np
import logging
import carb

# Suppress setuptools/pkg_resources deprecation warning from pygame internals
warnings.filterwarnings("ignore", message=".*pkg_resources is deprecated.*")

try:
    import pygame
except ImportError:
    pygame = None


# Default deadband threshold to ignore stick drift (adjustable at runtime via set_deadband)
DEFAULT_JOYSTICK_DEADBAND = 0.10
# Upper bound keeps the rescale factor 1 / (1 - deadband) finite
MAX_JOYSTICK_DEADBAND = 0.9
# Button labelled "4" on the joystick (pygame counts from 0)
CAMERA_BUTTON = 3
# 4 axes + boost, reset and camera buttons
NUM_INPUTS = 7


def _apply_deadband(value: float, deadband: float, scale: float) -> float:
    """Zeroes values inside the deadband and rescales the rest to the full [-1, 1] range without a jump."""
    if value >= deadband:
        return (value - deadband) * scale
    if value <= -deadband:
        return (value + deadband) * scale
    return 0.0


class Joysticks:
    """
    Manages physical joysticks using pygame with low-overhead event handling and polling.

    The position of a joystick in the lists is its player number. When a joystick is disconnected
    its position is left empty (None), so the other players keep theirs, and the next joystick
    to be connected takes it.
    """

    def __init__(self):
        self.joysticks_inputs: dict[int, np.ndarray] = {}
        self.joysticks: list = []
        self.joysticks_ids: list[int | None] = []
        self.logger = logging.getLogger("A_joy")
        self.initialized = False
        self.set_deadband(DEFAULT_JOYSTICK_DEADBAND)

    def set_deadband(self, deadband: float):
        """Sets the axis deadband (clamped to [0, MAX_JOYSTICK_DEADBAND]) and caches its rescale factor."""
        self.deadband = min(max(float(deadband), 0.0), MAX_JOYSTICK_DEADBAND)
        self.deadband_scale = 1.0 / (1.0 - self.deadband)

    def start(self):
        """Initializes pygame joystick subsystem and enumerates already connected devices."""
        if pygame is None:
            carb.log_error("[Joysticks] pygame module is not installed or available.")
            return

        if not self.initialized:
            self.initialized = True
            pygame.init()
            pygame.joystick.init()
            self._enumerate_existing_joysticks()

    def _enumerate_existing_joysticks(self):
        """Enumerate any joystick hardware already connected when the extension starts."""
        self.joysticks.clear()
        self.joysticks_ids.clear()
        self.joysticks_inputs.clear()

        count = pygame.joystick.get_count()
        for device_idx in range(count):
            try:
                self._add_joystick(device_idx)
            except Exception as e:
                carb.log_warn(f"[Joysticks] Failed to initialize joystick device {device_idx}: {e}")

    def _add_joystick(self, device_idx: int):
        """Registers a joystick in the first empty player position, or in a new one if there is none."""
        joy = pygame.joystick.Joystick(device_idx)
        joy.init()

        # The instance id is unique per connection, whereas device indices are reused
        joy_id = joy.get_instance_id()
        if joy_id in self.joysticks_ids:
            return

        if None in self.joysticks_ids:
            player = self.joysticks_ids.index(None)
            self.joysticks[player] = joy
            self.joysticks_ids[player] = joy_id
        else:
            self.joysticks.append(joy)
            self.joysticks_ids.append(joy_id)
        self.joysticks_inputs[joy_id] = np.zeros(NUM_INPUTS, dtype=np.float32)

    def stop(self):
        """Shuts down joystick subsystem and frees all device references."""
        if self.initialized:
            self.initialized = False
            if pygame is not None:
                try:
                    for joy in self.joysticks:
                        if joy is not None and joy.get_init():
                            joy.quit()
                    pygame.joystick.quit()
                    pygame.quit()
                except Exception as e:
                    carb.log_warn(f"[Joysticks] Error stopping pygame joysticks: {e}")

        self.joysticks.clear()
        self.joysticks_ids.clear()
        self.joysticks_inputs.clear()

    def get_inputs(self) -> tuple[list[int | None], dict[int, np.ndarray]]:
        """
        Polls joystick events and updates inputs.
        
        Returns:
            Tuple of (list of joystick IDs by player, None if disconnected, dictionary of joystick ID to input array).
            The array contains [axis_pitch, axis_roll, axis_altitude, axis_yaw, button_boost, button_reset, button_camera].
        """
        if not self.initialized or pygame is None:
            return self.joysticks_ids, self.joysticks_inputs

        # Process hardware connection/disconnection events
        for event in pygame.event.get():
            if event.type == pygame.JOYDEVICEADDED:
                try:
                    self._add_joystick(event.device_index)
                except Exception as e:
                    carb.log_warn(f"[Joysticks] Failed to add joystick: {e}")

            elif event.type == pygame.JOYDEVICEREMOVED:
                # Handle disconnection cleanly to prevent accessing invalid device pointers
                joy_id = event.instance_id
                if joy_id in self.joysticks_ids:
                    player = self.joysticks_ids.index(joy_id)
                    joy = self.joysticks[player]
                    self.joysticks[player] = None
                    self.joysticks_ids[player] = None
                    self.joysticks_inputs.pop(joy_id, None)
                    try:
                        joy.quit()
                    except Exception:
                        pass

        # Poll axis and button states into pre-allocated NumPy buffers
        deadband = self.deadband
        deadband_scale = self.deadband_scale
        for joy, joy_id in zip(self.joysticks, self.joysticks_ids):
            if joy is None:
                continue

            buf = self.joysticks_inputs[joy_id]

            num_axes = joy.get_numaxes()
            num_buttons = joy.get_numbuttons()

            # Axis reading with rescaled deadband filter to eliminate stick drift
            a1 = joy.get_axis(1) if num_axes > 1 else 0.0
            a0 = joy.get_axis(0) if num_axes > 0 else 0.0
            a3 = joy.get_axis(3) if num_axes > 3 else 0.0
            a2 = joy.get_axis(2) if num_axes > 2 else 0.0

            buf[0] = _apply_deadband(a1, deadband, deadband_scale)
            buf[1] = _apply_deadband(a0, deadband, deadband_scale)
            buf[2] = _apply_deadband(a3, deadband, deadband_scale)
            buf[3] = _apply_deadband(a2, deadband, deadband_scale)
            buf[4] = float(joy.get_button(0)) if num_buttons > 0 else 0.0
            buf[5] = float(joy.get_button(1)) if num_buttons > 1 else 0.0
            buf[6] = float(joy.get_button(CAMERA_BUTTON)) if num_buttons > CAMERA_BUTTON else 0.0

        return self.joysticks_ids, self.joysticks_inputs
