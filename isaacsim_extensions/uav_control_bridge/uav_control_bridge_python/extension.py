import fnmatch
import os
import weakref

import numpy as np

import omni.ext
import omni.timeline
import carb
import carb.events
import omni.kit.app
import omni.physx
import omni.ui as ui
import omni.usd
import omni.kit.actions.core
from omni.kit.menu.utils import MenuItemDescription, add_menu_items, remove_menu_items
from isaacsim.core.prims import RigidPrim
from isaacsim.util.debug_draw import _debug_draw
from isaacsim.gui.components.element_wrappers import ScrollingWindow
from isaacsim.gui.components.menu import make_menu_item_description

from fleet.airtaxi.control import UAVControl as LinearControl
from fleet.airtaxi.ia_control import UAVControl as IAControl
from fleet.airtaxi.pid_control import UAVControl as PIDControl
from .routes import DEFAULT_SPEED, ROUTES, ROUTE_SPEEDS, create_route_flightplan
from .disturbances import Disturbances, GUST_STDS, ROTOR_LAGS, WIND_SPEEDS
# from flight_plan.flight_plan_new import FlightPlan
from flight_plan.flight_plan import FlightPlan

from .ui_builder import UIBuilder


EXTENSION_TITLE = "UAV Control Bridge"
MENU_NAME = "NavSim"
UAV_PRIMS_PATH = "/World/UAVs"
UAV_PRIMS_PATTERN = "UAV_*"


# ---------------------------------------
# -------- CONTROLLER ASSIGNMENT --------
# ---------------------------------------
# Controller of each UAV: {operator_id: {uav_id: config}}.
# The ids are the prim attributes "NavSim:operator_id" and "NavSim:id".
#   "controller": "linear" -> LinearControl (classic linear state-space matrix control)
#                 "ia"     -> IAControl (AI neural network policy)
#                 "pid"    -> PIDControl (cascaded PID)
#   "policy":     TorchScript model file, only used by "ia". A relative path is
#                 resolved against this folder. Without it, IAControl uses its default model.
#   "enabled":    True to fly the UAV when Play is pressed, False to leave it still.
#                 Without it, the UAV is enabled. The window can change it before Play.
#   "route":      Standard route of routes.py to fly instead of the plan in UAV_FLIGHTPLANS:
#                 "circle", "lemniscate" or "lissajous". It starts above the UAV. The window can change it.
#   "route_speed": Maximum horizontal speed of the route [m/s]. Without it, 6 m/s. The window can change it.
# UAVs with the same controller and policy share one controller instance.
UAV_CONTROLLERS = {
    "UAV_OPERATOR_0": {
        "UAV_0": {"controller": "ia", "policy": "20_bueno.pt", "enabled": True},
        "UAV_1": {"controller": "ia", "policy": "20_superbueno.pt", "enabled": True},
    },
}


# ------------------------------
# -------- DISTURBANCES --------
# ------------------------------
# Rotor lag and wind of the scene, for all the UAVs and controllers. 0 disables each one.
# The window can change the first three before Play.
DISTURBANCES = {
    "rotor_lag": 0.1,           # time constant of the rotors [s]
    "wind_speed": 8.0,          # mean horizontal wind [m/s]
    "gust_std": 2.0,            # standard deviation of the gusts [m/s]
    "wind_direction": 90.0,     # where the wind blows to [deg]: 0 is +X and 90 is +Y
    "gust_time": 3.0,           # time scale of the gusts [s]
    "seed": 0,                  # same seed, same gusts on every Play
}


# ------------------------------
# -------- FLIGHT PLANS --------
# ------------------------------
# Flight plan of each UAV: {operator_id: {uav_id: flight plan}}.
# Each flight plan is independent: to reuse one, copy and paste it and edit the copy.
#   "times":   waypoint times [s]
#   "pos":     waypoint positions [x, y, z]
#   "vel":     waypoint velocities [vx, vy, vz]
#   "heading": heading [x, y] of the first waypoint
UAV_FLIGHTPLANS = {
    "UAV_OPERATOR_0": {
        "UAV_0": {
            # "times": [0, 10, 20, 30, 40],
            # "pos": [
            #     [0,0,30],
            #     [40,0,30],
            #     [40,40,30],
            #     [0,40,30],
            #     [0,0,30],
            # ],
            # "vel": [
            #     [4,0,0],
            #     [0,4,0],
            #     [-4,0,0],
            #     [0,-4,0],
            #     [4,0,0]
            # ],
            "times": [0, 15, 30, 45, 60, 100, 115],
            "pos": [
                [0,0,1.3],
                [50,0,30],
                [50,-50,30],
                [0,-75,50],
                [50,-100,30],
                [50,0,30],
                [0,0,1.3],
            ],
            "vel": [
                [0,0,2.5],
                [20,0,0],
                [-20,0,0],
                [0,-5,0],
                [20,0,0],
                [-20,0,0],
                [0,0,0]
            ],
            "heading": [1, 0],
        },
        "UAV_1": {
            "times": [0, 15, 30, 45, 60, 100, 115],
            "pos": [
                [0,0,1.3],
                [50,0,30],
                [50,-50,30],
                [0,-75,50],
                [50,-100,30],
                [50,0,30],
                [0,0,1.3],
            ],
            "vel": [
                [0,0,2.5],
                [20,0,0],
                [-20,0,0],
                [0,-5,0],
                [20,0,0],
                [-20,0,0],
                [0,0,0]
            ],
            "heading": [1, 0],
        },
    },
}



# Flight plan trace colors (RGBA), assigned to the UAVs in the order shown in the window
TRACE_COLORS = [
    (0.94, 0.33, 0.31, 1.0),  # red
    (0.26, 0.65, 0.96, 1.0),  # blue
    (0.40, 0.73, 0.42, 1.0),  # green
    (1.00, 0.65, 0.15, 1.0),  # orange
    (0.67, 0.28, 0.74, 1.0),  # purple
    (0.15, 0.78, 0.85, 1.0),  # cyan
]


class UAVControlBridge(omni.ext.IExt):
    def on_startup(self, ext_id):
        self.ext_id = ext_id
        self.initialize_variables()
        self.initialize_window()

    def on_shutdown(self):
        self.on_physics_step_sub = None
        self.on_stop_sub = None
        self.on_play_sub = None
        self.on_flightplan_request_event_sub = None
        self.on_command_request_event_sub = None

        # Window and menu
        remove_menu_items(self._menu_items, "Window")
        omni.kit.actions.core.get_action_registry().deregister_all_actions_for_extension(self.ext_id)
        self.ui_builder.cleanup()
        if self._window is not None:
            self._window.destroy()
            self._window = None

    # ---------------------------------
    # -------- UAV SETTINGS -----------
    # ---------------------------------
    def load_uav_settings(self):
        """Copies UAV_CONTROLLERS into the settings edited from the window: {(operator_id, uav_id): settings}."""
        uav_settings = {}
        for operator_id, uavs in UAV_CONTROLLERS.items():
            for uav_id, controller_config in uavs.items():
                uav_settings[(operator_id, uav_id)] = {
                    "controller": controller_config["controller"],
                    "policy": controller_config.get("policy"),
                    "enabled": bool(controller_config.get("enabled", True)),
                    "route": controller_config.get("route"),
                    "route_speed": float(controller_config.get("route_speed", DEFAULT_SPEED)),
                }
        return uav_settings

    def get_uav_settings(self, uav_key):
        # UAVs in the scene but not in UAV_CONTROLLERS start disabled with the linear controller
        if uav_key not in self.uav_settings:
            self.uav_settings[uav_key] = {
                "controller": "linear", "policy": None, "enabled": False,
                "route": None, "route_speed": DEFAULT_SPEED
            }
        return self.uav_settings[uav_key]

    def get_scene_uav_keys(self):
        """(operator_id, uav_id) of the UAVs in the scene: from the physics view while playing, from the stage otherwise."""
        if self.rigid_prim is not None:
            return [
                (operator_id, uav_id)
                for operator_id, uavs in self.uav_ids_to_physics_buffer.items()
                for uav_id in uavs
                if operator_id is not None and uav_id is not None
            ]

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return []

        uavs_prim = stage.GetPrimAtPath(UAV_PRIMS_PATH)
        if not uavs_prim.IsValid():
            return []

        uav_keys = []
        for prim in uavs_prim.GetChildren():
            if not fnmatch.fnmatch(prim.GetName(), UAV_PRIMS_PATTERN):
                continue

            operator_attr = prim.GetAttribute("NavSim:operator_id")
            uav_attr = prim.GetAttribute("NavSim:id")
            if operator_attr.IsValid() and uav_attr.IsValid():
                uav_key = (operator_attr.Get(), uav_attr.Get())
                if None not in uav_key:
                    uav_keys.append(uav_key)

        return uav_keys

    def get_uav_keys(self):
        """UAVs shown in the window: the ones in the scene plus the ones in UAV_CONTROLLERS."""
        return sorted(set(self.get_scene_uav_keys()) | set(self.uav_settings))

    def has_flightplan(self, uav_key):
        operator_id, uav_id = uav_key
        return uav_id in UAV_FLIGHTPLANS.get(operator_id, {})

    def get_policy_files(self):
        policy_dir = os.path.dirname(os.path.abspath(__file__))
        return sorted(f for f in os.listdir(policy_dir) if f.endswith(".pt"))

    def get_controller_options(self):
        """Controllers that can be chosen in the window: [(label, controller_type, policy)]."""
        options = [("Lineal", "linear", None), ("PID", "pid", None)]
        options += [(f"IA · {policy}", "ia", policy) for policy in self.get_policy_files()]
        return options

    def get_controller_label(self, settings):
        if settings["controller"] == "linear":
            return "Lineal"
        if settings["controller"] == "pid":
            return "PID"
        if settings["controller"] == "ia":
            return f"IA · {settings['policy'] or 'modelo por defecto'}"
        return f"{settings['controller']} (desconocido)"

    def get_route_options(self):
        """Flight plans that can be chosen in the window: [(label, route)]. None is the plan in UAV_FLIGHTPLANS."""
        return [("Plan de UAV_FLIGHTPLANS", None)] + [(label, route) for route, (label, *_) in ROUTES.items()]

    def get_route_speeds(self, uav_key):
        """Route speeds that can be chosen in the window, plus the current one if it is another."""
        return sorted({*ROUTE_SPEEDS, self.get_uav_settings(uav_key)["route_speed"]})

    def get_disturbance_options(self, name):
        """Values of a disturbance that can be chosen in the window, plus the current one if it is another."""
        values = {"rotor_lag": ROTOR_LAGS, "wind_speed": WIND_SPEEDS, "gust_std": GUST_STDS}[name]
        return sorted({*values, self.disturbance_settings[name]})

    def set_disturbance(self, name, value):
        self.disturbance_settings[name] = value

    def check_uav(self, uav_key, scene_uav_keys):
        """Returns "ready" if the UAV can fly, or the reason why it cannot."""
        settings = self.get_uav_settings(uav_key)

        if not self.has_flightplan(uav_key):
            return "no_flightplan"
        if not settings["enabled"]:
            return "disabled"
        if uav_key not in scene_uav_keys:
            return "not_in_scene"
        if settings["controller"] not in ("linear", "ia", "pid"):
            return "unknown_controller"
        if (
            settings["controller"] == "ia"
            and settings["policy"] is not None
            and not os.path.exists(self.resolve_policy_path(settings["policy"]))
        ):
            return "policy_missing"
        return "ready"

    def get_uav_status(self, uav_key, scene_uav_keys=None):
        """Returns (text, level) of the UAV for the window. Level: "ok", "info", "off" or "warn"."""
        if self.is_simulation_running:
            status = self.uav_status.get(uav_key, "not_in_scene")
        else:
            if scene_uav_keys is None:
                scene_uav_keys = self.get_scene_uav_keys()
            status = self.check_uav(uav_key, scene_uav_keys)

        return {
            "flying": ("En vuelo", "ok"),
            "ready": ("Listo: volará al dar a Play", "info"),
            "disabled": ("Desactivado", "off"),
            "not_in_scene": ("No está en la escena", "warn"),
            "no_flightplan": ("Sin plan de vuelo en UAV_FLIGHTPLANS", "warn"),
            "unknown_controller": ("Controlador desconocido", "warn"),
            "policy_missing": ("Modelo no encontrado", "warn"),
        }[status]

    def set_uav_enabled(self, uav_key, enabled):
        self.get_uav_settings(uav_key)["enabled"] = bool(enabled)
        self.ui_builder.update_statuses()

    def set_all_uavs_enabled(self, enabled):
        for uav_key in self.get_uav_keys():
            # UAVs without a flight plan cannot be enabled
            if not enabled or self.has_flightplan(uav_key):
                self.get_uav_settings(uav_key)["enabled"] = enabled
        self.refresh_window()

    def set_uav_controller(self, uav_key, controller_type, policy):
        settings = self.get_uav_settings(uav_key)
        settings["controller"] = controller_type
        settings["policy"] = policy
        self.ui_builder.update_statuses()

    def set_uav_route(self, uav_key, route):
        self.get_uav_settings(uav_key)["route"] = route

    def set_uav_route_speed(self, uav_key, speed):
        self.get_uav_settings(uav_key)["route_speed"] = speed

    # ----------------------------------
    # -------- FLIGHT PLANS ------------
    # ----------------------------------
    def build_flightplan(self, flightplan_definition):
        fp = FlightPlan()
        for time, pos, vel in zip(
            flightplan_definition["times"],
            flightplan_definition["pos"],
            flightplan_definition["vel"],
        ):
            fp.set_waypoint(
                time=time,
                pos=np.array(pos),
                vel=np.array(vel)
            )

        fp.waypoints[0].heading = np.array(flightplan_definition["heading"])

        fp.connect_waypoints()
        # fp.make_plan_feasible(is_time_key_aspect=True, reconnect_waypoints=True)

        return fp

    def flightplans_to_controller_format(self, flightplan_as_lists):
        times = [fp[0] for fp in flightplan_as_lists]
        positions = [fp[1] for fp in flightplan_as_lists]
        velocities = [fp[2] for fp in flightplan_as_lists]
        accelerations = [fp[3] for fp in flightplan_as_lists]
        jerks = [fp[4] for fp in flightplan_as_lists]
        snaps = [fp[5] for fp in flightplan_as_lists]
        crackels = [fp[6] for fp in flightplan_as_lists]
        headings = [fp[7] for fp in flightplan_as_lists]

        return [
            times, 
            positions, 
            velocities, 
            accelerations, 
            jerks, 
            snaps, 
            crackels, 
            headings
        ]

    def get_uav_color(self, uav_key):
        uav_keys = self.get_uav_keys()
        index = uav_keys.index(uav_key) if uav_key in uav_keys else 0
        return TRACE_COLORS[index % len(TRACE_COLORS)]

    def draw_flightplan_traces(self):
        self.debug_draw.clear_lines()
        if not self.show_flightplan_traces:
            return

        for uav_key, fp_trace in self.fp_traces:
            self.debug_draw.draw_lines_spline(
                fp_trace,
                self.get_uav_color(uav_key),
                5,
                False
            )

    def set_show_flightplan_traces(self, show):
        self.show_flightplan_traces = bool(show)
        if self.is_simulation_running:
            self.draw_flightplan_traces()

    # ---------------------------------
    # -------- CONTROLLERS ------------
    # ---------------------------------
    def resolve_policy_path(self, policy):
        if policy is None or os.path.isabs(policy):
            return policy
        return os.path.join(os.path.dirname(os.path.abspath(__file__)), policy)

    def create_controller(self, controller_type, policy_path):
        if controller_type == "linear":
            return LinearControl(
                self.rigid_prim, 
                self.uav_ids_to_physics_buffer
            )
        if controller_type == "pid":
            return PIDControl(
                self.rigid_prim, 
                self.uav_ids_to_physics_buffer
            )
        return IAControl(
            self.rigid_prim, 
            self.uav_ids_to_physics_buffer,
            policy_path=policy_path
        )

    def build_controllers(self):
        """
        Creates one controller instance per (controller, policy) pair and assigns it
        the physics indices and flight plans of its enabled UAVs, in the same order.
        """
        controller_groups = {} # {(controller_type, policy_path): group}
        self.fp_traces = [] # [(uav_key, trace)]
        self.uav_status = {} # {uav_key: status}
        scene_uav_keys = self.get_scene_uav_keys()
        uav_positions, _ = self.rigid_prim.get_world_poses()
        self.disturbances = Disturbances(self.rigid_prim.count, **self.disturbance_settings)

        for uav_key in self.get_uav_keys():
            operator_id, uav_id = uav_key

            status = self.check_uav(uav_key, scene_uav_keys)
            if status != "ready":
                self.uav_status[uav_key] = status
                if self.get_uav_settings(uav_key)["enabled"]:
                    carb.log_warn(f"[UAVControlBridge] {operator_id}/{uav_id} will not be controlled: {status}.")
                continue

            settings = self.get_uav_settings(uav_key)
            controller_type = settings["controller"]
            policy_path = None
            if controller_type == "ia":
                policy_path = self.resolve_policy_path(settings["policy"])

            group_key = (controller_type, policy_path)
            if group_key not in controller_groups:
                controller = self.create_controller(controller_type, policy_path)
                controller.disturbances = self.disturbances
                controller_groups[group_key] = {
                    "controller": controller,
                    "uav_physics_indices": [],
                    "flightplan_as_lists": [],
                }

            if settings["route"] is None:
                fp = self.build_flightplan(UAV_FLIGHTPLANS[operator_id][uav_id])
            else:
                uav_index = self.uav_ids_to_physics_buffer[operator_id][uav_id]
                fp = create_route_flightplan(
                    settings["route"], uav_positions[uav_index], speed=settings["route_speed"]
                )

            group = controller_groups[group_key]
            group["uav_physics_indices"].append(self.uav_ids_to_physics_buffer[operator_id][uav_id])
            group["flightplan_as_lists"].append(fp.to_lists())
            self.fp_traces.append((uav_key, fp.trace(0.1)[:, 1:4]))
            self.uav_status[uav_key] = "flying"

        groups = []
        for group in controller_groups.values():
            groups.append({
                "controller": group["controller"],
                "uav_physics_indices": group["uav_physics_indices"],
                "flightplans": self.flightplans_to_controller_format(group["flightplan_as_lists"]),
            })

        return groups

    # ----------------------------------
    # -------- SIMULATION --------------
    # ----------------------------------
    def on_physics_step(self, step_size: int):
        if self.is_simulation_running:
            # Get current time
            current_time = self.timeline.get_current_time()

            self.disturbances.step(step_size)

            # Update each controller with its own UAVs and flight plans
            for group in self.controller_groups:
                group["controller"].update(
                    group["uav_physics_indices"], 
                    group["flightplans"], 
                    current_time, 
                    step_size
                )

    def on_timeline_stop(self, event):
        if self.is_simulation_running:
            self.rigid_prim = None
            self.controller_groups = []
            self.fp_traces = []
            self.uav_status = {}
            self.debug_draw.clear_lines()

            self.is_simulation_running = False
            self.refresh_window()

    def on_timeline_play(self, event):
        if not self.is_simulation_running:
            # Start RigidPrimView
            self.rigid_prim = RigidPrim(f"{UAV_PRIMS_PATH}/{UAV_PRIMS_PATTERN}")
            self.rigid_prim.initialize()

            # Relate UAV ids to physics buffer indices
            self.relate_uav_ids_to_physics_buffer()

            # Start one controller per (controller, policy) with its enabled UAVs and flight plans
            self.controller_groups = self.build_controllers()
            self.draw_flightplan_traces()

            # Set simulation as running
            self.is_simulation_running = True
            self.refresh_window()

    # ----------------------------------
    # -------- INITIALIZATION ----------
    # ----------------------------------
    def initialize_variables(self):
        # Control
        self.is_simulation_running = False
        self.rigid_prim = None
        self.controller_groups = [] # [{"controller", "uav_physics_indices", "flightplans"}]
        self.uav_ids_to_physics_buffer = {} # {operator_id: {uav_id: physics_buffer_index}}
        self.uav_settings = self.load_uav_settings() # {(operator_id, uav_id): {"controller", "policy", "enabled"}}
        self.uav_status = {} # {(operator_id, uav_id): status}, filled on Play
        self.disturbance_settings = dict(DISTURBANCES)
        self.disturbances = None # Disturbances, created on Play
        self.fp_traces = [] # [((operator_id, uav_id), trace)], filled on Play
        self.show_flightplan_traces = True

        # Event stream
        self.bus_event_stream = omni.kit.app.get_app().get_message_bus_event_stream()
        self.FLIGHTPLAN_REQUEST_EVENT = carb.events.type_from_string(
            "navsim.REQUEST_FLIGHTPLAN_EVENT"
        )
        self.COMMAND_REQUEST_EVENT = carb.events.type_from_string(
            "navsim.REQUEST_COMMAND_EVENT"
        )
        self.on_flightplan_request_event_sub = self.bus_event_stream.create_subscription_to_push_by_type(
            self.FLIGHTPLAN_REQUEST_EVENT, 
            self.on_flightplan_request_event
        )
        self.on_command_request_event_sub = self.bus_event_stream.create_subscription_to_push_by_type(
            self.COMMAND_REQUEST_EVENT, 
            self.on_command_request_event
        )

        # Debug draw interface
        self.debug_draw = _debug_draw.acquire_debug_draw_interface()

        # Timeline callbacks
        self.timeline = omni.timeline.get_timeline_interface()
        timeline_stream = self.timeline.get_timeline_event_stream()
        self.on_stop_sub = timeline_stream.create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.STOP), 
            self.on_timeline_stop
        )
        self.on_play_sub = timeline_stream.create_subscription_to_pop_by_type(
            int(omni.timeline.TimelineEventType.PLAY), 
            self.on_timeline_play
        )
        
        # Physx callbacks
        self.physx_interface = omni.physx.get_physx_interface()
        self.on_physics_step_sub = self.physx_interface.subscribe_physics_on_step_events(
            fn=lambda step_size: self.on_physics_step(step_size),
            pre_step=True,
            order=10
        )

    def initialize_window(self):
        # Window, hidden until it is opened from the menu
        self.ui_builder = UIBuilder(self)
        self._window = ScrollingWindow(
            title=EXTENSION_TITLE,
            width=420,
            height=560,
            visible=False,
            dockPreference=ui.DockPreference.LEFT_BOTTOM,
        )
        self._window.set_visibility_changed_fn(self.on_window_visibility_changed)
        self._window.frame.set_build_fn(self.ui_builder.build_ui)

        # Menu entry: Window > NavSim > UAV Control Bridge
        self._menu_items = [
            MenuItemDescription(
                name=MENU_NAME,
                sub_menu=[
                    make_menu_item_description(
                        self.ext_id,
                        EXTENSION_TITLE,
                        lambda a=weakref.proxy(self): a.toggle_window()
                    )
                ],
            )
        ]
        add_menu_items(self._menu_items, "Window")

    def relate_uav_ids_to_physics_buffer(self):
        # Get UAV prims
        uavs = self.rigid_prim.prims
        self.uav_ids_to_physics_buffer = {}

        for idx, uav in enumerate(uavs):
            # Get UAV operator id and UAV id from prim attributes
            uav_operator_id = uav.GetAttribute("NavSim:operator_id").Get()
            uav_id = uav.GetAttribute("NavSim:id").Get()

            # Skip prims without NavSim ids (they cannot be identified)
            if uav_operator_id is None or uav_id is None:
                carb.log_warn(f"[UAVControlBridge] {uav.GetPath()} has no NavSim:operator_id or NavSim:id. It will not be controlled.")
                continue

            # Relate UAV id to physics buffer index for each UAV
            if uav_operator_id not in self.uav_ids_to_physics_buffer:
                self.uav_ids_to_physics_buffer[uav_operator_id] = {}

            self.uav_ids_to_physics_buffer[uav_operator_id][uav_id] = idx

    # -----------------------------
    # ---------- WINDOW -----------
    # -----------------------------
    def toggle_window(self):
        self._window.visible = not self._window.visible

    def on_window_visibility_changed(self, visible):
        if visible:
            self.refresh_window()
        else:
            self.ui_builder.cleanup()

    def refresh_window(self):
        if self._window is not None and self._window.visible:
            self._window.frame.rebuild()

    # -----------------------------
    # -------- CALLBACKS ----------
    # ----------------------------- 
    def on_flightplan_request_event(self, event):
        # Here we would normally get the flight plan for the UAV that is being requested, but for this example we will just print the event payload
        print("Flight plan request event received with payload:", event.payload)

    def on_command_request_event(self, event):
        # Here we would normally get the command for the UAV that is being requested, but for this example we will just print the event payload
        print("Command request event received with payload:", event.payload)
