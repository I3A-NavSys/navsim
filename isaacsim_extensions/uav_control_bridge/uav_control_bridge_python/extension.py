import os

import numpy as np

import omni.ext
import omni.timeline
import carb
import carb.events
import omni.kit.app
import omni.physx
from isaacsim.core.prims import RigidPrim
from isaacsim.util.debug_draw import _debug_draw

from .uav_control import UAVControl as LinearControl
from .ia_control import UAVControl as IAControl
# from flight_plan.flight_plan_new import FlightPlan
from flight_plan.flight_plan import FlightPlan


# ---------------------------------------
# -------- CONTROLLER ASSIGNMENT --------
# ---------------------------------------
# Controller of each UAV: {operator_id: {uav_id: config}}.
# The ids are the prim attributes "NavSim:operator_id" and "NavSim:id".
#   "controller": "linear" -> LinearControl (classic linear state-space matrix control)
#                 "ia"     -> IAControl (AI neural network policy)
#   "policy":     TorchScript model file, only used by "ia". A relative path is
#                 resolved against this folder. Without it, IAControl uses its default model.
# UAVs with the same controller and policy share one controller instance.
UAV_CONTROLLERS = {
    "UAV_OPERATOR_0": {
        "UAV_0": {"controller": "ia", "policy": "20_semibueno.pt"},
        "UAV_1": {"controller": "ia", "policy": "20_bueno.pt"},
    },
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
                [0,0,2],
                [10,0,0],
                [-10,0,0],
                [0,-5,0],
                [10,0,0],
                [-10,0,0],
                [0,0,-1]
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
                [0,0,2],
                [10,0,0],
                [-10,0,0],
                [0,-5,0],
                [10,0,0],
                [-10,0,0],
                [0,0,-1]
            ],
            "heading": [1, 0],
        },
    },
}


class UAVControlBridge(omni.ext.IExt):
    def on_startup(self, ext_id):
        self.initialize_variables()

    def on_shutdown(self):
        self.on_physics_step_sub = None
        self.op_stop_sub = None
        self.on_play_sub = None
        self.on_flightplan_request_event_sub = None
        self.on_command_request_event_sub = None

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
        if controller_type == "ia":
            return IAControl(
                self.rigid_prim, 
                self.uav_ids_to_physics_buffer,
                policy_path=policy_path
            )

        carb.log_error(f"[UAVControlBridge] Unknown controller type '{controller_type}'. Use 'linear' or 'ia'.")
        return None

    def build_controllers(self):
        """
        Creates one controller instance per (controller, policy) pair and assigns it
        its UAV physics indices and their flight plans, in the same order.
        """
        controller_groups = {} # {(controller_type, policy_path): group}
        fp_traces = []

        for operator_id, uavs in UAV_CONTROLLERS.items():
            for uav_id, controller_config in uavs.items():
                physics_index = self.uav_ids_to_physics_buffer.get(operator_id, {}).get(uav_id)
                if physics_index is None:
                    carb.log_warn(f"[UAVControlBridge] {operator_id}/{uav_id} is not in the scene. It will not be controlled.")
                    continue

                flightplan_definition = UAV_FLIGHTPLANS.get(operator_id, {}).get(uav_id)
                if flightplan_definition is None:
                    carb.log_warn(f"[UAVControlBridge] {operator_id}/{uav_id} has no flight plan. It will not be controlled.")
                    continue

                controller_type = controller_config["controller"]
                policy_path = None
                if controller_type == "ia":
                    policy_path = self.resolve_policy_path(controller_config.get("policy"))

                group_key = (controller_type, policy_path)
                if group_key not in controller_groups:
                    controller = self.create_controller(controller_type, policy_path)
                    if controller is None:
                        continue

                    controller_groups[group_key] = {
                        "controller": controller,
                        "uav_physics_indices": [],
                        "flightplan_as_lists": [],
                    }

                fp = self.build_flightplan(flightplan_definition)

                group = controller_groups[group_key]
                group["uav_physics_indices"].append(physics_index)
                group["flightplan_as_lists"].append(fp.to_lists())
                fp_traces.append(fp.trace(0.1)[:, 1:4])

        groups = []
        for group in controller_groups.values():
            groups.append({
                "controller": group["controller"],
                "uav_physics_indices": group["uav_physics_indices"],
                "flightplans": self.flightplans_to_controller_format(group["flightplan_as_lists"]),
            })

        return groups, fp_traces

    def on_physics_step(self, step_size: int):
        if self.is_simulation_running:
            # Get current time
            current_time = self.timeline.get_current_time()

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
            self.debug_draw.clear_lines()

            self.is_simulation_running = False

    def on_timeline_play(self, event):
        if not self.is_simulation_running:
            # Start RigidPrimView
            self.rigid_prim = RigidPrim("/World/UAVs/UAV_*")
            self.rigid_prim.initialize()

            # Relate UAV ids to physics buffer indices
            self.relate_uav_ids_to_physics_buffer()

            # Start one controller per (controller, policy) with its UAVs and flight plans
            self.controller_groups, fp_traces = self.build_controllers()

            for fp_trace in fp_traces:
                self.debug_draw.draw_lines_spline(
                    fp_trace,
                    (255/255, 0/255, 0/255, 1),  #rgb
                    5,
                    False
                )

            # Set simulation as running
            self.is_simulation_running = True

    # ----------------------------------
    # -------- INITIALIZATION ----------
    # ----------------------------------
    def initialize_variables(self):
        # Control
        self.is_simulation_running = False
        self.controller_groups = [] # [{"controller", "uav_physics_indices", "flightplans"}]
        self.uav_ids_to_physics_buffer = {} # {operator_id: {uav_id: physics_buffer_index}}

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

    def relate_uav_ids_to_physics_buffer(self):
        # Get UAV prims
        uavs = self.rigid_prim.prims

        for idx, uav in enumerate(uavs):
            # Get UAV operator id and UAV id from prim attributes
            uav_operator_id = uav.GetAttribute("NavSim:operator_id").Get()
            uav_id = uav.GetAttribute("NavSim:id").Get()

            # Relate UAV id to physics buffer index for each UAV
            if uav_operator_id not in self.uav_ids_to_physics_buffer:
                self.uav_ids_to_physics_buffer[uav_operator_id] = {}

            self.uav_ids_to_physics_buffer[uav_operator_id][uav_id] = idx
            

    # -----------------------------
    # -------- CALLBACKS ----------
    # ----------------------------- 
    def on_flightplan_request_event(self, event):
        # Here we would normally get the flight plan for the UAV that is being requested, but for this example we will just print the event payload
        print("Flight plan request event received with payload:", event.payload)

    def on_command_request_event(self, event):
        # Here we would normally get the command for the UAV that is being requested, but for this example we will just print the event payload
        print("Command request event received with payload:", event.payload)
