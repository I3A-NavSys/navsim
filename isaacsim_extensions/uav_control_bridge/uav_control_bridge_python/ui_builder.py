import omni.ui as ui
from isaacsim.gui.components import CheckBox, CollapsableFrame, DropDown
from isaacsim.gui.components.style import LABEL_WIDTH
from isaacsim.gui.components.ui_utils import get_style


# Text colors by status level (omni.ui colors are 0xAABBGGRR)
STATUS_COLORS = {
    "ok": 0xFF6ABB66,    # green
    "info": 0xFFF5A542,  # blue
    "off": 0xFF9E9E9E,   # grey
    "warn": 0xFF26A7FF,  # orange
}


def rgba_to_ui_color(rgba):
    """Converts an (r, g, b, a) color in [0, 1] to an omni.ui color."""
    r, g, b, a = (int(round(c * 255)) for c in rgba)
    return (a << 24) | (b << 16) | (g << 8) | r


class UIBuilder:
    """
    Builds the UAV Control Bridge window, following the Isaac Sim UI component
    library template (isaacsim.examples.extension, ui_component_library).
    """

    def __init__(self, bridge):
        self.bridge = bridge

        # UI elements created with the isaacsim.gui.components wrappers
        self.wrapped_ui_elements = []

        # Status label of each UAV: {(operator_id, uav_id): ui.Label}
        self.status_labels = {}

    def cleanup(self):
        for ui_elem in self.wrapped_ui_elements:
            ui_elem.cleanup()
        self.wrapped_ui_elements = []
        self.status_labels = {}

    def build_ui(self):
        """Builds the whole window. Called when the window is opened and on Play and Stop."""
        self.cleanup()

        with ui.VStack(style=get_style(), spacing=5, height=0):
            self._build_general_frame()
            self._build_disturbances_frame()
            self._build_uavs_frame()

        self.update_statuses()

    def update_statuses(self):
        scene_uav_keys = self.bridge.get_scene_uav_keys()
        for uav_key, status_label in self.status_labels.items():
            text, level = self.bridge.get_uav_status(uav_key, scene_uav_keys)
            status_label.text = text
            status_label.style = {"color": STATUS_COLORS[level]}

    # ------------------------
    # -------- FRAMES --------
    # ------------------------
    def _build_general_frame(self):
        is_running = self.bridge.is_simulation_running

        with CollapsableFrame("General", collapsed=False):
            with ui.VStack(style=get_style(), spacing=5, height=0):
                if is_running:
                    text, level = "Simulación en marcha. Detén la simulación para cambiar los UAVs.", "ok"
                else:
                    text, level = "Simulación parada. Los cambios se aplicarán al dar a Play.", "info"
                ui.Label(text, word_wrap=True, style={"color": STATUS_COLORS[level]})

                with ui.HStack(spacing=5, height=0):
                    ui.Button(
                        "Activar todos",
                        clicked_fn=lambda: self.bridge.set_all_uavs_enabled(True),
                        enabled=not is_running,
                        tooltip="Activa todos los UAVs que tienen plan de vuelo",
                    )
                    ui.Button(
                        "Desactivar todos",
                        clicked_fn=lambda: self.bridge.set_all_uavs_enabled(False),
                        enabled=not is_running,
                        tooltip="Desactiva todos los UAVs",
                    )

                show_traces_checkbox = CheckBox(
                    "Mostrar trayectorias",
                    default_value=self.bridge.show_flightplan_traces,
                    tooltip="Dibuja el plan de vuelo de cada UAV activo con su color",
                    on_click_fn=self.bridge.set_show_flightplan_traces,
                )
                self.wrapped_ui_elements.append(show_traces_checkbox)

    def _build_disturbances_frame(self):
        disturbances = [
            ("rotor_lag", "Retardo de rotores", "s", "Constante de tiempo con la que los rotores alcanzan la velocidad pedida"),
            ("wind_speed", "Viento medio", "m/s", "Viento horizontal constante. La dirección se define en DISTURBANCES"),
            ("gust_std", "Ráfagas", "m/s", "Desviación típica de las ráfagas que se suman al viento medio"),
        ]

        with CollapsableFrame("Perturbaciones", collapsed=False):
            with ui.VStack(style=get_style(), spacing=5, height=0):
                for name, label, unit, tooltip in disturbances:
                    values = {
                        f"{value:g} {unit}" if value > 0.0 else "Sin " + label.lower(): value
                        for value in self.bridge.get_disturbance_options(name)
                    }
                    dropdown = DropDown(label, tooltip=tooltip)
                    dropdown.set_items(
                        list(values),
                        select_index=list(values.values()).index(self.bridge.disturbance_settings[name]),
                    )
                    dropdown.set_on_selection_fn(
                        lambda text, name=name, values=values: self.bridge.set_disturbance(name, values[text])
                    )
                    dropdown.enabled = not self.bridge.is_simulation_running
                    self.wrapped_ui_elements.append(dropdown)

    def _build_uavs_frame(self):
        uav_keys = self.bridge.get_uav_keys()

        with CollapsableFrame(f"UAVs ({len(uav_keys)})", collapsed=False):
            with ui.VStack(style=get_style(), spacing=10, height=0):
                if not uav_keys:
                    ui.Label(
                        "No hay UAVs en la escena ni en UAV_CONTROLLERS.",
                        word_wrap=True,
                        style={"color": STATUS_COLORS["off"]},
                    )

                for uav_key in uav_keys:
                    self._build_uav_section(uav_key)

    def _build_uav_section(self, uav_key):
        operator_id, uav_id = uav_key
        settings = self.bridge.get_uav_settings(uav_key)
        is_editable = not self.bridge.is_simulation_running

        with ui.VStack(spacing=4, height=0):
            # Header: trace color, UAV id and operator id
            with ui.HStack(spacing=8, height=20):
                with ui.VStack(width=12):
                    ui.Spacer()
                    ui.Rectangle(
                        width=12,
                        height=12,
                        style={
                            "background_color": rgba_to_ui_color(self.bridge.get_uav_color(uav_key)),
                            "border_radius": 3,
                        },
                    )
                    ui.Spacer()
                ui.Label(uav_id, width=0, style={"font_size": 16})
                ui.Label(operator_id, style={"color": STATUS_COLORS["off"]})

            # Enabled
            enabled_checkbox = CheckBox(
                "Activado",
                default_value=settings["enabled"],
                tooltip="Si está activado, el UAV volará su plan de vuelo al dar a Play",
                on_click_fn=lambda value, key=uav_key: self.bridge.set_uav_enabled(key, value),
            )
            enabled_checkbox.enabled = is_editable and self.bridge.has_flightplan(uav_key)
            self.wrapped_ui_elements.append(enabled_checkbox)

            # Controller and model
            options = self.bridge.get_controller_options()
            current_option = (settings["controller"], settings["policy"])
            option_keys = [(controller_type, policy) for _, controller_type, policy in options]
            if current_option not in option_keys:
                options.append((self.bridge.get_controller_label(settings), *current_option))
                option_keys.append(current_option)

            controller_dropdown = DropDown(
                "Controlador",
                tooltip="Control lineal clásico, PID en cascada o control por IA con el modelo elegido",
            )
            controller_dropdown.set_items(
                [label for label, _, _ in options],
                select_index=option_keys.index(current_option),
            )
            controller_dropdown.set_on_selection_fn(
                lambda label, key=uav_key, opts=options: self._on_controller_selected(key, label, opts)
            )
            controller_dropdown.enabled = is_editable
            self.wrapped_ui_elements.append(controller_dropdown)

            # Flight plan
            routes = {label: route for label, route in self.bridge.get_route_options()}
            route_dropdown = DropDown(
                "Plan de vuelo",
                tooltip="Plan definido en UAV_FLIGHTPLANS o ruta estándar que empieza encima del UAV",
            )
            route_dropdown.set_items(
                list(routes),
                select_index=list(routes.values()).index(settings["route"]),
            )
            route_dropdown.set_on_selection_fn(
                lambda label, key=uav_key: self.bridge.set_uav_route(key, routes[label])
            )
            route_dropdown.enabled = is_editable and self.bridge.has_flightplan(uav_key)
            self.wrapped_ui_elements.append(route_dropdown)

            # Route speed
            speeds = {f"{speed:g} m/s": speed for speed in self.bridge.get_route_speeds(uav_key)}
            speed_dropdown = DropDown(
                "Velocidad de la ruta",
                tooltip="Velocidad horizontal máxima de la ruta estándar. No afecta al plan de UAV_FLIGHTPLANS",
            )
            speed_dropdown.set_items(
                list(speeds),
                select_index=list(speeds.values()).index(settings["route_speed"]),
            )
            speed_dropdown.set_on_selection_fn(
                lambda label, key=uav_key: self.bridge.set_uav_route_speed(key, speeds[label])
            )
            speed_dropdown.enabled = is_editable and self.bridge.has_flightplan(uav_key)
            self.wrapped_ui_elements.append(speed_dropdown)

            # Status
            with ui.HStack(height=0):
                ui.Label("Estado", width=LABEL_WIDTH)
                self.status_labels[uav_key] = ui.Label("", word_wrap=True)

            ui.Spacer(height=2)
            ui.Line(style={"color": 0x33FFFFFF})

    # ---------------------------
    # -------- CALLBACKS --------
    # ---------------------------
    def _on_controller_selected(self, uav_key, label, options):
        for option_label, controller_type, policy in options:
            if option_label == label:
                self.bridge.set_uav_controller(uav_key, controller_type, policy)
                return
