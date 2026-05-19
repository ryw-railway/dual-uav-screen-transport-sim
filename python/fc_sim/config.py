import json
import os
from copy import deepcopy


def _load_json(path):
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def _find_project_root(start_path):
    current = os.path.abspath(start_path)
    while True:
        configs_dir = os.path.join(current, "configs")
        matlab_dir = os.path.join(current, "matlab")
        python_dir = os.path.join(current, "python")
        if os.path.isdir(configs_dir) and os.path.isdir(matlab_dir) and os.path.isdir(python_dir):
            return current
        parent = os.path.dirname(current)
        if parent == current:
            return None
        current = parent


def _has_expanded_vehicle_fields(vehicle):
    required = {
        "mass_kg",
        "inertia_kgm2",
        "max_total_thrust_n",
        "max_body_torque_nm",
        "actuator_time_constant_s",
        "drag_coeff_linear",
        "energy_proxy_gain",
    }
    return required.issubset(set(vehicle.keys()))


def load_scenario(path):
    scenario = _load_json(path)
    merged = deepcopy(scenario)
    vehicle = deepcopy(merged["vehicle"])
    preset_name = vehicle.get("preset", "")

    project_root = _find_project_root(os.path.dirname(os.path.abspath(path)))
    if project_root is None:
        project_root = _find_project_root(os.path.dirname(os.path.abspath(__file__)))

    preset = {}
    preset_path = None
    if preset_name and project_root is not None:
        preset_path = os.path.join(project_root, "configs", "presets", f"vehicle_{preset_name}.json")
        if os.path.isfile(preset_path):
            preset = _load_json(preset_path)

    if preset:
        resolved_vehicle = deepcopy(preset)
        resolved_vehicle.update(vehicle)
        merged["vehicle"] = resolved_vehicle
        return merged

    if _has_expanded_vehicle_fields(vehicle):
        merged["vehicle"] = vehicle
        return merged

    searched = preset_path or "<unresolved>"
    raise FileNotFoundError(
        f"Unable to resolve vehicle preset '{preset_name}' for scenario '{path}'. "
        f"Tried preset path: {searched}. "
        f"Use a scenario under configs/scenarios, ensure configs/presets exists, "
        f"or save an expanded temp scenario with full vehicle fields."
    )

    return merged
