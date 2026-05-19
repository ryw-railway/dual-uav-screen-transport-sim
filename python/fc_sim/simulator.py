import math
import random

from .control import allocate_tensions, anti_swing_compensate
from .metrics import evaluate_metrics
from .reference import generate_reference


def _vector_add(a, b):
    return [a[i] + b[i] for i in range(3)]


def _vector_scale(a, value):
    return [item * value for item in a]


def _vector_sub(a, b):
    return [a[i] - b[i] for i in range(3)]


def _norm(a):
    return math.sqrt(sum(item * item for item in a))


def _wind_vector(disturbance_cfg, current_time_s):
    wind = list(disturbance_cfg.get("wind_base_mps", [0.0, 0.0, 0.0]))
    for event in disturbance_cfg.get("gust_schedule", []):
        if event["t_start_s"] <= current_time_s <= event["t_end_s"]:
            wind = _vector_add(wind, event["vector_mps"])
    return wind


def _fault_scale(fault_cfg, current_time_s, vehicle_index):
    if not fault_cfg.get("enabled", False):
        return 1.0
    scale = 1.0
    for event in fault_cfg.get("events", []):
        if event["vehicle_index"] == vehicle_index and event["t_start_s"] <= current_time_s <= event["t_end_s"]:
            if event["type"] == "thrust_derate":
                scale *= float(event["scale"])
    return scale


def run_scenario(scenario):
    random.seed(scenario["meta"].get("random_seed", 0))

    dt = scenario["solver"]["dt_s"]
    t_start = scenario["solver"]["t_start_s"]
    t_end = scenario["solver"]["t_end_s"]
    total_time = max(t_end - t_start, dt)
    gravity = 9.81

    vehicle_count = scenario["vehicle"]["count"]
    payload_mass = scenario["payload"]["mass_kg"]
    vehicle_mass = scenario["vehicle"]["mass_kg"]
    max_total_thrust = scenario["vehicle"]["max_total_thrust_n"]

    payload_position = [0.0, 0.0, 0.0]
    payload_velocity = [0.0, 0.0, 0.0]
    swing_angle = 0.2
    swing_rate = 0.0

    base_spacing = 2.0 * max(abs(anchor[0]) for anchor in scenario["formation"]["anchors_body_m"])

    time_axis = []
    payload_positions = []
    reference_positions = []
    swing_history = []
    tension_history = []
    thrust_history = []
    spacing_history = []
    energy_proxy_history = []

    gains = scenario["controller"]["gains"]
    anti_swing_mode = scenario["controller"].get("anti_swing_mode", "none")
    position_kp = gains["payload_position_kp"]
    position_kd = gains["payload_position_kd"]

    current_time = t_start
    while current_time <= t_end + 1e-9:
        reference = generate_reference(scenario["reference"], current_time - t_start, total_time)
        wind = _wind_vector(scenario["disturbance"], current_time)

        position_error = _vector_sub(reference["position"], payload_position)
        velocity_error = _vector_sub(reference["velocity"], payload_velocity)

        control_accel = [
            position_kp[i] * position_error[i] + position_kd[i] * velocity_error[i]
            for i in range(3)
        ]
        control_accel[2] += gravity

        swing_comp = anti_swing_compensate(swing_angle, swing_rate, anti_swing_mode, gains)
        if anti_swing_mode == "none":
            control_accel[0] += 0.05 * swing_angle
        else:
            control_accel[0] += 0.03 * swing_comp

        noise_std = scenario["disturbance"]["sensor_noise_std"]["position_m"]
        control_accel[0] += random.gauss(0.0, noise_std)
        control_accel[1] += random.gauss(0.0, noise_std)

        drag_gain = scenario["vehicle"]["drag_coeff_linear"]
        damping = scenario["cables"]["damping_gain"]

        payload_accel = [
            control_accel[0] - drag_gain * payload_velocity[0] - 0.06 * wind[0],
            control_accel[1] - drag_gain * payload_velocity[1] - 0.06 * wind[1],
            control_accel[2] - gravity - drag_gain * payload_velocity[2],
        ]

        swing_accel = (
            -(1.35 + (0.7 if anti_swing_mode != "none" else 0.0)) * swing_angle
            - (0.14 + damping + (1.5 if anti_swing_mode != "none" else 0.0)) * swing_rate
            + 0.04 * wind[0]
            + (0.25 if anti_swing_mode == "none" else 0.0) * control_accel[0]
            - (0.6 if anti_swing_mode != "none" else 0.0) * swing_comp
            - 0.015 * control_accel[0]
        )

        swing_rate += swing_accel * dt
        swing_angle += swing_rate * dt

        payload_velocity = _vector_add(payload_velocity, _vector_scale(payload_accel, dt))
        payload_position = _vector_add(payload_position, _vector_scale(payload_velocity, dt))
        payload_position[2] = max(payload_position[2], 0.0)
        if payload_position[2] <= 0.0 and payload_velocity[2] < 0.0:
            payload_velocity[2] = 0.0

        required_vertical_force = payload_mass * (gravity + max(control_accel[2] - gravity, -gravity * 0.6))
        lateral_bias = [position_error[0], -position_error[1], -position_error[0], position_error[1]]
        tensions = allocate_tensions(
            vertical_force_n=required_vertical_force,
            cable_count=vehicle_count,
            min_tension_n=scenario["cables"]["min_tension_n"],
            max_tension_n=scenario["cables"]["max_tension_n"],
            lateral_bias=lateral_bias,
        )

        thrust_ratios = []
        energy_snapshot = 0.0
        for index in range(vehicle_count):
            fault_scale = _fault_scale(scenario["faults"], current_time, index + 1)
            vehicle_weight = vehicle_mass * gravity
            lateral_component = abs(control_accel[0]) + abs(control_accel[1])
            required_thrust = tensions[index] + vehicle_weight + 0.12 * lateral_component * vehicle_mass
            available_thrust = max_total_thrust * fault_scale
            thrust_ratio = min(required_thrust / max(available_thrust, 1e-6), 1.2)
            thrust_ratios.append(thrust_ratio)
            energy_snapshot += thrust_ratio ** 2 * scenario["vehicle"]["energy_proxy_gain"] * dt

        spacing = base_spacing - abs(swing_angle) * 0.18

        time_axis.append(current_time)
        payload_positions.append(list(payload_position))
        reference_positions.append(list(reference["position"]))
        swing_history.append(swing_angle)
        tension_history.append(tensions)
        thrust_history.append(thrust_ratios)
        spacing_history.append(spacing)
        energy_proxy_history.append(energy_snapshot)

        current_time += dt

    result = {
        "time": time_axis,
        "payload_position": payload_positions,
        "reference_position": reference_positions,
        "swing_angle_rad": swing_history,
        "tensions": tension_history,
        "vehicle_thrust_ratio": thrust_history,
        "formation_spacing_m": spacing_history,
        "energy_proxy": energy_proxy_history,
    }
    result["metrics"] = evaluate_metrics(result, scenario)
    return result
