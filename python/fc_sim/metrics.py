import math


def evaluate_metrics(timeseries, scenario):
    payload_positions = timeseries["payload_position"]
    reference_positions = timeseries["reference_position"]
    swing = timeseries["swing_angle_rad"]
    tensions = timeseries["tensions"]
    thrust_ratios = timeseries["vehicle_thrust_ratio"]
    energy = timeseries["energy_proxy"]

    errors = []
    for actual, target in zip(payload_positions, reference_positions):
        dx = actual[0] - target[0]
        dy = actual[1] - target[1]
        dz = actual[2] - target[2]
        errors.append((dx * dx + dy * dy + dz * dz) ** 0.5)

    max_swing_deg = max(abs(value) for value in swing) * 180.0 / math.pi
    terminal_swing_deg = abs(swing[-1]) * 180.0 / math.pi
    mean_swing_deg = sum(abs(value) for value in swing) * 180.0 / math.pi / max(len(swing), 1)
    max_error = max(errors)
    rms_error = (sum(value * value for value in errors) / max(len(errors), 1)) ** 0.5
    final_altitude = payload_positions[-1][2]

    flat_tensions = [item for snapshot in tensions for item in snapshot]
    mean_tension = sum(flat_tensions) / max(len(flat_tensions), 1)
    variance = sum((value - mean_tension) ** 2 for value in flat_tensions) / max(len(flat_tensions), 1)
    tension_balance_index = 1.0 / (1.0 + variance ** 0.5 / max(mean_tension, 1e-6))

    saturation_rate = sum(1 for snapshot in thrust_ratios for value in snapshot if value >= 0.999) / max(
        len(thrust_ratios) * len(thrust_ratios[0]), 1
    )
    recovery_time = 0.0
    threshold = scenario["disturbance"].get("gust_schedule", [])
    if threshold:
        recovery_target = max_swing_deg * 0.35
        for time_s, swing_value in zip(timeseries["time"], swing):
            if abs(swing_value) * 180.0 / math.pi <= recovery_target:
                recovery_time = time_s
                break

    min_spacing = min(timeseries["formation_spacing_m"])

    final_error = errors[-1] if errors else float("nan")
    lateral_errors = [((actual[0] - target[0]) ** 2 + (actual[1] - target[1]) ** 2) ** 0.5
                      for actual, target in zip(payload_positions, reference_positions)]
    max_lateral = max(lateral_errors) if lateral_errors else float("nan")

    return {
        "max_payload_tracking_error_m": max_error,
        "rms_payload_tracking_error_m": rms_error,
        "max_swing_deg": max_swing_deg,
        "terminal_swing_deg": terminal_swing_deg,
        "mean_swing_deg": mean_swing_deg,
        "final_altitude_m": final_altitude,
        "tension_balance_index": tension_balance_index,
        "vehicle_saturation_rate": saturation_rate,
        "energy_proxy_total": sum(energy),
        "disturbance_recovery_time_s": recovery_time,
        "min_formation_spacing_m": min_spacing,
        "fault_resilient_completion": 1.0 if final_altitude > 0.8 else 0.0,
        "max_payload_attitude_deg": float("nan"),
        "final_payload_error_m": final_error,
        "max_lateral_error_m": max_lateral,
        "tension_residual_rms_n": float("nan"),
    }
