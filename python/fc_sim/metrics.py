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

    dt_s = _sample_time(timeseries["time"])
    saturation_rate = sum(1 for snapshot in thrust_ratios for value in snapshot if value >= 0.999) / max(
        len(thrust_ratios) * len(thrust_ratios[0]), 1
    )
    saturated_frames = sum(1 for snapshot in thrust_ratios if any(value >= 0.999 for value in snapshot))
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

    min_tension = min(flat_tensions) if flat_tensions else float("nan")
    max_tension = max(flat_tensions) if flat_tensions else float("nan")
    min_allowed_tension = scenario["cables"].get("min_tension_n", -float("inf"))
    max_allowed_tension = scenario["cables"].get("max_tension_n", float("inf"))
    tension_violations = sum(
        1 for value in flat_tensions
        if value < min_allowed_tension - 1e-9 or value > max_allowed_tension + 1e-9
    )
    settling_time = _settling_time(timeseries["time"], errors)
    peak_thrust = max((value for snapshot in thrust_ratios for value in snapshot), default=float("nan"))
    mean_thrust = (
        sum(value for snapshot in thrust_ratios for value in snapshot) /
        max(len(thrust_ratios) * len(thrust_ratios[0]), 1)
    )

    return {
        "max_payload_tracking_error_m": max_error,
        "rms_payload_tracking_error_m": rms_error,
        "final_payload_tracking_error_m": final_error,
        "max_swing_deg": max_swing_deg,
        "terminal_swing_deg": terminal_swing_deg,
        "mean_swing_deg": mean_swing_deg,
        "final_altitude_m": final_altitude,
        "tension_balance_index": tension_balance_index,
        "vehicle_saturation_rate": saturation_rate,
        "peak_vehicle_thrust_ratio": peak_thrust,
        "mean_vehicle_thrust_ratio": mean_thrust,
        "vehicle_saturation_duration_s": saturated_frames * dt_s,
        "energy_proxy_total": sum(energy),
        "min_formation_spacing_m": min_spacing,
        "fault_resilient_completion": 1.0 if final_altitude > 0.8 else 0.0,
        "min_tension_n": min_tension,
        "max_tension_n": max_tension,
        "tension_violation_count": tension_violations,
        "settling_time_s": settling_time,
        "max_vehicle_attitude_error_deg": float("nan"),
        "max_vehicle_body_rate_rads": float("nan"),
        "max_uav_attitude_error_deg": float("nan"),
        "max_uav_body_rate_rads": float("nan"),
        "uav_thrust_command_rate_nps": float("nan"),
        "uav_thrust_saturation_ratio": saturation_rate,
        "uav_safety_limited_ratio": float("nan"),
        "uav_emergency_hold_ratio": 0.0,
        "min_uav_separation_m": float("nan"),
        "min_uav_payload_clearance_m": float("nan"),
        "cable_tension_saturation_duration_s": sum(
            1 for snapshot in tensions
            if any(value <= min_allowed_tension + 1e-9 or value >= max_allowed_tension - 1e-9 for value in snapshot)
        ) * dt_s,
        "min_obstacle_clearance_m": float("nan"),
        "reference_complete_time_s": timeseries["time"][-1] if timeseries["time"] else float("nan"),
        "terminal_settled": False,
        "terminal_settle_time_s": float("nan"),
        "max_payload_attitude_deg": float("nan"),
        "final_payload_error_m": final_error,
        "max_lateral_error_m": max_lateral,
        "tension_residual_rms_n": float("nan"),
        "disturbance_recovery_time_s": recovery_time,
    }


def _sample_time(time_axis):
    if len(time_axis) >= 2:
        return time_axis[1] - time_axis[0]
    return 0.0


def _settling_time(time_axis, errors):
    if not time_axis or not errors:
        return 0.0
    threshold = max(0.1, 0.05 * max(errors))
    for index, _ in enumerate(time_axis):
        if all(value <= threshold for value in errors[index:]):
            return time_axis[index]
    return time_axis[-1]
