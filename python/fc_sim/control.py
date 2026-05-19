def allocate_tensions(vertical_force_n, cable_count, min_tension_n, max_tension_n, lateral_bias=None):
    if cable_count <= 0:
        raise ValueError("cable_count must be positive")

    if lateral_bias is None:
        lateral_bias = [0.0] * cable_count

    if len(lateral_bias) != cable_count:
        raise ValueError("lateral_bias length must match cable_count")

    base = vertical_force_n / cable_count
    bias_mean = sum(lateral_bias) / cable_count
    normalized = [value - bias_mean for value in lateral_bias]
    scale = min(base * 0.2, max_tension_n * 0.1)

    tensions = [base + scale * value for value in normalized]
    tensions = [max(min_tension_n, min(max_tension_n, value)) for value in tensions]

    deficit = vertical_force_n - sum(tensions)
    indices = list(range(cable_count))
    guard = 0
    while abs(deficit) > 1e-9 and guard < 1000:
        updated = False
        for index in indices:
            if deficit > 0:
                room = max_tension_n - tensions[index]
                delta = min(room, deficit)
            else:
                room = tensions[index] - min_tension_n
                delta = -min(room, -deficit)
            if abs(delta) > 0:
                tensions[index] += delta
                deficit -= delta
                updated = True
            if abs(deficit) <= 1e-9:
                break
        if not updated:
            raise ValueError("Unable to satisfy tension constraints")
        guard += 1

    return tensions


def anti_swing_compensate(angle_rad, angle_rate_rads, mode, gains):
    if mode == "none":
        return 0.0

    kp = float(gains.get("swing_kp", 0.0))
    kd = float(gains.get("swing_kd", 0.0))
    if mode == "lqr":
        command = -(1.8 * kp * angle_rad + 2.4 * kd * angle_rate_rads)
    else:
        command = -(2.0 * kp * angle_rad + 2.8 * kd * angle_rate_rads)

    if mode == "blf_like":
        barrier = max(0.1, 1.0 - min(abs(angle_rad) / 0.7, 0.95))
        command /= barrier

    return max(-3.0, min(3.0, command))
