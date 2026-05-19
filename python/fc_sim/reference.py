import math


def _interp_segment(start, end, ratio):
    return [start[i] + (end[i] - start[i]) * ratio for i in range(3)]


def generate_reference(reference_cfg, current_time_s, total_time_s):
    waypoints = reference_cfg["waypoints"]
    if len(waypoints) == 1:
        point = list(waypoints[0])
        return {"position": point, "velocity": [0.0, 0.0, 0.0], "yaw": 0.0}

    segment_count = len(waypoints) - 1
    normalized = 0.0 if total_time_s <= 0 else max(0.0, min(0.999999, current_time_s / total_time_s))
    phase = normalized * segment_count
    segment_index = min(segment_count - 1, int(phase))
    local_ratio = phase - segment_index

    p0 = waypoints[segment_index]
    p1 = waypoints[segment_index + 1]
    position = _interp_segment(p0, p1, local_ratio)
    velocity = [(p1[i] - p0[i]) / max(total_time_s / segment_count, 1e-6) for i in range(3)]

    yaw = 0.0
    if reference_cfg.get("heading_mode") == "path_tangent":
        yaw = math.atan2(velocity[1], velocity[0] + 1e-9)

    return {"position": position, "velocity": velocity, "yaw": yaw}
