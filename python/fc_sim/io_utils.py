import csv
import json
import os


def ensure_dir(path):
    os.makedirs(path, exist_ok=True)


def write_metrics(path, metrics):
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(metrics, handle, ensure_ascii=False, indent=2)


def write_manifest(path, manifest):
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(manifest, handle, ensure_ascii=False, indent=2)


def write_timeseries_csv(path, result):
    rows = zip(
        result["time"],
        result["payload_position"],
        result["reference_position"],
        result["swing_angle_rad"],
        result["vehicle_thrust_ratio"],
        result["tensions"],
        result["formation_spacing_m"],
        result["energy_proxy"],
    )

    with open(path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            [
                "time_s",
                "payload_x_m",
                "payload_y_m",
                "payload_z_m",
                "reference_x_m",
                "reference_y_m",
                "reference_z_m",
                "swing_angle_rad",
                "thrust_ratio_v1",
                "thrust_ratio_v2",
                "thrust_ratio_v3",
                "thrust_ratio_v4",
                "tension_v1_n",
                "tension_v2_n",
                "tension_v3_n",
                "tension_v4_n",
                "formation_spacing_m",
                "energy_proxy",
            ]
        )
        for time_s, payload, reference, swing, ratios, tensions, spacing, energy in rows:
            writer.writerow([time_s, *payload, *reference, swing, *ratios, *tensions, spacing, energy])
