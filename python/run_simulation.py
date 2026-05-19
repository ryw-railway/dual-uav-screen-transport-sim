import argparse
import json
import os
import sys

SCRIPT_DIR = os.path.abspath(os.path.dirname(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from fc_sim.config import load_scenario
from fc_sim.io_utils import ensure_dir, write_manifest, write_metrics, write_timeseries_csv
from fc_sim.simulator import run_scenario


def main():
    parser = argparse.ArgumentParser(description="Run four-UAV cooperative transport simulation.")
    parser.add_argument("--config", required=True, help="Path to scenario JSON file.")
    parser.add_argument("--output", required=True, help="Output directory.")
    args = parser.parse_args()

    scenario = load_scenario(args.config)
    result = run_scenario(scenario)

    ensure_dir(args.output)
    ensure_dir(os.path.join(args.output, "figures"))

    write_timeseries_csv(os.path.join(args.output, "timeseries.csv"), result)
    write_metrics(os.path.join(args.output, "metrics.json"), result["metrics"])
    write_manifest(
        os.path.join(args.output, "run_manifest.json"),
        {
            "scenario": scenario["meta"]["name"],
            "preset": scenario["vehicle"]["preset"],
            "output_dir": os.path.abspath(args.output),
            "metrics": result["metrics"],
        },
    )

    print(json.dumps(result["metrics"], ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
