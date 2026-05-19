import argparse
import json
import os
import sys

SCRIPT_DIR = os.path.abspath(os.path.dirname(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from fc_sim.config import load_scenario
from fc_sim.io_utils import ensure_dir, write_manifest, write_metrics
from fc_sim.simulator import run_scenario


def main():
    parser = argparse.ArgumentParser(description="Run batch cooperative transport experiments.")
    parser.add_argument("--configs", nargs="+", required=True, help="Scenario JSON files.")
    parser.add_argument("--output", required=True, help="Batch output directory.")
    args = parser.parse_args()

    ensure_dir(args.output)

    summary = []
    for config_path in args.configs:
        scenario = load_scenario(config_path)
        result = run_scenario(scenario)
        run_name = scenario["meta"]["name"]
        run_dir = os.path.join(args.output, run_name)
        ensure_dir(run_dir)
        write_metrics(os.path.join(run_dir, "metrics.json"), result["metrics"])
        summary.append({"scenario": run_name, **result["metrics"]})

    write_manifest(os.path.join(args.output, "batch_manifest.json"), {"runs": summary})
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
