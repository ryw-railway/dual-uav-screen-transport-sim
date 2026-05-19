import os
import unittest
import tempfile
import shutil
import json

from fc_sim.config import load_scenario


class ConfigLoaderTests(unittest.TestCase):
    def test_load_scenario_merges_vehicle_preset(self):
        root = os.path.abspath(
            os.path.join(os.path.dirname(__file__), "..", "..", "configs", "scenarios", "hover_lift_fc30.json")
        )

        scenario = load_scenario(root)

        self.assertEqual(scenario["vehicle"]["preset"], "fc30_public")
        self.assertIn("max_total_thrust_n", scenario["vehicle"])
        self.assertEqual(scenario["vehicle"]["count"], 4)

    def test_load_scenario_outside_configs_still_finds_project_presets(self):
        source = os.path.abspath(
            os.path.join(os.path.dirname(__file__), "..", "..", "configs", "scenarios", "hover_lift_fc30.json")
        )
        temp_dir = tempfile.mkdtemp(prefix="fc_sim_loader_")
        try:
            copied = os.path.join(temp_dir, "temp_hover.json")
            shutil.copyfile(source, copied)
            scenario = load_scenario(copied)
            self.assertEqual(scenario["vehicle"]["preset"], "fc30_public")
            self.assertEqual(scenario["vehicle"]["mass_kg"], 42.0)
        finally:
            shutil.rmtree(temp_dir)

    def test_expanded_temp_scenario_runs_without_preset_lookup(self):
        fixture = os.path.abspath(
            os.path.join(os.path.dirname(__file__), "fixtures", "temp_expanded_hover_fc30.json")
        )
        temp_dir = tempfile.mkdtemp(prefix="fc_sim_expanded_")
        try:
            copied = os.path.join(temp_dir, "matlab_temp_scenario.json")
            shutil.copyfile(fixture, copied)
            with open(copied, "r", encoding="utf-8") as handle:
                data = json.load(handle)
            data["vehicle"]["preset"] = "nonexistent_temp_preset"
            with open(copied, "w", encoding="utf-8") as handle:
                json.dump(data, handle, ensure_ascii=False, indent=2)

            scenario = load_scenario(copied)
            self.assertEqual(scenario["vehicle"]["preset"], "nonexistent_temp_preset")
            self.assertEqual(scenario["vehicle"]["max_total_thrust_n"], 1450.0)
        finally:
            shutil.rmtree(temp_dir)


if __name__ == "__main__":
    unittest.main()
