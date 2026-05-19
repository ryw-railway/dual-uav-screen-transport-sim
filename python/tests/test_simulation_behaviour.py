import os
import unittest

from fc_sim.config import load_scenario
from fc_sim.simulator import run_scenario


class SimulationBehaviourTests(unittest.TestCase):
    def setUp(self):
        self.hover_path = os.path.abspath(
            os.path.join(os.path.dirname(__file__), "..", "..", "configs", "scenarios", "hover_lift_fc30.json")
        )

    def test_hover_scenario_reaches_positive_altitude(self):
        scenario = load_scenario(self.hover_path)
        result = run_scenario(scenario)

        self.assertGreater(result["metrics"]["final_altitude_m"], 1.0)
        self.assertLess(result["metrics"]["max_swing_deg"], 20.0)

    def test_anti_swing_controller_reduces_peak_swing(self):
        scenario = load_scenario(self.hover_path)
        with_control = run_scenario(scenario)

        scenario["controller"]["anti_swing_mode"] = "none"
        without_control = run_scenario(scenario)

        self.assertLess(
            with_control["metrics"]["mean_swing_deg"],
            without_control["metrics"]["mean_swing_deg"],
        )


if __name__ == "__main__":
    unittest.main()
