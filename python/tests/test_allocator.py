import unittest

from fc_sim.control import allocate_tensions


class TensionAllocatorTests(unittest.TestCase):
    def test_allocator_respects_non_negative_bounds(self):
        tensions = allocate_tensions(
            vertical_force_n=1200.0,
            cable_count=4,
            min_tension_n=10.0,
            max_tension_n=400.0,
            lateral_bias=[0.2, -0.1, 0.15, -0.05],
        )

        self.assertEqual(len(tensions), 4)
        self.assertTrue(all(value >= 10.0 for value in tensions))
        self.assertTrue(all(value <= 400.0 for value in tensions))
        self.assertAlmostEqual(sum(tensions), 1200.0, places=6)


if __name__ == "__main__":
    unittest.main()
