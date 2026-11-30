"""Independent arithmetic/constraint checks; no claim of vehicle performance."""
import itertools
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from allocation_candidates import (  # noqa: E402
    ROW_SCALE, bounded_ls, command_bounds, geometry, max_direction_scale,
    rank_projection, uniform_scaled,
)


class AllocationChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.document, cls.b = geometry()

    def test_source_identity_and_geometric_construction(self):
        self.assertEqual(self.document["input_sha256"],
                         "8ca3353b13bc8c8e222f825bc54e07870ecb40ce0f708237940b1337530275b0")
        for j, thruster in enumerate(self.document["thrusters"]):
            axis = np.asarray(thruster["unit_direction_cad"])
            moment = np.cross(thruster["lever_arm_from_datum_m"], axis)
            np.testing.assert_allclose(self.b[:, j], np.r_[axis, moment], atol=1e-14)

    def test_nominal_and_single_failure_ranks(self):
        self.assertEqual(rank_projection(self.b, np.zeros(6))["rank"], 6)
        ranks = [rank_projection(np.delete(self.b, j, axis=1), np.zeros(6))["rank"]
                 for j in range(7)]
        self.assertEqual(ranks, [5, 6, 6, 5, 5, 6, 6])

    def test_nonzero_rows_do_not_imply_independent_authority(self):
        failed = np.delete(self.b, 3, axis=1)  # part_07 lost
        self.assertTrue(np.all(np.max(np.abs(failed), axis=1) > 1e-6))
        self.assertEqual(rank_projection(failed, np.ones(6))["rank"], 5)

    def test_qr_svd_projection_for_all_128_availability_masks(self):
        want = np.array([.25, -.1, .3, .07, -.05, .08])
        for mask in range(128):
            live = [j for j in range(7) if not mask & (1 << j)]
            b = self.b[:, live]
            svd, qr = (rank_projection(b, want, driver=driver)
                       for driver in ("gelsd", "gelsy"))
            self.assertEqual(svd["rank"], qr["rank"])
            np.testing.assert_allclose(svd["achieved"], qr["achieved"], atol=1e-10)
            # The residual is orthogonal in the declared scaled metric.
            np.testing.assert_allclose((ROW_SCALE[:, None] * b).T @
                                       (ROW_SCALE * svd["residual"]), 0., atol=1e-10)

    def test_all_128_feasible_box_corners_are_reached(self):
        for u in itertools.product((-1., 1.), repeat=7):
            want = self.b @ u
            result = bounded_ls(self.b, want, -np.ones(7), np.ones(7))
            self.assertLess(result["scaled_error"], 1e-8)
            self.assertLess(result["kkt_violation"], 1e-9)
            self.assertLessEqual(np.max(np.abs(result["u"])), 1. + 1e-10)

    def test_nullspace_redundancy_can_avoid_uniform_scaling(self):
        known_feasible = np.array([-1., -1., 1., -1., -1., -1., -1.])
        want = self.b @ known_feasible
        baseline = uniform_scaled(self.b, want)
        self.assertLess(baseline["scale"], .67)
        oracle = max_direction_scale(self.b, want)
        self.assertAlmostEqual(oracle["scale"], 1., places=9)
        np.testing.assert_allclose(self.b @ oracle["u"], want, atol=1e-10)

    def test_asymmetric_bounds_and_disabled_stations(self):
        lower = np.array([-.40, -.50, -.45, 0., -.60, -.30, -.70])
        upper = np.array([.70, .80, .65, 0., .75, .60, .90])
        result = bounded_ls(self.b, np.array([3., -2., 1., -.6, .3, .4]), lower, upper)
        self.assertEqual(result["u"][3], 0.)
        self.assertTrue(np.all(result["u"] >= lower - 1e-10))
        self.assertTrue(np.all(result["u"] <= upper + 1e-10))
        self.assertLess(result["kkt_violation"], 1e-9)

    def test_slew_bounds_are_intersected_with_absolute_limits(self):
        previous = np.linspace(-.3, .3, 7)
        lo, hi = command_bounds(-np.ones(7), np.ones(7), previous,
                                np.full(7, 1.), np.full(7, 2.), .02)
        result = bounded_ls(self.b, np.array([2., 3., -2., .7, -.5, .4]), lo, hi)
        self.assertTrue(np.all(result["u"] - previous <= .04 + 1e-10))
        self.assertTrue(np.all(previous - result["u"] <= .02 + 1e-10))
        self.assertLess(result["kkt_violation"], 1e-9)

    def test_failed_command_is_zero_even_if_slew_would_retain_it(self):
        previous = np.full(7, .5)
        lo, hi = command_bounds(-np.ones(7), np.ones(7), previous,
                                np.ones(7), np.ones(7), .02, failed=(3,))
        self.assertEqual((lo[3], hi[3]), (0., 0.))

    def test_all_fixed_commands_report_unachieved_request(self):
        want = np.ones(6)
        result = bounded_ls(self.b, want, np.zeros(7), np.zeros(7))
        np.testing.assert_array_equal(result["u"], np.zeros(7))
        np.testing.assert_array_equal(result["residual"], want)

    def test_nonfinite_inputs_are_refused(self):
        for bad in (np.nan, np.inf, -np.inf):
            want = np.zeros(6); want[2] = bad
            with self.assertRaises(ValueError):
                bounded_ls(self.b, want, -np.ones(7), np.ones(7))
            b = self.b.copy(); b[2, 2] = bad
            with self.assertRaises(ValueError):
                rank_projection(b, np.zeros(6))

    def test_bad_bounds_rates_shapes_and_metrics_are_refused(self):
        with self.assertRaises(ValueError):
            bounded_ls(self.b, np.zeros(6), np.ones(7), -np.ones(7))
        with self.assertRaises(ValueError):
            rank_projection(self.b, np.zeros(5))
        with self.assertRaises(ValueError):
            rank_projection(self.b, np.zeros(6), scale=np.zeros(6))
        with self.assertRaises(ValueError):
            command_bounds(-np.ones(7), np.ones(7), np.zeros(7),
                           -np.ones(7), np.ones(7), .02)
        with self.assertRaises(ValueError):
            command_bounds(-np.ones(7), np.ones(7), np.full(7, 4.),
                           np.ones(7), np.ones(7), .02)

    def test_rank_threshold_is_explicit(self):
        b = np.diag([1., 1., 1., 1., 1., 1e-8])
        a = np.c_[b, b[:, 0]]
        self.assertEqual(rank_projection(a, np.ones(6), np.ones(6), rcond=1e-10)["rank"], 6)
        self.assertEqual(rank_projection(a, np.ones(6), np.ones(6), rcond=1e-6)["rank"], 5)


if __name__ == "__main__":
    unittest.main(verbosity=2)
