"""Offline checks for the joint-limit and distance terms in the Orin teleop QP."""

import json
from pathlib import Path
import unittest

import numpy as np

from dexbot2_hardware.teleop import limit_clearance_speed, solve_velocity, velocity_bounds


ROOT = Path(__file__).resolve().parents[2]
CONFIG = json.loads((ROOT / 'config/teleop_dexbot2_bimanual.json').read_text())


class TeleopPenaltyTests(unittest.TestCase):
    def test_clearance_penalty_brakes_approach_without_halting_tangent_or_retreat(self):
        box = np.array([[-1., 1.]] * 3)
        rows = np.array([[3., 0., 0.]])
        jacobian = np.eye(3)
        posture = np.zeros(3)
        both = solve_velocity(jacobian, np.array([.5, .5, 0.]), posture, box, rows, .001, 0.)
        retreat = solve_velocity(jacobian, np.array([-.5, .5, 0.]), posture, box, rows, .001, 0.)
        np.testing.assert_allclose(both, [.5 / 10.001, .5 / 1.001, 0.], atol=1e-7)
        np.testing.assert_allclose(retreat, [-.5 / 1.001, .5 / 1.001, 0.], atol=1e-7)
        np.testing.assert_array_equal(solve_velocity(jacobian, posture, posture, box, rows, .001, 0.), posture)

    def test_measured_boundary_prohibits_outward_even_when_reference_has_clearance(self):
        low, high, _, _ = velocity_bounds(
            CONFIG, np.array([-1., -1., -1.]), np.array([1., 1., 1.]), np.full(3, .07),
            np.array([-.998, .998, 0.]), np.array([-.91, .91, 0.]),
            np.array([True, True, False]), .02)
        np.testing.assert_allclose(low, [0., -.07, 0.])
        np.testing.assert_allclose(high, [.07, 0., 0.])

    def test_clearance_speed_retains_tangent_motion_and_allows_retreat(self):
        low, high = np.full(3, -.5), np.full(3, .5)
        rows = np.array([[1., 0., 0.], [0., 0., -1.]])
        limits = np.array([.012, 0.])
        approaching = limit_clearance_speed(np.array([.4, .2, -.3]), low, high, rows, limits)
        retreating = limit_clearance_speed(np.array([-.4, .2, .3]), low, high, rows, limits)
        np.testing.assert_allclose(approaching, [.012, .2, 0.], atol=1e-12)
        np.testing.assert_array_equal(retreating, [-.4, .2, .3])

    def test_qp_reallocates_tracking_to_a_tangent_joint_at_the_clearance_boundary(self):
        jacobian = np.array([[1., 2.], [0., 1.]])
        target = np.array([.7, .2])
        bounds = np.array([[-1., 1.], [-1., 1.]])
        rows = np.array([[1., 0.]])
        limits = np.zeros(1)
        rate = solve_velocity(jacobian, target, np.zeros(2), bounds, np.zeros((0, 2)), 1e-6, 0.,
                              clearance_limits=(rows, limits))
        np.testing.assert_allclose(rate, [0., .32], atol=1e-5)

    def test_nullspace_posture_prefers_the_free_axis_without_pulling_the_tool(self):
        jacobian = np.array([[1., 0.]])
        rate = solve_velocity(jacobian, np.array([.3]), np.array([-.5, .4]), np.array([[-1., 1.]] * 2),
                              np.zeros((0, 2)), 1e-6, .065, posture_nullspace_damping=.015)
        np.testing.assert_allclose(rate, [.3, .4], atol=1e-5)


if __name__ == '__main__':
    unittest.main()
