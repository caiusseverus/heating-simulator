"""Solver stability, accuracy and R2C2 calibration checks."""

from __future__ import annotations

import itertools
import math
from pathlib import Path
import runpy
import unittest


MODELS = runpy.run_path(str(Path(__file__).resolve().parents[1] / "thermal_model.py"))
Simple = MODELS["SimpleThermalModel"]
R2C2 = MODELS["R2C2ThermalModel"]
Radiator = MODELS["WetRadiatorModel"]
R2C2Radiator = MODELS["R2C2RadiatorModel"]
cooling_tau = MODELS["r2c2_cooling_tau"]
solve_r_ext = MODELS["solve_r_ext"]
CoolingTauError = MODELS["CoolingTauError"]

ROOM = dict(c_air=50_000.0, c_fabric=3_000_000.0, r_fabric=0.01, r_inf=0.067)


def advance(model, seconds, dt):
    for _ in range(round(seconds / dt)):
        model.step(dt)
    return model


class StabilityTests(unittest.TestCase):
    """Fast corners of the config-flow ranges, at the longest tick."""

    def assert_bounded(self, model, low, high):
        # Constant inputs must keep temperatures within physical limits.
        model.wind_factor = 39.0
        model.set_power_fraction(1.0)
        for _ in range(2):  # each tick is hundreds to thousands of sub-steps
            model.step(300.0)
            self.assertTrue(low <= model.temperature <= high, model.temperature)

    def test_simple(self):
        for mass, loss, lag in itertools.product((10_000.0, 60_000.0), (1.0, 2000.0), (0.0, 1.0)):
            with self.subTest(mass=mass, loss=loss, lag=lag):
                model = Simple(2000.0, loss, mass, lag)
                self.assert_bounded(model, 5.0 - 1e-6, 5.0 + 2000.0 / 39.0 + 13.0)

    def test_r2c2(self):
        for c_air, c_fabric, r_fabric, r_ext, r_inf in itertools.product(
            (1000.0, 50_000.0), (10_000.0,), (0.0001, 1.0), (0.0001, 50.0), (0.001, 10.0)
        ):
            with self.subTest(c_air=c_air, r_fabric=r_fabric, r_ext=r_ext, r_inf=r_inf):
                model = R2C2(2000.0, c_air, c_fabric, r_fabric, r_ext, r_inf)
                self.assert_bounded(model, 5.0 - 1e-6, 5.0 + 2000.0 * r_inf / 39.0 + 13.0)

    def test_radiators(self):
        for c_rad, k_rad, exponent, flow in itertools.product(
            (500.0, 10_000.0), (0.1, 500.0), (1.0, 2.0), (0.001, 1.0)
        ):
            settings = dict(
                c_radiator=c_rad, k_radiator=k_rad, radiator_exponent=exponent,
                flow_rate_max=flow, flow_temperature=90.0,
            )
            with self.subTest(**settings):
                self.assert_bounded(Radiator(c_room=1000.0, **settings), 5.0 - 1e-6, 90.0)
                self.assert_bounded(
                    R2C2Radiator(c_air=1000.0, c_fabric=10_000.0, r_fabric=1.0, **settings),
                    5.0 - 1e-6, 90.0,
                )


class AccuracyTests(unittest.TestCase):
    def test_simple_lag_pulse_energy_does_not_depend_on_tick(self):
        for lag, pulse, tick in ((60.0, 30.0, 60.0), (300.0, 180.0, 300.0), (60.0, 15.0, 10.0)):
            with self.subTest(lag=lag, pulse=pulse, tick=tick):
                model = Simple(2000.0, 0.0, 1e6, lag, initial_temp=20.0)
                model.set_power_fraction(1.0)
                model.step(pulse)
                model.set_power_fraction(0.0)
                advance(model, 7200.0, tick)
                self.assertAlmostEqual((model.temperature - 20.0) * 1e6 / (2000.0 * pulse), 1.0, places=6)

    def test_simple_matches_analytic_response(self):
        model = Simple(2000.0, 100.0, 60_000.0, initial_temp=18.0)
        model.set_power_fraction(1.0)
        model.step(300.0)
        self.assertAlmostEqual(model.temperature, 25.0 - 7.0 * math.exp(-0.5), places=9)

    def test_default_rooms_match_fine_steps(self):
        for factory in (R2C2, Radiator, R2C2Radiator):
            for tick in (10.0, 300.0):
                with self.subTest(model=factory.__name__, tick=tick):
                    coarse, fine = factory(), factory()
                    for model, dt in ((coarse, tick), (fine, 0.25)):
                        model.set_power_fraction(1.0)
                        advance(model, 1800.0, dt)
                    self.assertAlmostEqual(coarse.temperature, fine.temperature, delta=0.1)


def exact_output(k_rad, exponent, t_flow, t_room, flow):
    """Exact output of a radiator whose water cools continuously along its length.

    Solves m·c·dT/dx = −K·(T − T_room)^n from inlet to outlet in closed form.
    """
    conductance = flow * MODELS["C_WATER"]
    inlet = t_flow - t_room
    outlet = (inlet ** (1 - exponent) + (exponent - 1) * k_rad / conductance) ** (1 / (1 - exponent))
    return conductance * (inlet - outlet)


class RadiatorOutputTests(unittest.TestCase):
    def test_rated_output_at_75_65_20(self):
        rated = 10.0 * 50.0**1.3
        flow = rated / (MODELS["C_WATER"] * 10.0)
        output = MODELS["steady_radiator_output"](10.0, 1.3, 75.0, 20.0, flow)
        self.assertAlmostEqual(output / rated, 1.0, delta=0.02)
        self.assertAlmostEqual(75.0 - output / (flow * MODELS["C_WATER"]), 65.0, delta=0.2)

    def test_output_matches_continuous_solution(self):
        for supply in (35.0, 70.0):
            for flow in (0.002, 0.005, 0.015, 0.05):
                with self.subTest(supply=supply, flow=flow):
                    output = MODELS["steady_radiator_output"](10.0, 1.3, supply, 20.0, flow)
                    exact = exact_output(10.0, 1.3, supply, 20.0, flow)
                    self.assertAlmostEqual(output / exact, 1.0, delta=0.06)

    def test_simulation_settles_at_steady_output(self):
        for flow in (0.005, 0.05):
            with self.subTest(flow=flow):
                model = Radiator(flow_rate_max=flow, c_room=1e12, initial_temp=20.0, initial_external_temp=20.0)
                model.set_power_fraction(1.0)
                advance(model, 7200.0, 10.0)
                expected = MODELS["steady_radiator_output"](10.0, 1.3, 70.0, 20.0, flow)
                self.assertAlmostEqual(model.q_out_watts, expected, delta=0.5)
                self.assertAlmostEqual(model.q_in_watts, expected, delta=0.5)


class WeatherTests(unittest.TestCase):
    def test_wind_and_rain_act_on_separate_paths(self):
        for factory in (R2C2, R2C2Radiator):
            with self.subTest(model=factory.__name__):
                model = factory()
                calm = model.extra_state
                model.wind_factor, model.rain_factor = 2.0, 1.2
                windy = model.extra_state
                self.assertAlmostEqual(windy["infiltration_loss_w"] / calm["infiltration_loss_w"], 2.0, places=2)
                self.assertAlmostEqual(windy["fabric_loss_w"] / calm["fabric_loss_w"], 1.2, places=2)

    def test_single_loss_models_combine_both(self):
        for factory in (Simple, Radiator):
            with self.subTest(model=factory.__name__):
                model = factory()
                model.step(1.0)
                calm = model.heat_loss_rate
                model.wind_factor, model.rain_factor = 2.0, 1.2
                model.step(0.001)
                self.assertAlmostEqual(model.heat_loss_rate / calm, 2.4, places=2)


class CoolingCalibrationTests(unittest.TestCase):
    def test_solution_gives_requested_time_constant(self):
        for minutes in (60, 300, 1200, 3000):
            for c_air in (50_000.0, 350_000.0):
                with self.subTest(minutes=minutes, c_air=c_air):
                    room = {**ROOM, "c_air": c_air}
                    r_ext = solve_r_ext(minutes * 60.0, **room)
                    self.assertAlmostEqual(cooling_tau(r_ext=r_ext, **room) / 60.0, minutes, places=6)

    def test_simulated_room_cools_at_the_requested_rate(self):
        r_ext = solve_r_ext(300 * 60.0, **ROOM)
        model = R2C2(r_ext=r_ext, **ROOM, initial_temp=25.0, initial_external_temp=5.0)
        advance(model, 3600.0, 10.0)  # let the fast air response fade
        start = model.temperature - 5.0
        advance(model, 300 * 60.0, 10.0)
        self.assertAlmostEqual((model.temperature - 5.0) / start, math.exp(-1.0), delta=0.002)

    def test_unreachable_time_constant_reports_limits(self):
        for minutes in (1, 100_000):
            with self.subTest(minutes=minutes), self.assertRaises(CoolingTauError) as caught:
                solve_r_ext(minutes * 60.0, **ROOM)
            for limit in (caught.exception.min_tau, caught.exception.max_tau):
                solve_r_ext(limit, **ROOM)


if __name__ == "__main__":
    unittest.main()
