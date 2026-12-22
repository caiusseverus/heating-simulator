"""Water-side energy balance and valve timing in both radiator models."""

import json
from pathlib import Path
import runpy
import unittest


MODELS = runpy.run_path(str(Path(__file__).resolve().parents[1] / "thermal_model.py"))
RADIATORS = (MODELS["WetRadiatorModel"], MODELS["R2C2RadiatorModel"])


class RadiatorWaterTests(unittest.TestCase):
    def test_water_heat_exchange_and_outlet_temperature(self):
        for model in ("WetRadiatorModel", "R2C2RadiatorModel"):
            for supply, valve in ((30, 1), (70, 1), (30, 0)):
                with self.subTest(model=model, supply=supply, valve=valve):
                    radiator = MODELS[model](flow_temperature=supply)
                    radiator.restore_radiator_temp(55)
                    radiator.set_power_fraction(valve)
                    initial_return = radiator.return_temperature
                    self.assertEqual(initial_return, 55)
                    radiator.step(0.1)
                    water_heat = valve * radiator.flow_rate_max * MODELS["C_WATER"] * (supply - initial_return)
                    self.assertAlmostEqual(radiator.q_in_watts, water_heat)
                    self.assertAlmostEqual(
                        radiator.c_radiator * (radiator.t_rad - initial_return),
                        0.1 * (water_heat - radiator.q_out_watts),
                    )
                    # Supply water reaches the inlet end first.
                    if valve:
                        self.assertEqual(radiator.return_temperature > radiator.t_rad, supply < 55)

    def test_coarse_step_splits_at_valve_arrival(self):
        for model in RADIATORS:
            with self.subTest(model=model.__name__):
                coarse = model(pipe_delay=15.0, initial_external_temp=18.0)
                split = model(pipe_delay=15.0, initial_external_temp=18.0)
                coarse.set_power_fraction(1.0)
                split.set_power_fraction(1.0)

                coarse.step(60.0)
                split.step(15.0)
                self.assertEqual(split.t_rad, 18.0)
                self.assertGreater(split.current_water_heat_input, 0.0)
                split.step(45.0)

                self.assertGreater(coarse.t_rad, 18.0)
                self.assertAlmostEqual(coarse.t_rad, split.t_rad)
                self.assertAlmostEqual(coarse.temperature, split.temperature)

    def make_warm_pipe(self, model, delay=60.0):
        """Return a radiator whose pipe has just been flushed at full flow."""
        radiator = model(pipe_delay=delay, initial_external_temp=18.0)
        radiator.set_power_fraction(1.0)
        radiator.step(delay)
        self.assertGreater(radiator.current_water_heat_input, 0.0)
        return radiator

    def arrival_time(self, radiator, valve):
        radiator.set_power_fraction(valve)
        elapsed = 0.0
        while radiator.current_water_heat_input == 0.0:
            radiator.step(0.5)
            elapsed += 0.5
        return elapsed

    def test_closing_stops_flow_at_once(self):
        for model in RADIATORS:
            with self.subTest(model=model.__name__):
                radiator = self.make_warm_pipe(model)
                radiator.set_power_fraction(0.0)
                self.assertEqual(radiator.current_water_heat_input, 0.0)
                radiator.step(1.0)
                self.assertEqual(radiator.q_in_watts, 0.0)

    def test_flushing_a_cold_pipe_takes_longer_at_lower_flow(self):
        for model in RADIATORS:
            for valve, expected in ((1.0, 60.0), (0.5, 120.0)):
                with self.subTest(model=model.__name__, valve=valve):
                    radiator = model(pipe_delay=60.0, initial_external_temp=18.0)
                    self.assertAlmostEqual(self.arrival_time(radiator, valve), expected)

    def test_pause_length_sets_the_next_delay(self):
        for model in RADIATORS:
            for pause, low, high in ((0.0, 0.0, 0.0), (60.0, 3.0, 5.0), (7200.0, 59.0, 60.0)):
                with self.subTest(model=model.__name__, pause=pause):
                    radiator = self.make_warm_pipe(model)
                    radiator.set_power_fraction(0.0)
                    if pause:
                        radiator.step(pause)
                    self.assertTrue(low <= self.arrival_time(radiator, 1.0) <= high)

    def test_pulses_shorter_than_the_delay_still_deliver_heat(self):
        for model in RADIATORS:
            with self.subTest(model=model.__name__):
                radiator = model(pipe_delay=60.0, initial_external_temp=18.0)
                for _ in range(10):
                    radiator.set_power_fraction(1.0)
                    radiator.step(20.0)
                    radiator.set_power_fraction(0.0)
                    radiator.step(40.0)
                self.assertGreater(radiator.t_rad, 25.0)

    def test_snapshot_keeps_water_profile_and_flushing_progress(self):
        for model in RADIATORS:
            for elapsed in (20.0, 100.0):
                with self.subTest(model=model.__name__, elapsed=elapsed):
                    original = model(pipe_delay=60.0, initial_external_temp=18.0)
                    original.set_power_fraction(1.0)
                    original.step(elapsed)
                    restored = model(pipe_delay=60.0, initial_external_temp=18.0)
                    restored.from_state_dict(json.loads(json.dumps(original.to_state_dict())))
                    for radiator in (original, restored):
                        radiator.step(50.0)
                    self.assertGreater(restored.t_rad, 18.0)
                    self.assertAlmostEqual(restored.t_rad, original.t_rad)
                    self.assertAlmostEqual(restored.return_temperature, original.return_temperature)

    def test_older_snapshot_starts_uniform_with_pipe_matching_valve(self):
        for model in RADIATORS:
            for valve in (0.0, 1.0):
                with self.subTest(model=model.__name__, valve=valve):
                    restored = model(pipe_delay=60.0)
                    restored.from_state_dict({
                        "t_rad": 45.0, "valve_fraction": valve,
                        "pipe_delay_state": {"delay": 60.0, "position": valve, "pending": []},
                    })
                    self.assertAlmostEqual(restored.t_rad, 45.0)
                    self.assertEqual(restored.return_temperature, 45.0)
                    self.assertEqual(restored.current_water_heat_input > 0.0, valve > 0.0)


if __name__ == "__main__":
    unittest.main()
