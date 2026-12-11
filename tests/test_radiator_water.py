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
                    self.assertEqual(radiator.return_temperature, radiator.t_rad)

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

    def test_fractional_pulse_survives_snapshot_restore(self):
        for model in RADIATORS:
            with self.subTest(model=model.__name__):
                original = model(pipe_delay=2.25, initial_external_temp=18.0)
                original.set_power_fraction(1.0)
                original.step(0.375)
                original.set_power_fraction(0.0)
                saved = json.loads(json.dumps(original.to_state_dict()))
                restored = model(pipe_delay=2.25, initial_external_temp=18.0)
                restored.from_state_dict(saved)

                original.step(2.625)
                restored.step(2.625)

                reference = model(initial_external_temp=18.0)
                reference.step(2.25)
                reference.set_power_fraction(1.0)
                reference.step(0.375)
                reference.set_power_fraction(0.0)
                reference.step(0.375)

                self.assertGreater(restored.t_rad, 18.0)
                self.assertAlmostEqual(restored.t_rad, reference.t_rad)
                self.assertAlmostEqual(restored.t_rad, original.t_rad)
                self.assertEqual(restored.current_water_heat_input, 0.0)

    def test_legacy_delay_snapshot_preserves_queue_and_fractional_phase(self):
        for model in RADIATORS:
            with self.subTest(model=model.__name__):
                restored = model(pipe_delay=3.0, initial_external_temp=18.0)
                restored.from_state_dict({
                    "valve_fraction": 0.0, "pipe_queue": [0.0, 1.0, 1.0], "pipe_accum": 0.25,
                })
                restored.step(0.5)
                self.assertEqual(restored.current_water_heat_input, 0.0)
                restored.step(0.25)
                self.assertEqual(restored.t_rad, 18.0)
                self.assertGreater(restored.current_water_heat_input, 0.0)
                restored.step(2.0)
                self.assertGreater(restored.t_rad, 18.0)
                self.assertEqual(restored.current_water_heat_input, 0.0)
