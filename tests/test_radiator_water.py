"""Water-side energy balance in both radiator models."""

from pathlib import Path
import runpy
import unittest


MODELS = runpy.run_path(str(Path(__file__).resolve().parents[1] / "thermal_model.py"))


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
