"""The heat a model reports must equal the heat its room received, whatever the tick length."""

import math
from pathlib import Path
import runpy
import unittest

MODELS = runpy.run_path(str(Path(__file__).resolve().parents[1] / "thermal_model.py"))
SEALED = 1e12  # °C/W: no heat leaves the room


class DeliveredHeatTests(unittest.TestCase):
    def check(self, make, stored):
        for tick in (10, 60, 300):
            with self.subTest(tick=tick):
                model = make()
                before = stored(model)
                # Warming up, then cooling down with the heater off.
                for power in (1.0, 0.0):
                    model.set_power_fraction(power)
                    for _ in range(600 // tick):
                        model.step(tick)
                    self.assertGreater(model.delivered_joules, 10_000)
                    self.assertAlmostEqual(model.delivered_joules / (stored(model) - before), 1, places=6)

    def test_simple_room_with_heater_inertia(self):
        self.check(
            lambda: MODELS["SimpleThermalModel"](heat_loss_coeff=0, thermal_mass=1e6, thermal_inertia_tau=300),
            lambda model: 1e6 * model.temperature,
        )

    def test_inertia_matches_the_exact_solution(self):
        model = MODELS["SimpleThermalModel"](heater_power_watts=1000, thermal_inertia_tau=300)
        model.set_power_fraction(1.0)
        model.step(300)
        self.assertAlmostEqual(model.delivered_joules, 1000 * 300 * math.exp(-1))

    def test_r2c2_room(self):
        self.check(
            lambda: MODELS["R2C2ThermalModel"](r_ext=SEALED, r_inf=SEALED),
            lambda model: model.c_air * model.t_air + model.c_fabric * model.t_fabric,
        )

    def test_radiator_room(self):
        self.check(
            lambda: MODELS["WetRadiatorModel"](heat_loss_coeff=0, pipe_delay=15),
            lambda model: model.c_room * model.t_room,
        )

    def test_r2c2_radiator_room(self):
        self.check(
            lambda: MODELS["R2C2RadiatorModel"](r_ext=SEALED, r_inf=SEALED, pipe_delay=15),
            lambda model: model.c_air * model.t_air + model.c_fabric * model.t_fabric,
        )


if __name__ == "__main__":
    unittest.main()
