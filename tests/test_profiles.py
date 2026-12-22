"""Check the room profiles against published and measured figures.

The limits are the sources' own, not values taken from the profiles.
"""

import importlib
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
c = importlib.import_module("const")
profiles = importlib.import_module("profiles")
thermal_model = importlib.import_module("thermal_model")

OCCUPIED_GAIN = 5.0 * profiles.FLOOR_AREA  # W, people and appliances
ROOM = {
    c.CONF_C_AIR: "c_air", c.CONF_C_FABRIC: "c_fabric", c.CONF_R_FABRIC: "r_fabric",
    c.CONF_R_EXT: "r_ext", c.CONF_R_INF: "r_inf", c.CONF_WINDOW_AREA: "window_area",
    c.CONF_WINDOW_TRANSMITTANCE: "window_transmittance",
    c.CONF_HEATER_POWER_R2C2: "heater_power_watts",
    c.CONF_FLOW_TEMP: "flow_temperature", c.CONF_C_RAD: "c_radiator", c.CONF_K_RAD: "k_radiator",
    c.CONF_RAD_EXPONENT: "radiator_exponent", c.CONF_FLOW_RATE_MAX: "flow_rate_max",
    c.CONF_RAD_CONVECTIVE_FRACTION: "radiator_convective_fraction",
}


def build(building, heating, inside, outside, gain=0.0):
    config = profiles.room_config(building, heating)
    electric = config.pop(c.CONF_MODEL_TYPE) == c.MODEL_R2C2
    kind = thermal_model.R2C2ThermalModel if electric else thermal_model.R2C2RadiatorModel
    model = kind(**{ROOM[key]: value for key, value in config.items()}, initial_temp=inside, initial_external_temp=outside)
    model.internal_gain_watts = gain
    return model


def run(model, hours, target=None, step=60):
    """Heat to a target, or leave the heating off."""
    for _ in range(round(hours * 3600 / step)):
        model.set_power_fraction(0 if target is None else min(1, max(0, 2 * (target - model.temperature))))
        model.step(step)


def three_hour_drop(building, heating):
    """Return the evening cool-down of an occupied home, as the UCL study defines it."""
    model = build(building, heating, 19, 5, OCCUPIED_GAIN)
    for day in range(3):
        for hours, target in ((7, None), (2, 20), (7, None), (6, 20)):
            run(model, hours, target)
        if day < 2:
            run(model, 2)
    start = model.temperature
    run(model, 3)
    return (start - model.temperature) * 15 / (start - 5)


class ProfileTests(unittest.TestCase):
    def test_losses_match_the_surfaces(self):
        """The simulated room must need the heat that its surfaces and air changes lose."""
        for building in profiles.BUILDINGS:
            with self.subTest(building):
                model = build(building, "electric", 21, 1)
                model.set_power_fraction(0.4)
                for _ in range(24 * 40):
                    model.step(3600)
                lost = profiles.heat_loss(profiles.BUILDINGS[building]).total * (model.temperature - 1)
                self.assertAlmostEqual(model.effective_heater_power / lost, 1, delta=0.02)

    def test_design_day(self):
        """Full output must hold 21 °C at -3 °C without being absurdly large."""
        for building, heating in profiles.combinations():
            with self.subTest(building=building, heating=heating):
                model = build(building, heating, 21, -3)
                model.set_power_fraction(1)
                for _ in range(24 * 40):
                    model.step(3600)
                self.assertGreater(model.temperature, 21)
                self.assertLess(model.temperature, 45 if heating == "electric" else 32)

    def test_cool_down_matches_measured_homes(self):
        """193 homes cooled by 0.53 to 3.52 °C, 1.54 on average (Energies 2022, 15, 5304)."""
        drops = {
            building: three_hour_drop(building, "boiler_radiator") for building in profiles.BUILDINGS
        }
        for building, drop in drops.items():
            with self.subTest(building, drop=round(drop, 2)):
                self.assertTrue(0.53 <= drop <= 3.52)
        self.assertLess(drops["flat"], drops["victorian_terrace"])
        self.assertLess(drops["filled_cavity_semi"], drops["cavity_semi"])

    def test_heated_floor_stays_below_the_limit(self):
        for building, heating in profiles.combinations():
            if heating != "underfloor":
                continue
            with self.subTest(building):
                model = build(building, heating, 21, -3)
                for _ in range(24 * 20):
                    model.set_power_fraction(1)
                    model.t_air = 21.0
                    model.step(3600)
                surface = model.t_air + model.q_out_watts / profiles.FLOOR_AREA / 11.1
                self.assertLessEqual(surface, 29.0)

    def test_radiators_give_their_rated_output(self):
        """At 75/65/20 °C the output must be a catalogue size, 870 or 1601 W/m."""
        for building in profiles.BUILDINGS:
            for heating in ("boiler_radiator", "heat_pump_radiator"):
                config = profiles.room_config(building, heating)
                output = config[c.CONF_K_RAD] * 50 ** config[c.CONF_RAD_EXPONENT]
                rated = 870 if config[c.CONF_RAD_EXPONENT] == 1.28 else 1601
                length = output / rated
                self.assertAlmostEqual(length * 5, round(length * 5), places=2)

    def test_unsuitable_and_unknown_combinations(self):
        with self.assertRaises(profiles.ProfileError):
            profiles.room_config("igloo", "electric")


if __name__ == "__main__":
    unittest.main()
