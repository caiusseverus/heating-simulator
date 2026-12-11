"""Exercise the supply temperature control laws without Home Assistant."""

import importlib
from pathlib import Path
import sys
from types import ModuleType
import unittest


# Expose the pure Python modules through a package without running HA setup.
package = ModuleType("_heating_simulator_test")
package.__path__ = [str(Path(__file__).resolve().parents[1])]
sys.modules[package.__name__] = package
COMPENSATION_MODULE = importlib.import_module(".compensation", package.__name__)
FlowCompensation = COMPENSATION_MODULE.FlowCompensation
CompensationConfigError = COMPENSATION_MODULE.CompensationConfigError


class FlowCompensationTests(unittest.TestCase):
    def test_legacy_entries_default_to_disabled(self):
        control = FlowCompensation.from_config({})
        self.assertFalse(control.enabled)
        self.assertIsNone(control.calculate(5.0, 19.0))

    def test_weather_curve_pivot_and_coefficient_ignore_room_feedback(self):
        for coefficient, expected in ((1.0, 45.0), (1.4, 51.0), (2.0, 60.0)):
            with self.subTest(coefficient=coefficient):
                control = FlowCompensation.from_config({
                    "compensation_mode": "weather",
                    "weather_coefficient": coefficient,
                })
                self.assertEqual(control.calculate(20.0, 19.0).flow_temperature, 30.0)
                result = control.calculate(5.0, float("nan"))
                self.assertAlmostEqual(result.flow_temperature, expected)
                self.assertIsNone(result.room_error)
                self.assertEqual(result.load_adjustment, 0.0)

    def test_load_uses_holding_temperature_and_signed_room_error(self):
        control = FlowCompensation.from_config({"compensation_mode": "load"})
        for room, expected in ((19.0, 48.0), (20.0, 40.0), (21.0, 32.0)):
            with self.subTest(room=room):
                self.assertEqual(control.calculate(float("nan"), room).flow_temperature, expected)
        control.set_target_room_temperature(21.0)
        self.assertEqual(control.calculate(5.0, 20.0).flow_temperature, 48.0)

    def test_combined_clamps_sum_and_preserves_diagnostics(self):
        control = FlowCompensation.from_config({
            "compensation_mode": "combined",
            "compensation_max_flow_temperature": 55.0,
        })
        result = control.calculate(5.0, 19.0)
        self.assertEqual(result.base_temperature, 51.0)
        self.assertEqual(result.room_error, 1.0)
        self.assertEqual(result.load_adjustment, 8.0)
        self.assertEqual(result.raw_temperature, 59.0)
        self.assertEqual(result.flow_temperature, 55.0)
        self.assertTrue(result.limited)
        # A negative adjustment is applied before limiting the weather baseline.
        result = control.calculate(0.0, 21.0)
        self.assertEqual(result.flow_temperature, 50.0)
        self.assertFalse(result.limited)
        result = control.calculate(20.0, 21.0)
        self.assertEqual(result.raw_temperature, 22.0)
        self.assertEqual(result.flow_temperature, 25.0)

    def test_validation_identifies_invalid_fields(self):
        for field, invalid in (
            ("compensation_mode", "other"),
            ("weather_coefficient", -1.0),
            ("load_coefficient", float("nan")),
            ("load_base_temperature", float("inf")),
            ("load_base_temperature", 91.0),
            ("compensation_min_flow_temperature", None),
            ("compensation_min_flow_temperature", 19.0),
            ("compensation_max_flow_temperature", 20.0),
            ("compensation_max_flow_temperature", 91.0),
        ):
            with self.subTest(field=field), self.assertRaises(CompensationConfigError) as caught:
                FlowCompensation.from_config({field: invalid})
            self.assertEqual(caught.exception.field, field)

    def test_nonfinite_live_input_cannot_create_a_supply_command(self):
        control = FlowCompensation.from_config({"compensation_mode": "combined"})
        for outdoor, room in ((float("nan"), 20.0), (5.0, float("inf"))):
            with self.subTest(outdoor=outdoor, room=room), self.assertRaises(ValueError):
                control.calculate(outdoor, room)
        with self.assertRaises(ValueError):
            control.set_target_room_temperature(float("nan"))
        self.assertEqual(control.target_room_temperature, 20.0)


if __name__ == "__main__":
    unittest.main()
