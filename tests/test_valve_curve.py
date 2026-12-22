"""Custom valve calibration regressions without Home Assistant dependencies."""

from pathlib import Path
import runpy
import unittest


MODULE = runpy.run_path(str(Path(__file__).resolve().parents[1] / "thermal_model.py"))
parse_valve_curve = MODULE["parse_valve_curve"]
C_WATER = MODULE["C_WATER"]
MODELS = (MODULE["WetRadiatorModel"], MODULE["R2C2RadiatorModel"])
EXAMPLE = "0:0, 7:0, 10:15, 15:50, 25:80, 100:100"
MAX_FLOW = 0.015
ROOM_TEMPERATURE = 20.0
SUPPLY_TEMPERATURE = 70.0


class ValveCurveParserTests(unittest.TestCase):
    def test_blank_uses_preset(self):
        for value in ("", " \t "):
            with self.subTest(value=value):
                self.assertIsNone(parse_valve_curve(value))

    def test_decimals_whitespace_and_flat_segments(self):
        self.assertEqual(
            parse_valve_curve(" 0 : 0, 7.5 : 0, 15 : 50.5, 100 : 100 "),
            ((0.0, 0.0), (0.075, 0.0), (0.15, 0.505), (1.0, 1.0)),
        )

    def test_invalid_curves(self):
        for value in (
            "0:0",
            "7:0, 100:100",
            "0:0, 99:100",
            "0:1, 100:100",
            "0:0, 100:99",
            "0:0, 7:0, 7:15, 100:100",
            "0:0, 15:0, 7:15, 100:100",
            "0:0, 7:20, 10:15, 100:100",
            "0:0, 7:101, 100:100",
            "0:0, -7:0, 100:100",
            "0:0, 7:-1, 100:100",
            "0:0, 7:nan, 100:100",
            "0:0, inf:7, 100:100",
            "0:0, seven:0, 100:100",
            "0:0, 7:0:0, 100:100",
            "0:0, 7, 100:100",
            "0:0, 100:100,",
        ):
            with self.subTest(value=value), self.assertRaises(ValueError):
                parse_valve_curve(value)


class RadiatorValveCurveTests(unittest.TestCase):
    def make_model(self, model_type, **kwargs):
        return model_type(
            initial_temp=ROOM_TEMPERATURE,
            flow_temperature=SUPPLY_TEMPERATURE,
            flow_rate_max=MAX_FLOW,
            **kwargs,
        )

    def test_custom_curve_overrides_either_preset(self):
        for model_type in MODELS:
            for preset in ("linear", "quick_opening"):
                for command, expected_flow in (
                    (0.07, 0.0),
                    (0.08, 0.00075),
                    (0.15, 0.0075),
                    (1.0, MAX_FLOW),
                ):
                    with self.subTest(model=model_type.__name__, preset=preset, command=command):
                        model = self.make_model(
                            model_type,
                            valve_characteristic=preset,
                            valve_curve=parse_valve_curve(EXAMPLE),
                        )
                        model.set_power_fraction(command)
                        model.step(1.0)
                        flow = model.q_in_watts / (C_WATER * (SUPPLY_TEMPERATURE - ROOM_TEMPERATURE))
                        self.assertAlmostEqual(flow, expected_flow)

    def test_legacy_presets_without_custom_curve(self):
        for model_type in MODELS:
            for preset, expected_fraction in (("linear", 0.05), ("quick_opening", 0.65)):
                with self.subTest(model=model_type.__name__, preset=preset):
                    model = self.make_model(model_type, valve_characteristic=preset)
                    model.set_power_fraction(0.05)
                    model.step(1.0)
                    self.assertAlmostEqual(
                        model.q_in_watts,
                        expected_fraction * MAX_FLOW * C_WATER * (SUPPLY_TEMPERATURE - ROOM_TEMPERATURE),
                    )

    def test_custom_curve_sets_flow_and_flushing_time(self):
        for model_type in MODELS:
            with self.subTest(model=model_type.__name__):
                model = self.make_model(model_type, valve_curve=parse_valve_curve(EXAMPLE), pipe_delay=2.0)
                model.set_power_fraction(0.15)
                for _ in range(4):  # half flow doubles the 2 s flush
                    model.step(1.0)
                    self.assertEqual(model.q_in_watts, 0.0)
                temperature_difference = SUPPLY_TEMPERATURE - model.return_temperature
                model.step(0.1)
                self.assertAlmostEqual(
                    model.q_in_watts,
                    0.0075 * C_WATER * temperature_difference,
                )

    def test_example_steady_state_heat_output_at_fixed_room_temperature(self):
        for model_type in MODELS:
            outputs = {}
            for command in (0.07, 0.10, 0.15, 0.25, 1.0):
                model = self.make_model(model_type, valve_curve=parse_valve_curve(EXAMPLE))
                model.set_power_fraction(command)
                for _ in range(360):
                    if hasattr(model, "t_air"):
                        model.t_air = ROOM_TEMPERATURE
                    else:
                        model.t_room = ROOM_TEMPERATURE
                    model.step(10.0)
                outputs[command] = model.q_out_watts
            # Fractions from the exact solution for water cooling along a radiator.
            for command, fraction in ((0.07, 0.0), (0.10, 0.357), (0.15, 0.778), (0.25, 0.935)):
                with self.subTest(model=model_type.__name__, command=command):
                    self.assertAlmostEqual(outputs[command] / outputs[1.0], fraction, delta=0.01)


if __name__ == "__main__":
    unittest.main()
