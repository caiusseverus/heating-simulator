"""Scoring, and a full run where Home Assistant is installed."""

import csv
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from simrunner.compare import summarise, table  # noqa: E402
from simrunner.score import score  # noqa: E402

CAN_RUN = all(importlib.util.find_spec(name) for name in ("homeassistant", "time_machine", "yaml"))


def rows(*pairs):
    """One sample a second, with 1 kWh and two changes in each."""
    return [
        {"elapsed_s": i, "target": target, "room_true": room, "energy_kwh": i + 1.0, "actuator_changes": 2 * (i + 1)}
        for i, (target, room) in enumerate(pairs)
    ]


class ScoreTests(unittest.TestCase):
    def test_error_and_band(self):
        result = score(rows((20, 19), (20, 19.6), (20, 20.4), (None, 5)))
        self.assertEqual(result["mean_abs_error_c"], 0.6)
        self.assertEqual(result["within_band_percent"], 66.7)
        self.assertEqual(result["overshoot_c"], 0.4)

    def test_cooling_to_a_lower_target_is_not_overshoot(self):
        self.assertEqual(score(rows((21, 20), (21, 21.2), (18, 21.1), (18, 18.5)))["overshoot_c"], 0.2)

    def test_warming_past_a_lowered_target_is_overshoot(self):
        self.assertEqual(score(rows((22, 17), (18, 17), (18, 19)))["overshoot_c"], 1.0)

    def test_no_target(self):
        self.assertIsNone(score(rows((None, 20)))["mean_abs_error_c"])

    def test_totals_start_from_zero(self):
        result = score(rows((20, 20), (20, 20)))
        self.assertEqual((result["energy_kwh"], result["actuator_changes"]), (2.0, 4))

    def test_early_samples_are_left_out(self):
        result = score(rows((20, 10), (20, 23), (20, 20.2), (20, 20.4)), after=2)
        self.assertEqual(result["mean_abs_error_c"], 0.3)
        self.assertEqual(result["overshoot_c"], 0.4)
        self.assertEqual((result["energy_kwh"], result["actuator_changes"]), (1.0, 2))


@unittest.skipUnless(importlib.util.find_spec("yaml"), "needs PyYAML")
class ScenarioTests(unittest.TestCase):
    def test_merge(self):
        from simrunner.scenario import ScenarioError, merge
        base = {"room": {"a": 1, "b": 2}, "entries": [{"id": "x", "data": {"p": 1, "q": 2}}, {"id": "y"}]}
        merged = merge(base, {"room": {"b": 3}, "entries": {"x": {"data": {"q": 5}}}})
        self.assertEqual(merged["room"], {"a": 1, "b": 3})
        self.assertEqual(merged["entries"], [{"id": "x", "data": {"p": 1, "q": 5}}, {"id": "y"}])
        self.assertEqual(base["entries"][0]["data"]["q"], 2)
        self.assertEqual(merge(base, {"entries": [{"id": "z"}]})["entries"], [{"id": "z"}])
        with self.assertRaises(ScenarioError):
            merge(base, {"entries": {"typo": {}}})

    def test_base_and_variants(self):
        from simrunner.scenario import ScenarioError, load, select, variant_names
        scenario = load(ROOT / "simrunner" / "scenarios" / "compare_generic_tolerance.yaml")
        self.assertEqual(variant_names(scenario), ["Tolerance 0.3", "Tolerance 0.1"])
        wide, narrow = (select(scenario, name) for name in variant_names(scenario))
        self.assertEqual(wide["thermostat"]["entries"][0]["options"]["cold_tolerance"], 0.3)
        self.assertEqual(narrow["thermostat"]["entries"][0]["options"]["cold_tolerance"], 0.1)
        self.assertEqual(narrow["room"]["thermal_mass"], 1500000)
        with self.assertRaises(ScenarioError):
            select(scenario, "typo")


class SummaryTests(unittest.TestCase):
    def test_ranges_and_failed_runs(self):
        good = {"within_band_percent": 90.0, "overshoot_c": None, "energy_kwh": 5.0, "actuator_changes": 7}
        summary = summarise([
            {"variant": "A", "repeat": 1, "mean_abs_error_c": 0.2, **good},
            {"variant": "B", "repeat": 1, "error": "broken"},
            {"variant": "A", "repeat": 2, "mean_abs_error_c": 0.4, **good},
        ])
        self.assertAlmostEqual(summary["A"]["mean_abs_error_c"]["mean"], 0.3)
        self.assertEqual(summary["B"]["runs"], 0)
        lines = table(summary).splitlines()
        self.assertIn("0.300 (0.200 to 0.400)", lines[1])
        self.assertEqual(lines[2].split(), ["B", "0", "-", "-", "-", "-", "-"])


@unittest.skipUnless(CAN_RUN, "needs homeassistant and time-machine")
class RunTests(unittest.TestCase):
    def test_day_is_fast_controlled_and_repeatable(self):
        scenario = ROOT / "simrunner" / "scenarios" / "generic_thermostat.yaml"
        with tempfile.TemporaryDirectory() as folder:
            files = [Path(folder) / name for name in ("a.csv", "b.csv")]
            runs = [
                subprocess.Popen(
                    [sys.executable, "-m", "simrunner", str(scenario), "--csv", str(file)],
                    cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                )
                for file in files
            ]
            summaries = [json.loads(run.communicate(timeout=60)[0]) for run in runs]
            self.assertEqual(files[0].read_text(), files[1].read_text())
            with files[0].open() as file:
                samples = list(csv.DictReader(file))
        self.assertEqual(len(samples), 1441)
        self.assertEqual(summaries[0]["simulated_h"], 24.0)
        self.assertLess(summaries[0]["overshoot_c"], 0.5)
        self.assertGreater(summaries[0]["actuator_changes"], 10)
        # Heat lost over the day must match the heat supplied, less what is stored.
        mean_room = sum(float(row["room_true"]) for row in samples) / len(samples)
        stored = 1_500_000 * (float(samples[-1]["room_true"]) - float(samples[0]["room_true"])) / 3.6e6
        self.assertAlmostEqual(summaries[0]["energy_kwh"], 50 * (mean_room - 5) * 24 / 1000 + stored, delta=0.1)

    def test_recording_more_often_does_not_change_the_run(self):
        """A quick room with slow updates, where one more step would switch the heater differently."""
        scenario = """
base: {root}/simrunner/scenarios/generic_thermostat.yaml
duration: 900s
record_every: {every}
room: {{update_interval_seconds: 300, thermal_inertia: 300, thermal_mass: 100000, heat_loss_coefficient: 100,
  heater_power_watts: 2000, external_temperature_fixed: 17}}
events:
  - {{at: 0, action: climate.set_hvac_mode, data: {{hvac_mode: heat}}}}
  - {{at: 0, action: climate.set_temperature, data: {{temperature: 18.65}}}}
"""
        samples = {}
        with tempfile.TemporaryDirectory() as folder:
            for every in (300, 60, 7):
                path = Path(folder, "often.yaml")
                path.write_text(scenario.format(root=ROOT, every=every))
                done = subprocess.run(
                    [sys.executable, "-m", "simrunner", str(path), "--csv", f"{folder}/often.csv"],
                    cwd=ROOT, capture_output=True, text=True, timeout=60,
                )
                self.assertEqual(done.returncode, 0, done.stderr[-2000:])
                with Path(folder, "often.csv").open() as file:
                    samples[every] = {float(row["elapsed_s"]): row for row in csv.DictReader(file)}
        for every, times in ((60, (300, 600, 900)), (7, (900,))):
            for time in times:
                for column in ("room_true", "energy_kwh"):
                    self.assertEqual(samples[every][time][column], samples[300][time][column])
        # Samples between two updates still show the room at that moment.
        self.assertNotEqual(samples[60][360]["room_true"], samples[60][300]["room_true"])

    def test_the_last_sample_is_at_the_requested_duration(self):
        for duration, times in ((75, [0, 60, 75]), (120, [0, 60, 120]), (20, [0, 20])):
            with self.subTest(duration=duration), tempfile.TemporaryDirectory() as folder:
                path = Path(folder, "short.yaml")
                path.write_text(f"base: {ROOT}/simrunner/scenarios/generic_thermostat.yaml\nduration: {duration}\n")
                done = subprocess.run(
                    [sys.executable, "-m", "simrunner", str(path), "--csv", f"{folder}/short.csv"],
                    cwd=ROOT, capture_output=True, text=True, timeout=60,
                )
                self.assertEqual(done.returncode, 0, done.stderr[-2000:])
                with Path(folder, "short.csv").open() as file:
                    samples = list(csv.DictReader(file))
                self.assertEqual([float(row["elapsed_s"]) for row in samples], times)

    def test_a_trv_heats_to_its_own_target_with_its_opening_degree(self):
        scenario = """
base: {folder}/generic_thermostat.yaml
duration: 12h
room: {{simulate_trv: true}}
thermostat: {{actuator: "{{room:power_input}}"}}
events:
  - {{at: 0, action: number.set_value, data: {{entity_id: "{{room:trv_opening}}", value: 60}}}}
  - {{at: 0, action: climate.set_temperature, data: {{entity_id: "{{room:trv}}", temperature: 19, hvac_mode: heat}}}}
  - {{at: 11h, action: climate.turn_off, data: {{entity_id: "{{room:trv}}"}}}}
"""
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder, "trv.yaml")
            path.write_text(scenario.format(folder=ROOT / "simrunner" / "scenarios"))
            done = subprocess.run(
                [sys.executable, "-m", "simrunner", str(path), "--csv", f"{folder}/trv.csv"],
                cwd=ROOT, capture_output=True, text=True, timeout=60,
            )
            self.assertEqual(done.returncode, 0, done.stderr[-2000:])
            with Path(folder, "trv.csv").open() as file:
                samples = list(csv.DictReader(file))
        self.assertNotIn("Error", done.stderr)
        self.assertEqual({float(row["actuator"]) for row in samples}, {0.0, 60.0})
        settled = [float(row["room_true"]) for row in samples[360:660]]
        self.assertGreater(min(settled), 18.75)
        self.assertLess(max(settled), 19.05)
        self.assertEqual({float(row["actuator"]) for row in samples[661:]}, {0.0})

    def test_comparison_matches_single_runs_and_reports_failures(self):
        scenario = """
base: {folder}/generic_thermostat.yaml
duration: 2h
variants:
  Good: {{}}
  Broken: {{thermostat: {{actuator: sensor.missing}}}}
"""
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "compare.yaml"
            path.write_text(scenario.format(folder=ROOT / "simrunner" / "scenarios"))
            command = [sys.executable, "-m", "simrunner", str(path)]
            both = subprocess.run(
                [*command, "--repeats", "2", "--json", "--csv", f"{folder}/all.csv"],
                cwd=ROOT, capture_output=True, text=True, timeout=60,
            )
            single = subprocess.run(
                [*command, "--variant", "Good", "--repeat", "2", "--csv", f"{folder}/one.csv"],
                cwd=ROOT, capture_output=True, text=True, timeout=60,
            )
            with open(f"{folder}/all.csv") as file:
                together = [row for row in csv.DictReader(file) if row["repeat"] == "2"]
            with open(f"{folder}/one.csv") as file:
                alone = list(csv.DictReader(file))
        self.assertEqual(both.returncode, 1)
        self.assertIn("Broken, repeat 1 failed: sensor.missing does not exist", both.stderr)
        self.assertEqual(json.loads(both.stdout)["summary"]["Good"]["runs"], 2)
        self.assertEqual(single.returncode, 0)
        self.assertEqual(together, [{"variant": "Good", "repeat": "2", **row} for row in alone])


if __name__ == "__main__":
    unittest.main()
