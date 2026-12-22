"""Copying thermostats and running comparisons for the page, inside a small Home Assistant."""

import asyncio
import copy
import gzip
import importlib
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
import zipfile

REPO = Path(__file__).resolve().parents[1]
CAN_RUN = all(importlib.util.find_spec(name) for name in ("homeassistant", "time_machine", "yaml"))

REQUEST = {
    "name": "Test", "room": {"building": "flat", "heating": "boiler_radiator"},
    "thermostats": [{"name": "Default", "source": "template", "id": "generic"}],
    "comfort": 21.0, "setback": 18.0, "warm_from": "06:30", "warm_until": "22:00",
    "outdoor_mean": 5.0, "outdoor_swing": 6.0, "days": 1, "learning_days": 0, "repeats": 1, "jobs": 1,
}


@unittest.skipUnless(CAN_RUN, "needs homeassistant and time-machine")
class RunsTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        from homeassistant import config_entries, loader
        from homeassistant.core import HomeAssistant
        from homeassistant.helpers import device_registry, entity_registry

        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        components = Path(self.folder.name, "custom_components")
        components.mkdir()
        (components / "heating_simulator").symlink_to(REPO)
        for name in [name for name in sys.modules if name.split(".")[0] == "custom_components"]:
            del sys.modules[name]
        sys.path.insert(0, self.folder.name)
        self.addCleanup(sys.path.remove, self.folder.name)
        self.runs = importlib.import_module("custom_components.heating_simulator.runs")

        self.hass = HomeAssistant(self.folder.name)
        self.hass.config.skip_pip = True
        loader.async_setup(self.hass)
        self.hass.config_entries = config_entries.ConfigEntries(self.hass, {})
        await self.hass.config_entries.async_initialize()
        device_registry.async_setup(self.hass)
        await device_registry.async_load(self.hass)
        await entity_registry.async_load(self.hass)
        self.addAsyncCleanup(self.hass.async_stop, force=True)

    def add_generic(self):
        from types import MappingProxyType
        from homeassistant.config_entries import SOURCE_USER, ConfigEntry

        entry = ConfigEntry(
            domain="generic_thermostat", title="Lounge", data={}, version=1, minor_version=1, source=SOURCE_USER,
            unique_id=None, discovery_keys=MappingProxyType({}), subentries_data=None,
            options={"name": "Lounge", "heater": "switch.boiler", "target_sensor": "sensor.lounge",
                     "cold_tolerance": 0.5, "hot_tolerance": 0.2, "ac_mode": False},
        )
        self.hass.config_entries._entries[entry.entry_id] = entry
        self.hass.states.async_set("sensor.lounge", "20", {"device_class": "temperature"})
        return entry

    async def test_a_copy_uses_simulated_entities_and_leaves_the_original_alone(self):
        entry = self.add_generic()
        before = copy.deepcopy(dict(entry.options))
        request = {**REQUEST, "thermostats": [{
            "name": "Copy", "source": "existing", "id": entry.entry_id, "changes": "cold_tolerance: 0.1\nmistyped: 1",
        }]}
        scenario, warnings = await self.runs.build_scenario(self.hass, request)
        options = scenario["variants"]["Copy"]["thermostat"]["entries"][-1]["options"]
        self.assertEqual(options["heater"], "{room:heater_switch}")
        self.assertEqual(options["target_sensor"], "{room:temperature}")
        self.assertEqual((options["cold_tolerance"], options["hot_tolerance"]), (0.1, 0.2))
        self.assertEqual(len(warnings), 1)
        self.assertIn("mistyped", warnings[0])
        self.assertEqual(dict(entry.options), before)

    async def test_a_changed_setting_applies_wherever_it_is_held(self):
        thermostats = importlib.import_module("custom_components.heating_simulator.thermostats")
        entries = [
            {"domain": "vtherm_smartpi", "data": {"deadband": 1}, "options": {"deadband": 2}},
            {"domain": "versatile_thermostat", "data": {"deadband": 3, "cycle_min": 5}, "options": {}},
        ]
        self.assertEqual(thermostats._change(entries, {"deadband": 9, "vtherm_smartpi": {"typo": 1}}), ["typo"])
        self.assertEqual([entries[0]["data"]["deadband"], entries[0]["options"]["deadband"]], [9, 9])
        self.assertEqual(entries[1]["data"], {"deadband": 9, "cycle_min": 5})

    async def test_impossible_requests_are_explained(self):
        for change, message in (
            ({"learning_days": 1}, "more days"), ({"warm_until": "06:30"}, "different times"),
            ({"thermostats": REQUEST["thermostats"] * 2}, "different name"),
            ({"room": {"building": "castle", "heating": "electric"}}, "castle"),
            ({"thermostats": [{**REQUEST["thermostats"][0], "changes": "a: ["}]}, "YAML"),
        ):
            with self.subTest(message), self.assertRaisesRegex(self.runs.RunError, message):
                await self.runs.build_scenario(self.hass, {**REQUEST, **change})

    async def _finish(self, manager):
        await asyncio.wait_for(asyncio.shield(manager._task), 90)

    async def test_run_is_stored_and_survives_a_restart(self):
        manager = self.runs.RunManager(self.hass)
        run_id = await manager.async_start({**REQUEST, "debug": True})
        with self.assertRaisesRegex(self.runs.RunError, "still running"):
            await manager.async_start(REQUEST)
        await self._finish(manager)
        self.assertEqual((manager.runs[0]["status"], manager.runs[0]["done"]), ("done", 1), manager.runs[0]["error"])
        later = self.runs.RunManager(self.hass)
        await later.async_load()
        self.assertGreater(later.runs[0]["summary"]["Default"]["energy_kwh"]["mean"], 1)
        series = await later.async_series(run_id)
        self.assertGreater(len(series["Default"]), 500)
        with zipfile.ZipFile(later.debug_file(run_id)) as archive:
            self.assertEqual(sorted(archive.namelist()), [
                "1-Default/repeat-1/log.txt.gz", "1-Default/repeat-1/states.jsonl.gz", "samples.csv", "scenario.yaml",
            ])
            lines = gzip.decompress(archive.read("1-Default/repeat-1/states.jsonl.gz")).decode().splitlines()
            log = gzip.decompress(archive.read("1-Default/repeat-1/log.txt.gz")).decode()
        states = [json.loads(line) for line in lines]
        self.assertEqual({state["entity_id"] for state in states}, {"climate.room_thermostat"})
        self.assertIn(21.0, [state["attributes"]["temperature"] for state in states])
        self.assertTrue(states[-1]["time"].startswith("2026-01-0"))
        self.assertGreater(states[-1]["elapsed_s"], 80_000)
        self.assertIn("generic_thermostat", log)
        self.assertIsNone(later.debug_file("../../secrets"))
        await later.async_delete(run_id)
        self.assertEqual(later.runs, [])

    async def test_stopping_leaves_nothing_behind(self):
        manager = self.runs.RunManager(self.hass)
        before = set(Path("/dev/shm").glob("heating_simulator_*"))
        run_id = await manager.async_start({**REQUEST, "days": 20, "debug": True})
        for _ in range(100):
            await asyncio.sleep(0.1)
            if manager._process:
                break
        process = manager._process
        await asyncio.sleep(3)
        await manager.async_cancel()
        self.assertEqual(manager.runs[0]["status"], "cancelled")
        self.assertIsNotNone(process.returncode)
        self.assertFalse((manager._folder / run_id / "debug").exists())
        self.assertIsNone(manager.debug_file(run_id))
        self.assertEqual(set(Path("/dev/shm").glob("heating_simulator_*")), before)


if __name__ == "__main__":
    unittest.main()
