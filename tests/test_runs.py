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
import threading
import unittest
import unittest.mock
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
        from homeassistant.helpers import entity_registry as er
        from types import MappingProxyType
        from homeassistant.config_entries import SOURCE_USER, ConfigEntry

        entry = ConfigEntry(
            domain="generic_thermostat", title="Lounge", data={}, version=1, minor_version=1, source=SOURCE_USER,
            unique_id=None, discovery_keys=MappingProxyType({}), subentries_data=None,
            options={"name": "Lounge", "heater": "switch.boiler", "target_sensor": "sensor.lounge",
                     "cold_tolerance": 0.5, "hot_tolerance": 0.2, "ac_mode": False},
        )
        self.hass.config_entries._entries[entry.entry_id] = entry
        er.async_get(self.hass).async_get_or_create("climate", "generic_thermostat", "lounge", config_entry=entry)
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

    async def test_only_the_plugin_with_the_algorithm_is_copied(self):
        thermostats = importlib.import_module("custom_components.heating_simulator.thermostats")
        original = self.add_generic()

        def add(entry_id, domain, **data):
            entry = copy.copy(original)
            for key, value in {"entry_id": entry_id, "domain": domain, "data": data, "options": {}}.items():
                object.__setattr__(entry, key, value)
            self.hass.config_entries._entries[entry_id] = entry
            return entry

        thermostat = add("vt", "versatile_thermostat", proportional_function="smartpi")
        add("smartpi", "vtherm_smartpi")
        add("other", "vtherm_smartpi", target_vtherm_unique_id="another thermostat")
        add("dashboard", "vtherm_dashboard")
        self.assertEqual([entry.entry_id for entry in thermostats._companions(self.hass, thermostat)], ["smartpi"])

    def add_over_climate(self, **changes):
        """Two TRVs in one room, as Versatile Thermostat stores them."""
        entry = copy.copy(self.add_generic())
        data = {
            "name": "Dining", "thermostat_type": "thermostat_over_climate", "proportional_function": "smartpi",
            "auto_regulation_mode": "auto_regulation_valve", "temperature_sensor_entity_id": "sensor.lounge",
            "last_seen_temperature_sensor_entity_id": "sensor.lounge_seen",
            "presence_sensor_entity_id": "input_boolean.occupied",
            "underlying_entity_ids": ["climate.trv_a", "climate.trv_b"],
            "opening_degree_entity_ids": ["number.a_open", "number.b_open"],
            "closing_degree_entity_ids": ["number.a_close", "number.b_close"],
            "sync_device_internal_temp": True, "sync_entity_ids": ["number.a_temp", "number.b_temp"], **changes,
        }
        values = {"entry_id": "dining", "domain": "versatile_thermostat", "title": "Dining", "data": data, "options": {}}
        for key, value in values.items():
            object.__setattr__(entry, key, value)
        self.hass.config_entries._entries["dining"] = entry
        return entry

    async def test_a_thermostat_that_sets_a_trv_valve_gets_a_simulated_trv(self):
        thermostats = importlib.import_module("custom_components.heating_simulator.thermostats")
        with unittest.mock.patch.object(thermostats, "_custom_folders", return_value={}):
            self.add_over_climate()
            copied = await thermostats.prepare(self.hass, {"source": "existing", "id": "dining"}, False)
            data = copied.thermostat["entries"][-1]["data"]
            self.assertTrue(copied.needs_trv)
            self.assertEqual(copied.thermostat["actuator"], "{room:power_input}")
            self.assertEqual(data["underlying_entity_ids"], ["{room:trv}"])
            self.assertEqual(data["opening_degree_entity_ids"], ["{room:trv_opening}"])
            self.assertEqual(data["closing_degree_entity_ids"], ["{room:trv_closing}"])
            self.assertEqual((data["sync_entity_ids"], data["sync_device_internal_temp"]), ([], False))
            self.assertNotIn("last_seen_temperature_sensor_entity_id", data)
            self.assertNotIn("presence_sensor_entity_id", data)

            self.add_over_climate(auto_regulation_mode="auto_regulation_medium")
            with self.assertRaisesRegex(thermostats.CopyError, "does not set its valve directly"):
                await thermostats.prepare(self.hass, {"source": "existing", "id": "dining"}, False)

    async def test_a_copied_room_leaves_its_trv_out_for_other_thermostats(self):
        from types import MappingProxyType
        from homeassistant.config_entries import SOURCE_USER, ConfigEntry

        profiles = importlib.import_module("custom_components.heating_simulator.profiles")
        room = ConfigEntry(
            domain="heating_simulator", title="Room", version=2, minor_version=1, source=SOURCE_USER, options={},
            data={**profiles.room_config("flat", "boiler_radiator"), "simulate_trv": True},
            unique_id=None, discovery_keys=MappingProxyType({}), subentries_data=None,
        )
        self.hass.config_entries._entries[room.entry_id] = room
        scenario, _ = await self.runs.build_scenario(self.hass, {**REQUEST, "room": {"entry_id": room.entry_id}})
        self.assertFalse(scenario["room"]["simulate_trv"])
        self.assertNotIn("room", scenario["variants"]["Default"])

    async def test_plugin_sensors_are_not_taken_for_the_room(self):
        thermostats = importlib.import_module("custom_components.heating_simulator.thermostats")
        thermostat = self.add_over_climate()
        plugin = copy.copy(thermostat)
        values = {
            "entry_id": "plugin", "domain": "vtherm_smartpi", "data": {},
            "options": {"smart_pi_water_sensor": "sensor.boiler", "smart_pi_water_curve": True,
                        "smart_pi_other_sensor": "sensor.loft", "target_vtherm_unique_id": "dining"},
        }
        for key, value in values.items():
            object.__setattr__(plugin, key, value)
        other = copy.copy(plugin)
        object.__setattr__(other, "entry_id", "other")
        object.__setattr__(other, "options", {"target_vtherm_unique_id": "kitchen"})
        self.hass.config_entries._entries["plugin"] = plugin
        self.hass.config_entries._entries["other"] = other
        for sensor in ("sensor.boiler", "sensor.loft"):
            self.hass.states.async_set(sensor, "45", {"unit_of_measurement": "°C"})
        from homeassistant.helpers import entity_registry as er
        er.async_get(self.hass).async_get_or_create("climate", "versatile_thermostat", "dining", config_entry=thermostat)

        listed = next(item for item in thermostats.existing(self.hass) if item["id"] == "dining")
        roles = {item["entity_id"]: item["role"] for item in listed["entities"]}
        self.assertEqual((roles["sensor.boiler"], roles["sensor.loft"]), ("water", "remove"))
        with unittest.mock.patch.object(thermostats, "_custom_folders", return_value={}):
            for electric, expected in (
                (False, {"smart_pi_water_sensor": "{room:flow_temperature}", "smart_pi_water_curve": True}),
                (True, {"smart_pi_water_curve": False}),
            ):
                copied = await thermostats.prepare(self.hass, {"source": "existing", "id": "dining"}, electric)
                plugins = [item for item in copied.thermostat["entries"] if item["domain"] == "vtherm_smartpi"]
                self.assertEqual([item["id"] for item in plugins], ["plugin"])
                self.assertEqual(plugins[0]["options"], {**expected, "target_vtherm_unique_id": "dining"})

    async def test_impossible_requests_are_explained(self):
        for change, message in (
            ({"learning_days": 1}, "more days"), ({"warm_until": "06:30"}, "different times"),
            ({"thermostats": REQUEST["thermostats"] * 2}, "different name"),
            ({"room": {"building": "castle", "heating": "electric"}}, "castle"),
            ({"thermostats": [{**REQUEST["thermostats"][0], "changes": "a: ["}]}, "YAML"),
        ):
            with self.subTest(message), self.assertRaisesRegex(self.runs.RunError, message):
                await self.runs.build_scenario(self.hass, {**REQUEST, **change})

    async def test_actions_run_a_comparison_and_explain_it(self):
        from homeassistant.exceptions import ServiceValidationError
        from homeassistant.util.yaml import load_yaml

        actions = importlib.import_module("custom_components.heating_simulator.actions")
        self.hass.data[self.runs.DATA_RUNS] = self.runs.RunManager(self.hass)
        actions.async_register_actions(self.hass)
        self.addCleanup(actions.async_remove_actions, self.hass)
        lounge = self.add_generic()
        # Settings of a plugin, named after the thermostat they are for.
        plugin = copy.copy(lounge)
        for key, value in {"entry_id": "plugin", "domain": "vtherm_smartpi"}.items():
            object.__setattr__(plugin, key, value)
        self.hass.config_entries._entries["plugin"] = plugin

        async def call(name, **data):
            return await self.hass.services.async_call(
                "heating_simulator", name, data, blocking=True, return_response=True
            )

        described = load_yaml(str(REPO / "services.yaml"))
        self.assertLessEqual(set(actions.ACTIONS), set(described))
        for name in actions.ACTIONS:
            schema = self.hass.services.async_services()["heating_simulator"][name].schema.schema
            self.assertEqual({str(key) for key in schema}, set(described[name].get("fields", {})), name)
        self.assertIn("start_comparison", (await call("get_agent_guide"))["guide"])
        self.assertIn("flat", [item["id"] for item in (await call("get_options"))["buildings"]])

        for data, message in (
            ({"thermostats": [{"use": "nothing"}]}, "No thermostats match"),
            ({"thermostats": [{"use": "generic"}], "days": 99}, "Invalid request"),
            ({"thermostats": [{"use": "generic", "code": {"generic_thermostat": "../.."}}]}, "not inside"),
        ):
            with self.subTest(message), self.assertRaisesRegex(ServiceValidationError, message):
                await call("start_comparison", **data)

        started = await call(
            "start_comparison", days=1, learning_days=0, repeats=1, debug=True, building="flat",
            targets=[{"hour": 6, "temperature": 20.5}], room_changes={"sensor_noise_std_dev": 0.02, "wrong": 1},
            thermostats=[{"use": "generic", "name": "A"}, {"use": "Lounge", "name": "B", "changes": {"cold_tolerance": 0.1}}],
        )
        self.assertEqual(len(started["warnings"]), 1)
        with self.assertRaisesRegex(ServiceValidationError, "still running"):
            await call("get_samples", thermostat="A")
        for _ in range(3):
            result = await call("get_comparison", run_id=started["run_id"], wait=30)
            if result["status"] != "running":
                break
        self.assertEqual(result["status"], "done", result["error"])
        self.assertEqual(set(result["scores"]), {"A", "B"})

        samples = await call("get_samples", thermostat="B", from_hour=5, to_hour=7, max_rows=5)
        self.assertEqual((samples["rows_found"], samples["rows_returned"]), (121, 5))
        self.assertEqual([samples["rows"][0][:2], samples["rows"][-1][:2]], [[5.0, 18.0], [7.0, 20.5]])
        listed = await call("get_debug_values", thermostat="B")
        self.assertEqual(listed["last_values"]["temperature"], 20.5)
        values = await call(
            "get_debug_values", thermostat="B", fields=["temperature", "missing", "old.temperature"], only_changes=True
        )
        self.assertEqual([row[1] for row in values["rows"]][-2:], [18.0, 20.5])
        self.assertEqual(values["fields_without_values"], {"missing": [], "old.temperature": ["temperature"]})
        log = await call("search_debug_log", thermostat="B", pattern="turning on", max_rows=2)
        self.assertEqual(log["lines_returned"], 2)
        with self.assertRaisesRegex(ServiceValidationError, "Choose from: A, B"):
            await call("get_samples", thermostat="C")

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
        processes, create = [], asyncio.create_subprocess_exec

        async def remember(*args, **kwargs):
            processes.append(await create(*args, **kwargs))
            return processes[-1]

        with unittest.mock.patch("asyncio.create_subprocess_exec", remember):
            run_id = await manager.async_start({**REQUEST, "days": 20, "debug": True})
            for _ in range(100):
                await asyncio.sleep(0.1)
                if processes:
                    break
        process, = processes
        await asyncio.sleep(3)
        await manager.async_cancel()
        self.assertEqual(manager.runs[0]["status"], "cancelled")
        self.assertIsNotNone(process.returncode)
        self.assertFalse((manager._folder / run_id / "debug").exists())
        self.assertIsNone(manager.debug_file(run_id))
        self.assertEqual(set(Path("/dev/shm").glob("heating_simulator_*")), before)

    async def test_a_run_cannot_be_deleted_before_its_files_are_written(self):
        manager = self.runs.RunManager(self.hass)
        pack, entered, leave = self.runs.pack_debug, threading.Event(), threading.Event()

        def slow_pack(folder):
            entered.set()
            leave.wait(30)
            return pack(folder)

        with unittest.mock.patch.object(self.runs, "pack_debug", slow_pack):
            run_id = await manager.async_start({**REQUEST, "debug": True})
            self.assertTrue(await asyncio.to_thread(entered.wait, 60))
            self.assertEqual(manager.runs[0]["status"], "running")
            with self.assertRaises(self.runs.RunError):
                await manager.async_delete(run_id)
            leave.set()
            await manager._task
        self.assertEqual(manager.runs[0]["status"], "done")
        self.assertTrue(manager.debug_file(run_id).is_file())
        await manager.async_delete(run_id)
        self.assertFalse(manager.folder(run_id).exists())

    async def test_a_result_that_cannot_be_saved_is_reported(self):
        manager = self.runs.RunManager(self.hass)
        write = manager._write_run

        async def execute(*_args):
            return {"status": "done", "summary": {}}

        def full_disk(folder, run):
            if run["status"] != "running":
                raise OSError(28, "No space left on device")
            write(folder, run)

        manager._execute, manager._write_run = execute, full_disk
        run_id = await manager.async_start(REQUEST)
        with self.assertLogs("custom_components.heating_simulator.runs", "ERROR"):
            await manager._task
        self.assertEqual(manager.runs[0]["status"], "failed")
        self.assertIn("No space left on device", manager.runs[0]["error"])
        await manager.async_delete(run_id)
        self.assertEqual(manager.runs, [])

    async def test_only_one_comparison_starts(self):
        manager = self.runs.RunManager(self.hass)
        started = await asyncio.gather(*(manager.async_start(REQUEST) for _ in range(3)), return_exceptions=True)
        self.assertEqual([type(item) for item in started].count(str), 1)
        self.assertEqual([type(item) for item in started].count(self.runs.RunError), 2)
        self.assertEqual(len(manager.runs), 1)
        await manager.async_cancel()
        # A request that cannot be prepared leaves the way free for the next one.
        with self.assertRaises(self.runs.RunError):
            await manager.async_start({**REQUEST, "learning_days": 1})
        await manager.async_start(REQUEST)
        await manager.async_cancel()

    async def test_stopping_before_the_runner_starts(self):
        before = set(Path("/dev/shm").glob("heating_simulator_*"))
        for place in ("files", "requirements"):
            with self.subTest(place=place):
                manager = self.runs.RunManager(self.hass)
                entered, leave = threading.Event(), threading.Event()
                make = Path.mkdir

                def slow_mkdir(path, *args, **kwargs):
                    make(path, *args, **kwargs)
                    entered.set()
                    leave.wait(10)

                async def slow_install(*_args):
                    entered.set()
                    await asyncio.sleep(10)

                patch = (
                    unittest.mock.patch.object(Path, "mkdir", slow_mkdir) if place == "files"
                    else unittest.mock.patch.object(self.runs, "async_process_requirements", slow_install)
                )
                with patch:
                    run_id = await manager.async_start(REQUEST)
                    await asyncio.to_thread(entered.wait, 10)
                    stops = [asyncio.create_task(manager.async_cancel()) for _ in range(2)]
                    await asyncio.sleep(0.1)
                    leave.set()
                    await asyncio.wait_for(asyncio.gather(*stops), 10)
                self.assertEqual(manager.runs[0]["status"], "cancelled")
                self.assertIn("finished", manager.runs[0])
                later = self.runs.RunManager(self.hass)
                await later.async_load()
                self.assertEqual(later._runs[run_id]["status"], "cancelled")
                self.assertEqual(set(Path("/dev/shm").glob("heating_simulator_*")), before)
                await manager.async_delete(run_id)
                self.assertEqual(manager.runs, [])

    async def test_stopping_while_a_request_is_prepared(self):
        manager = self.runs.RunManager(self.hass)
        build = self.runs.build_scenario

        async def slow_build(*args):
            await asyncio.sleep(0.2)
            return await build(*args)

        with unittest.mock.patch.object(self.runs, "build_scenario", slow_build):
            start = asyncio.create_task(manager.async_start(REQUEST))
            await asyncio.sleep(0.05)
            await manager.async_cancel()
            with self.assertRaises(self.runs.RunError):
                await start
        self.assertEqual(manager.runs, [])

    async def test_copied_lists_keep_repeated_values(self):
        thermostats = importlib.import_module("custom_components.heating_simulator.thermostats")
        roles = {"climate.one": "valve", "climate.two": "valve", "sensor.gone": thermostats.REMOVE}
        placeholder = thermostats.PLACEHOLDERS["valve"]
        self.assertEqual(
            thermostats._swap({
                "table": [0, 0, 1, 1, 2], "pairs": [[1, 1], [1, 1]], "flags": [1, True],
                "radiators": ["climate.one", "climate.two", "sensor.gone"],
                "details": [{"entity": "climate.one"}, {"entity": "climate.two"}],
            }, roles),
            {"table": [0, 0, 1, 1, 2], "pairs": [[1, 1], [1, 1]], "flags": [1, True],
             "radiators": [placeholder], "details": [{"entity": placeholder}]},
        )


if __name__ == "__main__":
    unittest.main()
