"""Copying a real room from its history: the fit, what it refuses, and reading Home Assistant."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import importlib
import importlib.util
import math
from pathlib import Path
import random
import sys
import tempfile
import time
import unittest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

import room_fit as rf  # noqa: E402
import thermal_model  # noqa: E402

POWER = 1500.0
ROOM = rf.Room(air=6e5, walls=5e6, link=190.0, outside=30.0, leak=12.0, lag=120.0)
START = datetime(2026, 1, 12, tzinfo=timezone.utc).timestamp()
MINUTE, DAY = 60, 1440


def model(room: rf.Room, temperature: float) -> thermal_model.R2C2ThermalModel:
    result = thermal_model.R2C2ThermalModel(
        c_air=room.air, c_fabric=room.walls, r_fabric=1 / room.link, r_ext=1 / room.outside, r_inf=1 / room.leak,
        window_area=0.0, window_transmittance=0.0, heater_power_watts=POWER,
        initial_temp=temperature, thermal_inertia_tau=room.lag,
    )
    result.internal_gain_watts = room.extra_heat
    return result


def record(room=ROOM, days=4, seed=1, reached=lambda minute: 1.0, other=lambda minute: 0.0, cycle=10, night=17.0):
    """Simulate a room with a thermostat, and return minutes of heat and outdoor temperature, and sensor readings.

    `reached` is the share of the recorded heat that the room gets. `other` is heat nobody records.
    """
    rnd = random.Random(seed)
    simulated = model(room, 18.0)
    shown, reported, duty = 18.0, -99, 0.0
    heat, outdoor, readings = [], [], [(START, 18.0)]
    for minute in range(days * DAY):
        hour = minute / 60 % 24
        outside = 5 + 3 * math.cos((hour - 15) / 24 * 2 * math.pi) + 2 * math.sin(minute / DAY / 2.3)
        target = 20.0 if 6.5 <= hour < 22 else night
        if minute % cycle == 0:
            duty = min(1.0, max(0.0, 0.6 * (target - shown) + 0.012 * (target - outside)))
        on = minute % cycle < round(duty * cycle)
        simulated.set_external_temperature(outside)
        simulated.set_power_fraction(on * reached(minute))
        simulated.internal_gain_watts = room.extra_heat + other(minute)
        for _ in range(3):
            simulated.step(20)
        heat.append(POWER * on)
        outdoor.append(outside)
        value = round(simulated.t_air + rnd.gauss(0, 0.03), 1)
        if value != shown and minute - reported >= 1:  # like a sensor with 0.1 °C steps
            shown, reported = value, minute
            readings.append((START + (minute + 1) * MINUTE, value))
    return heat, outdoor, readings


def history(heat, outdoor, readings, step=120):
    count = len(heat) * MINUTE // step
    group = step // MINUTE

    def mean(values):
        parts = [values[i * group : (i + 1) * group] for i in range(count)]
        return [None if None in part else sum(part) / group for part in parts]

    return rf.History(
        START, step, mean(heat), mean(outdoor),
        rf.even_temperatures(readings, START, step, count), rf.reports(readings, START, step, count),
    )


class FitTest(unittest.TestCase):
    def assert_like(self, result, room=ROOM, within=0.12):
        found = result.rooms["likely"]["behaviour"]
        # The drop is compared for the power the fitted room needs, as the outdoor temperature is unknown here.
        expected = rf.behaviour(room, POWER, 5.0)
        self.assertAlmostEqual(found["rise_in_1h"] / expected["rise_in_1h"], 1, delta=within)
        drop = found["drop_in_3h"] / found["holding_watts"]
        self.assertAlmostEqual(drop / (expected["drop_in_3h"] / expected["holding_watts"]), 1, delta=within)

    def test_the_fitter_and_the_simulator_give_the_same_temperatures(self):
        room = rf.replace(ROOM, extra_heat=150.0)
        simulated = model(room, 18.0)
        heat = [POWER * (index % 40 >= 28) for index in range(720)]
        outdoor = [5 + math.sin(index / 100) for index in range(720)]
        expected = []
        for watts, outside in zip(heat, outdoor):
            simulated.set_power_fraction(watts / POWER)
            simulated.set_external_temperature(outside)
            total = 0.0
            for _ in range(30):
                before = simulated.t_air
                simulated.step(2)
                total += (before + simulated.t_air) / 2
            expected.append(total / 30)
        found = rf._respond(rf._transition(room, 60), heat, outdoor, air=18.0, walls=18.0, extra=150.0)
        self.assertLess(max(abs(a - b) for a, b in zip(expected, found)), 0.02)

    def test_a_sound_record_gives_a_room_that_behaves_the_same(self):
        began = time.process_time()
        result = rf.fit_room(history(*record()), POWER)
        self.assertLess(time.process_time() - began, 30)
        self.assertEqual((result.verdict, result.problems), (rf.GOOD, []))
        self.assert_like(result)
        self.assertLess(result.prediction["room"], result.prediction["no_change"])
        self.assertAlmostEqual(result.rooms["likely"]["behaviour"]["heater_lag_minutes"], 2, delta=1)

    def test_heat_nobody_recorded_is_found_and_the_response_stays_right(self):
        room = rf.replace(ROOM, extra_heat=250.0)
        result = rf.fit_room(history(*record(room)), POWER)
        self.assertNotEqual(result.verdict, rf.UNUSABLE)
        self.assert_like(result)

    def test_a_slow_heater_gives_a_slow_room(self):
        room = rf.replace(ROOM, lag=900.0)
        result = rf.fit_room(history(*record(room, cycle=30)), POWER)
        self.assertNotEqual(result.verdict, rf.UNUSABLE)
        self.assert_like(result, room)
        self.assertAlmostEqual(result.rooms["likely"]["behaviour"]["heater_lag_minutes"], 15, delta=5)

    def test_gaps_are_left_out(self):
        heat, outdoor, readings = record(days=5)
        for first, last in ((1700, 1760), (4000, 4500)):
            heat[first:last] = [None] * (last - first)
        result = rf.fit_room(history(heat, outdoor, readings), POWER)
        self.assertNotEqual(result.verdict, rf.UNUSABLE)
        self.assertAlmostEqual(result.used_hours, 120 - 560 / 60, delta=0.3)
        self.assert_like(result)

    def test_hourly_values_are_never_more_than_rough(self):
        heat, outdoor, readings = record(days=6)
        minutes = history(heat, outdoor, readings, step=60)
        hourly = rf.History(START, 3600, *(
            [sum(values[i : i + 60]) / 60 for i in range(0, len(values), 60)]
            for values in (minutes.heat, minutes.outdoor, minutes.room)
        ))
        result = rf.fit_room(hourly, POWER)
        self.assertEqual(result.verdict, rf.ROUGH)
        self.assert_like(result, within=0.35)

    def assert_refused(self, record_, reason, power=POWER):
        result = rf.fit_room(history(*record_), power)
        self.assertEqual((result.verdict, result.rooms), (rf.UNUSABLE, {}))
        self.assertIn(reason, " ".join(result.problems))

    def test_a_short_record_is_refused(self):
        self.assert_refused(record(days=1), "hours can be used")

    def test_a_heater_that_was_really_off_for_days_is_refused(self):
        self.assert_refused(record(days=5, reached=lambda minute: float(not DAY <= minute < 3 * DAY)), "in step")

    def test_a_heater_on_a_lower_setting_for_days_is_refused(self):
        self.assert_refused(record(days=5, reached=lambda minute: 0.35 if minute < 2 * DAY else 1.0), "in step")

    def test_a_heater_that_never_ran_is_refused(self):
        heat, outdoor, readings = record(days=3)
        self.assert_refused(([0.0] * len(heat), outdoor, readings), "at full power")

    def test_more_heat_than_the_power_allows_is_refused(self):
        heat, outdoor, readings = record(days=3)
        self.assert_refused((heat, outdoor, readings), "Check the power", power=POWER / 10)

    def test_hours_with_another_heater_are_left_out(self):
        other = lambda minute: 1500.0 if minute // DAY in (1, 2) and 1 <= minute / 60 % 24 < 3 else 0.0  # noqa: E731
        result = rf.fit_room(history(*record(other=other, night=12.0)), POWER)
        self.assertEqual(len(result.left_out), 2)
        self.assert_like(result)

    def test_readings_become_equal_steps(self):
        readings = [(0, 10.0), (100, 20.0), (200, None), (300, 30.0)]
        self.assertEqual(rf.even_temperatures(readings, 0, 50, 7), [12.5, 17.5, 20.0, 20.0, None, None, 30.0])
        self.assertEqual(rf.reports(readings, 0, 50, 7), [True, False, True, False, False, False, True])
        self.assertEqual(rf.even_heat([(0, 0.0), (25, 100.0), (100, None), (150, 0.0)], 0, 50, 4), [50.0, 100.0, None, 0.0])


@unittest.skipUnless(
    all(importlib.util.find_spec(name) for name in ("homeassistant", "sqlalchemy")), "needs homeassistant and its recorder"
)
class HomeAssistantTest(unittest.IsolatedAsyncioTestCase):
    """Reads a real recorder database, filled with a simulated room."""

    DAYS = 4

    async def asyncSetUp(self):
        from homeassistant import config_entries, loader
        from homeassistant.core import CoreState, HomeAssistant
        from homeassistant.helpers import device_registry, entity_registry, frame, recorder as recorder_helper
        from homeassistant.setup import async_setup_component

        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        components = Path(self.folder.name, "custom_components")
        components.mkdir()
        (components / "heating_simulator").symlink_to(REPO)
        for name in [name for name in sys.modules if name.split(".")[0] == "custom_components"]:
            del sys.modules[name]
        sys.path.insert(0, self.folder.name)
        self.addCleanup(sys.path.remove, self.folder.name)

        self.hass = HomeAssistant(self.folder.name)
        self.hass.config.skip_pip = True
        await self.hass.config.async_set_time_zone("UTC")
        loader.async_setup(self.hass)
        frame.async_setup(self.hass)
        self.hass.config_entries = config_entries.ConfigEntries(self.hass, {})
        await self.hass.config_entries.async_initialize()
        device_registry.async_setup(self.hass)
        await device_registry.async_load(self.hass)
        await entity_registry.async_load(self.hass)
        recorder_helper.async_initialize_recorder(self.hass)
        self.hass.set_state(CoreState.running)  # the recorder waits for this
        self.assertTrue(await async_setup_component(self.hass, "recorder", {"recorder": {
            "db_url": f"sqlite:///{self.folder.name}/history.db", "commit_interval": 1,
        }}))
        self.addAsyncCleanup(self.hass.async_stop, force=True)
        self.end = datetime.now(timezone.utc).replace(minute=0, second=0, microsecond=0)
        self.start = self.end - timedelta(days=self.DAYS)
        self.heat, self.outdoor, self.readings = record(days=self.DAYS)

    def at(self, moment: float) -> float:
        return self.start.timestamp() + moment

    async def fill(self, *, plug_away=(), room_unit="°C"):
        """Write the simulated history as states."""
        from homeassistant.components.recorder import get_instance

        convert = (lambda value: value * 9 / 5 + 32) if room_unit == "°F" else (lambda value: value)
        rows = [("sensor.room", self.at(moment - START), f"{convert(value):.2f}") for moment, value in self.readings]
        rows += [("sensor.outdoor", self.at(m * 60), f"{self.outdoor[m]:.2f}") for m in range(0, len(self.outdoor), 10)]
        before, energy = None, 0.0
        for minute, watts in enumerate(self.heat):
            state = "unavailable" if minute in plug_away else "on" if watts else "off"
            if state != before:
                rows.append(("switch.heater", self.at(minute * 60), state))
                rows.append(("sensor.power", self.at(minute * 60), state if state == "unavailable" else str(watts / 1000)))
                before = state
            energy += watts / 60000
            if watts:
                rows.append(("sensor.energy", self.at(minute * 60 + 60), f"{energy:.3f}"))
        attributes = {
            "sensor.room": {"unit_of_measurement": room_unit, "device_class": "temperature"},
            "sensor.outdoor": {"unit_of_measurement": "°C", "device_class": "temperature"},
            "sensor.power": {"unit_of_measurement": "kW", "device_class": "power"},
            "sensor.energy": {"unit_of_measurement": "kWh", "device_class": "energy"},
        }
        rows.append(("sensor.energy", self.at(0), "0"))
        # Each entity already had its first state when the period began.
        rows = [(entity_id, moment - (moment == self.at(0)), state) for entity_id, moment, state in rows]
        for entity_id, moment, state in sorted(rows, key=lambda row: row[1]):
            self.hass.states.async_set(entity_id, state, attributes.get(entity_id), timestamp=moment)
        await self.hass.async_block_till_done()
        await get_instance(self.hass).async_block_till_done()

    async def fit(self, heater, power: float | None = POWER, start=None):
        module = importlib.import_module("custom_components.heating_simulator.room_history")
        self.error = module.RoomHistoryError
        return await module.async_fit_room(
            self.hass, room="sensor.room", outdoor="sensor.outdoor", heater=heater,
            start=start or self.start, end=self.end, power=power,
        )

    def assert_like_the_room(self, rooms):
        found = rooms["likely"]["behaviour"]["rise_in_1h"]
        self.assertAlmostEqual(found / rf.behaviour(ROOM, POWER, 5.0)["rise_in_1h"], 1, delta=0.12)

    async def test_each_kind_of_heater_gives_the_same_room(self):
        await self.fill(plug_away=range(2000, 2100), room_unit="°F")
        for heater, power in (("switch.heater", POWER), ("sensor.power", None), ("sensor.energy", POWER)):
            with self.subTest(heater):
                result, read = await self.fit(heater, power)
                self.assertNotEqual(result.verdict, "not_usable", result.problems)
                self.assertEqual((read["source"], read["heater_power_watts"]), ("detailed history", 1500))
                self.assert_like_the_room(result.rooms)
                if heater != "sensor.energy":  # unavailable is a gap, not off
                    self.assertAlmostEqual(result.used_hours, 24 * self.DAYS - 100 / 60, delta=0.5)

    async def test_statistics_are_used_when_detailed_history_is_gone(self):
        from homeassistant.components.recorder import get_instance
        from homeassistant.components.recorder.models import StatisticMeanType
        from homeassistant.components.recorder.statistics import async_import_statistics

        for entity_id, unit in (("sensor.room", "°C"), ("sensor.outdoor", "°C"), ("sensor.energy", "kWh")):
            self.hass.states.async_set(entity_id, "20", {"unit_of_measurement": unit})
        room = rf.even_temperatures(self.readings, START, 60, len(self.heat))
        total = 0.0
        for entity_id, values, kind in (
            ("sensor.room", room, "temperature"), ("sensor.outdoor", self.outdoor, "temperature"),
            ("sensor.energy", self.heat, "energy"),
        ):
            rows = []
            for hour in range(self.DAYS * 24):
                part = values[hour * 60 : hour * 60 + 60]
                row = {"start": self.start + timedelta(hours=hour)}
                if kind == "energy":
                    total += sum(part) / 60000
                    row.update(state=total, sum=total)
                else:
                    row.update(mean=sum(part) / 60, min=min(part), max=max(part))
                rows.append(row)
            async_import_statistics(self.hass, {
                "mean_type": StatisticMeanType.NONE if kind == "energy" else StatisticMeanType.ARITHMETIC,
                "has_sum": kind == "energy", "name": None, "source": "recorder", "statistic_id": entity_id,
                "unit_class": kind, "unit_of_measurement": "kWh" if kind == "energy" else "°C",
            }, rows)
        await get_instance(self.hass).async_block_till_done()
        result, read = await self.fit("sensor.energy")
        self.assertEqual((read["source"], result.verdict), ("hourly statistics", "rough"), result.problems)
        found = result.rooms["likely"]["behaviour"]["rise_in_1h"]
        self.assertAlmostEqual(found / rf.behaviour(ROOM, POWER, 5.0)["rise_in_1h"], 1, delta=0.35)

    async def test_what_cannot_be_read_is_explained(self):
        await self.fill()
        self.hass.states.async_set("switch.new", "off")
        for heater, power, start, reason in (
            ("switch.heater", None, None, "Enter the power"),
            ("sensor.room", POWER, None, "is not a switch"),
            ("switch.nothing", POWER, None, "There is no entity"),
            ("switch.new", POWER, None, "enough history"),
            ("switch.heater", POWER, self.end - timedelta(hours=5), "at least 36 hours"),
            ("switch.heater", POWER, self.end - timedelta(days=60), "at most 31 days"),
        ):
            with self.subTest(reason), self.assertRaisesRegex(Exception, reason) as caught:
                await self.fit(heater, power, start)
            self.assertIsInstance(caught.exception, self.error)

    async def test_setup_creates_the_room_and_the_action_gives_the_same_answer(self):
        await self.fill()
        menu = await self.hass.config_entries.flow.async_init("heating_simulator", context={"source": "user"})
        self.assertIn("room_copy", menu["menu_options"])
        form = await self.hass.config_entries.flow.async_configure(menu["flow_id"], {"next_step_id": "room_copy"})
        entered = {
            "name": "Copy", "room": "sensor.room", "outdoor": "sensor.outdoor", "heater": "switch.heater",
            "start": f"{self.start:%Y-%m-%d %H:%M:%S}", "end": f"{self.end:%Y-%m-%d %H:%M:%S}",
        }
        form = await self.hass.config_entries.flow.async_configure(form["flow_id"], entered)
        self.assertEqual(form["errors"], {"base": "no_room_history"})
        self.assertIn("Enter the power", form["description_placeholders"]["problem"])
        form = await self.hass.config_entries.flow.async_configure(form["flow_id"], {**entered, "heater_power": POWER})
        self.assertEqual(form["step_id"], "room_copy_result", form.get("description_placeholders"))
        self.assertIn("Good copy", form["description_placeholders"]["summary"])
        created = await self.hass.config_entries.flow.async_configure(form["flow_id"], {"version": "likely"})
        self.assertEqual(created["type"], "create_entry")
        await self.hass.async_block_till_done()
        entry = created["result"]
        self.assertEqual((entry.title, entry.state.value), ("Copy", "loaded"))
        room = self.hass.data["heating_simulator"][entry.entry_id]
        self.assertEqual(room.model.c_air, entry.data["c_air"])

        # Setup registers the actions only when the frontend is there.
        importlib.import_module("custom_components.heating_simulator.actions").async_register_actions(self.hass)
        answer = await self.hass.services.async_call("heating_simulator", "fit_room", {
            "room": "sensor.room", "outdoor": "sensor.outdoor", "heater": "switch.heater", "power": POWER,
            "start": self.start.isoformat(), "end": self.end.isoformat(),
        }, blocking=True, return_response=True)
        settings = answer["rooms"]["likely"]["settings"]
        self.assertEqual({key: entry.data[key] for key in settings}, settings)
        self.assertEqual(len(self.hass.config_entries.async_entries("heating_simulator")), 1)


if __name__ == "__main__":
    unittest.main()
