"""Coordinator timing regressions, runnable without a Home Assistant install.

Load the coordinator and radiator sensor classes through AST extraction to omit
HA-only imports and service registration. Control, integration, publication,
sensor values, and thermal-model code run unchanged.
"""

from __future__ import annotations

import ast
import asyncio
import copy
from datetime import datetime, timedelta, timezone
import logging
import math
from pathlib import Path
import runpy
from types import SimpleNamespace
import unittest

from test_compensation import COMPENSATION_MODULE


ROOT = Path(__file__).resolve().parents[1]
THERMAL_MODELS = runpy.run_path(str(ROOT / "thermal_model.py"))
SimpleThermalModel = THERMAL_MODELS["SimpleThermalModel"]


def load_coordinator(clock):
    source = ast.parse((ROOT / "__init__.py").read_text())
    coordinator = next(
        node for node in source.body
        if isinstance(node, ast.ClassDef) and node.name == "HeatingSimulator"
    )
    module = ast.Module(
        body=[ast.ImportFrom(module="__future__", names=[ast.alias(name="annotations")], level=0), coordinator],
        type_ignores=[],
    )
    namespace = runpy.run_path(str(ROOT / "const.py"))
    for name in ("WetRadiatorModel", "R2C2RadiatorModel", "parse_valve_curve"):
        namespace[name] = THERMAL_MODELS[name]
    namespace.update(
        callback=lambda fn: fn,
        copy=copy,
        time=clock,
        timedelta=timedelta,
        math=math,
        dt_util=SimpleNamespace(
            utcnow=lambda: datetime.now(timezone.utc), parse_datetime=datetime.fromisoformat,
        ),
        async_track_time_interval=lambda hass, handler, interval: hass.track_interval(
            handler, interval
        ),
        async_track_state_change_event=lambda hass, ids, handler: hass.watch_states(ids),
        EVENT_HOMEASSISTANT_STOP="homeassistant_stop",
        _STORAGE_VERSION=1,
        _SAVE_DELAY_SECONDS=30,
        _LOGGER=logging.getLogger(__name__),
    )
    exec(compile(ast.fix_missing_locations(module), str(ROOT / "__init__.py"), "exec"), namespace)
    return namespace["HeatingSimulator"]


def load_radiator_sensors(sim):
    names = ("FlowTemperatureSensor", "ReturnTemperatureSensor", "RadiatorQInSensor")
    source = ast.parse((ROOT / "sensor.py").read_text())
    module = ast.Module(
        body=[node for node in source.body if isinstance(node, ast.ClassDef) and node.name in names],
        type_ignores=[],
    )

    class SensorBase:
        def __init__(self, sim, entry):
            self._sim = sim

    namespace = dict(
        _Base=SensorBase,
        SensorDeviceClass=SimpleNamespace(TEMPERATURE="temperature", POWER="power"),
        SensorStateClass=SimpleNamespace(MEASUREMENT="measurement"),
        UnitOfTemperature=SimpleNamespace(CELSIUS="°C"),
        UnitOfPower=SimpleNamespace(WATT="W"),
    )
    exec(compile(module, str(ROOT / "sensor.py"), "exec"), namespace)
    return tuple(namespace[name](sim, sim.entry) for name in names)


class CoordinatorModelFactoryTests(unittest.TestCase):
    def test_radiator_models_use_the_merged_curve_and_maximum_flow(self):
        coordinator = load_coordinator(None)
        simulator = coordinator.__new__(coordinator)
        for model_type in ("radiator", "r2c2_radiator"):
            simulator.model_type = model_type
            config = {
                "flow_rate_max_kg_s": 0.015,
                "valve_characteristic": "quick_opening",
                "valve_curve": "0:0, 7:0, 100:100",
            }
            for options, expected_fraction in (({}, 0.0), ({"valve_curve": ""}, 0.65)):
                with self.subTest(model=model_type, options=options):
                    model = simulator._build_model({**config, **options}, 20.0, 20.0)
                    model.set_power_fraction(0.05)
                    model.step(1.0)
                    self.assertAlmostEqual(
                        model.q_in_watts,
                        expected_fraction * 0.015 * THERMAL_MODELS["C_WATER"] * (70.0 - 20.0),
                    )


class CoordinatorTimingTests(unittest.TestCase):
    def make_simulator(self, interval=30):
        clock = SimpleNamespace(now=0.0)
        clock.monotonic = lambda: clock.now
        coordinator = load_coordinator(clock)
        sim = coordinator.__new__(coordinator)
        sim.model = SimpleThermalModel(
            heater_power_watts=2000.0,
            heat_loss_coeff=0.0,
            thermal_mass=10000.0,
            thermal_inertia_tau=0.0,
            initial_temp=20.0,
        )
        sim.update_interval = interval
        sim._last_update_time = 0.0
        sim.compensation = None
        sim.trv = None
        sim._next_compensation_time = None
        sim._sim_time_s = 0.0
        sim._pwm_on = False
        sim._listeners = []
        sim._control_listeners = []
        sim._ext_temp_profile = SimpleNamespace(enabled=False)
        sim._extra_heat = 0.0
        sim._occupancy_profile = SimpleNamespace(gain_at=lambda _: 0.0)
        sim._weather_profile = SimpleNamespace(wind_factor=1.0, rain_factor=1.0)
        sim._schedule_state_save = lambda: None
        return sim, clock

    def tick(self, sim, clock, when):
        clock.now = when
        # HA's wall-clock argument must not determine elapsed physics time.
        asyncio.run(sim._async_tick(None))

    def energy(self, sim):
        return (sim.model.temperature - 20.0) * sim.model.thermal_mass

    def test_fractional_pulses_have_equal_energy_at_every_offset_and_interval(self):
        for interval in (5, 10, 30):
            for start in (0.1, 7.2, 25.3, 35.7):
                with self.subTest(interval=interval, start=start):
                    sim, clock = self.make_simulator(interval)
                    publications = []
                    sim._listeners.append(lambda: publications.append(clock.now))
                    events = [(float(t), None) for t in range(interval, 61, interval)]
                    events.extend([(start, True), (start + 11.4, False)])
                    for when, state in sorted(events):
                        clock.now = when
                        if state is None:
                            self.tick(sim, clock, when)
                        else:
                            sim.set_pwm_switch(state)
                    self.assertAlmostEqual(self.energy(sim), 2000.0 * 11.4, places=7)
                    self.assertAlmostEqual(sim._sim_time_s, 60.0)
                    self.assertEqual(publications, list(range(interval, 61, interval)))

    def test_multiple_short_pulses_between_publications(self):
        sim, clock = self.make_simulator()
        for when, state in ((1.1, True), (1.2, False), (8.3, True), (8.5, False), (29.8, True), (29.9, False)):
            clock.now = when
            sim.set_pwm_switch(state)
        self.tick(sim, clock, 30.0)
        self.assertAlmostEqual(self.energy(sim), 800.0, places=7)

    def test_switch_edge_on_publication_boundary_is_independent_of_callback_order(self):
        for tick_first in (True, False):
            with self.subTest(tick_first=tick_first):
                sim, clock = self.make_simulator()
                clock.now = 30.0
                if tick_first:
                    self.tick(sim, clock, 30.0)
                    sim.set_pwm_switch(True)
                else:
                    sim.set_pwm_switch(True)
                    self.tick(sim, clock, 30.0)
                self.assertAlmostEqual(self.energy(sim), 0.0)
                clock.now = 40.0
                sim.set_pwm_switch(False)
                self.tick(sim, clock, 60.0)
                self.assertAlmostEqual(self.energy(sim), 20000.0, places=7)
                self.assertEqual(sim._sim_time_s, 60.0)

    def test_duplicate_commands_do_not_add_or_drop_time(self):
        sim, clock = self.make_simulator()
        for when, state in ((2.3, True), (2.3, True), (6.7, True), (13.7, False), (15.2, False)):
            clock.now = when
            sim.set_pwm_switch(state)
        self.tick(sim, clock, 30.0)
        self.tick(sim, clock, 30.0)
        self.assertAlmostEqual(self.energy(sim), 22800.0, places=7)
        self.assertAlmostEqual(sim._sim_time_s, 30.0)

    def test_reset_without_fields_returns_to_initial_temperature(self):
        for fields, expected in (({}, 19.0), ({"t_room": 12.0}, 12.0), ({"t_rad": 40.0}, 20.0)):
            with self.subTest(fields=fields):
                sim, _ = self.make_simulator()
                sim.config = {"initial_temperature": 19.0}
                sim.reset_model(**fields)
                self.assertEqual(sim.model.temperature, expected)

    def test_delayed_tick_uses_actual_elapsed_time(self):
        sim, clock = self.make_simulator()
        sim.set_pwm_switch(True)
        self.tick(sim, clock, 37.25)
        self.assertAlmostEqual(self.energy(sim), 74500.0, places=7)
        self.tick(sim, clock, 60.0)
        self.assertAlmostEqual(self.energy(sim), 120000.0, places=7)

    def test_equal_or_older_timestamp_cannot_rewind_physics_clock(self):
        sim, clock = self.make_simulator()
        sim.set_pwm_switch(True)
        sim._advance_to(10.5)
        sim._advance_to(10.5)
        sim._advance_to(5.0)
        self.assertEqual(sim._last_update_time, 10.5)
        sim._advance_to(20.0)
        self.assertAlmostEqual(self.energy(sim), 40000.0, places=7)
        self.assertEqual(sim._sim_time_s, 20.0)

    def check_preview(self, sim, clock, when):
        """A preview must equal what the simulation itself reaches, and leave it untouched."""
        def state():
            return (sim.model.to_state_dict(), sim.model.delivered_joules, sim._sim_time_s,
                    sim._last_update_time, sim._next_compensation_time)

        clock.now = when
        before = copy.deepcopy(state())
        preview = sim.model_now()
        self.assertEqual(state(), before)
        self.assertIsNot(preview, sim.model)
        sim._advance_to()
        self.assertNotEqual(state(), before)
        self.assertEqual(preview.to_state_dict(), sim.model.to_state_dict())
        self.assertEqual(preview.delivered_joules, sim.model.delivered_joules)

    def test_preview_follows_changed_disturbances(self):
        sim, clock = self.make_simulator(300)
        sim.model.heat_loss_coeff = 20.0
        clock.now = 60.0
        sim._advance_to()
        # None of these has reached the model yet.
        sim._weather_profile = SimpleNamespace(wind_factor=2.0, rain_factor=1.5)
        sim._occupancy_profile = SimpleNamespace(gain_at=lambda seconds: seconds)
        sim._extra_heat = 40.0
        sim._ext_temp_profile = SimpleNamespace(enabled=True, temperature_at=lambda seconds: -seconds / 10)
        self.check_preview(sim, clock, 120.0)
        self.assertEqual((sim.model.wind_factor, sim.model.internal_gain_watts), (2.0, 100.0))

    def test_linear_changes_integrate_previous_power(self):
        sim, clock = self.make_simulator()
        clock.now = 2.5
        sim.set_linear_power(25.0)
        clock.now = 12.5
        sim.set_linear_power(75.0)
        clock.now = 20.0
        sim.set_linear_power(0.0)
        self.tick(sim, clock, 30.0)
        self.assertAlmostEqual(self.energy(sim), 500.0 * 10 + 1500.0 * 7.5, places=7)

    def test_controls_update_immediately_but_sensors_wait_for_publication(self):
        sim, clock = self.make_simulator()
        controls, sensors = [], []
        sim.register_listener(lambda: controls.append((clock.now, sim.pwm_on)), control=True)
        sim.register_listener(lambda: sensors.append(clock.now))
        clock.now = 7.2
        sim.set_pwm_switch(True)
        self.assertEqual(controls, [(7.2, True)])
        self.assertEqual(sensors, [])
        clock.now = 18.6
        sim.set_pwm_switch(False)
        self.assertEqual(controls[-1], (18.6, False))
        self.assertEqual(sensors, [])
        self.tick(sim, clock, 30.0)
        self.assertEqual(sensors, [30.0])

    def test_inactive_clock_does_not_integrate_startup_or_downtime(self):
        sim, clock = self.make_simulator()
        sim._last_update_time = None
        clock.now = 500.0
        sim.set_pwm_switch(True)
        sim._advance_to()
        self.assertEqual(sim.model.temperature, 20.0)
        self.assertEqual(sim._sim_time_s, 0.0)
        self.assertIsNone(sim._last_update_time)

    def test_reset_does_not_replay_elapsed_pre_reset_time(self):
        sim, clock = self.make_simulator()
        sim.set_pwm_switch(True)
        clock.now = 12.5
        sim.reset_model(t_room=20.0)
        self.tick(sim, clock, 30.0)
        self.assertAlmostEqual(self.energy(sim), 2000.0 * 17.5, places=7)


class RadiatorCompensationTimingTests(unittest.TestCase):
    def make_simulator(self, mode, outdoor_profile=None, model_type="radiator"):
        clock = SimpleNamespace(now=0.0)
        clock.monotonic = lambda: clock.now
        coordinator = load_coordinator(clock)
        sim = coordinator.__new__(coordinator)
        sim.model_type = model_type
        sim.update_interval = 30
        sim.config = {"flow_temperature_entity": "sensor.supply"}
        model_class = {
            "radiator": "WetRadiatorModel",
            "r2c2_radiator": "R2C2RadiatorModel",
        }[model_type]
        sim.model = THERMAL_MODELS[model_class](
            initial_temp=20.0,
            initial_external_temp=20.0,
            flow_temperature=61.0,
        )
        sim.trv = None
        sim.compensation = COMPENSATION_MODULE.FlowCompensation.from_config({
            COMPENSATION_MODULE.CONF_COMPENSATION_MODE: mode,
            COMPENSATION_MODULE.CONF_WEATHER_COEFFICIENT: 1.0,
            COMPENSATION_MODULE.CONF_LOAD_COEFFICIENT: 8.0,
            COMPENSATION_MODULE.CONF_LOAD_BASE_TEMP: 40.0,
        })
        sim.compensation_result = None
        sim._manual_flow_temperature = 61.0
        sim._last_update_time = None
        sim._next_compensation_time = None
        sim._sim_time_s = 0.0
        sim._pwm_on = False
        sim._snapshot_restored = False
        sim._listeners = []
        sim._control_listeners = []
        sim._ext_temp_profile = SimpleNamespace(
            enabled=outdoor_profile is not None, temperature_at=outdoor_profile,
        )
        sim._extra_heat = 0.0
        sim._occupancy_profile = SimpleNamespace(gain_at=lambda _: 0.0)
        sim._weather_profile = SimpleNamespace(
            wind_factor=1.0, rain_factor=1.0, wind_speed_m_s=0.0, rain_intensity_fraction=0.0,
        )
        sim._schedule_state_save = lambda: None
        sim.entry = SimpleNamespace(entry_id="test")
        sim.hass = SimpleNamespace(
            bus=SimpleNamespace(async_listen_once=lambda *_: None),
            states={"sensor.supply": SimpleNamespace(state="65")},
            watched=[],
            intervals=[],
        )
        sim.hass.watch_states = sim.hass.watched.extend
        sim.hass.track_interval = lambda *args: sim.hass.intervals.append(args)
        return sim, clock

    def test_startup_publishes_first_compensated_supply(self):
        sim, _ = self.make_simulator("weather")
        published = []
        sim.register_listener(lambda: published.append(
            (sim.model.flow_temperature, sim.compensation_result.flow_temperature)
        ))
        asyncio.run(sim.async_start())
        self.assertEqual(published, [(30.0, 30.0)])

    def test_weather_samples_at_boundaries_even_when_callback_is_late(self):
        sim, clock = self.make_simulator("weather", outdoor_profile=lambda t: 20.0 - t / 2)
        asyncio.run(sim.async_start())
        self.assertEqual(sim.model.flow_temperature, 30.0)
        self.assertEqual(
            [interval.total_seconds() for _, interval in sim.hass.intervals],
            [10.0, 30.0],
        )
        applied = []
        set_flow = sim.model.set_flow_temperature

        def record_flow(value):
            applied.append(value)
            set_flow(value)

        sim.model.set_flow_temperature = record_flow
        for command_time in (3.0, 8.0, 11.0, 15.0):
            clock.now = command_time
            sim.set_linear_power(10.0)
        clock.now = 34.0
        asyncio.run(sim._async_compensation_tick(None))
        self.assertEqual(applied, [35.0, 40.0, 45.0])
        self.assertEqual(sim._last_update_time, 34.0)

    def test_water_sensors_agree_when_supply_changes_at_publication(self):
        for model_type in ("radiator", "r2c2_radiator"):
            for compensation_first in (False, True):
                with self.subTest(model_type=model_type, compensation_first=compensation_first):
                    sim, clock = self.make_simulator(
                        "weather",
                        outdoor_profile=lambda t: -20.0 if t < 30.0 else 20.0,
                        model_type=model_type,
                    )
                    asyncio.run(sim.async_start())
                    self.assertEqual(sim.model.flow_temperature, 70.0)
                    clock.now = 29.0
                    sim.set_linear_power(100.0)
                    sim.model.restore_radiator_temp(57.0)
                    sensors = load_radiator_sensors(sim)
                    published = []
                    sim.register_listener(
                        lambda: published.append(tuple(sensor.native_value for sensor in sensors))
                    )

                    clock.now = 30.0
                    if compensation_first:
                        asyncio.run(sim._async_compensation_tick(None))
                    asyncio.run(sim._async_tick(None))

                    [(supply, outlet, water_heat)] = published
                    self.assertEqual(supply, 30.0)
                    self.assertGreater(outlet, supply)
                    self.assertGreater(sim.model.q_in_watts, 0.0)
                    expected = sim.model.flow_rate_max * THERMAL_MODELS["C_WATER"] * (
                        supply - sim.model.return_temperature
                    )
                    self.assertEqual(water_heat, round(expected, 1))
                    self.assertEqual(sim.model.extra_state["q_in_watts"], water_heat)

    def test_preview_follows_flow_compensation(self):
        for model_type in ("radiator", "r2c2_radiator"):
            with self.subTest(model_type=model_type):
                sim, clock = self.make_simulator("weather", lambda seconds: 10.0 - seconds / 10, model_type)
                asyncio.run(sim.async_start())
                sim.set_linear_power(100.0)
                supply = sim.model.flow_temperature
                CoordinatorTimingTests.check_preview(self, sim, clock, clock.now + 35.0)
                self.assertGreater(sim.model.flow_temperature, supply)

    def test_load_target_on_boundary_applies_at_following_sample(self):
        sim, clock = self.make_simulator("load")
        asyncio.run(sim.async_start())
        self.assertEqual(sim.model.flow_temperature, 40.0)
        clock.now = 10.0
        sim.set_room_target_temperature(22.0)
        self.assertEqual(sim.model.flow_temperature, 40.0)
        clock.now = 20.0
        asyncio.run(sim._async_compensation_tick(None))
        self.assertEqual(sim.model.flow_temperature, 56.0)
        sim.reset_model(t_room=22.0)
        self.assertEqual(sim.model.flow_temperature, 40.0)

    def test_automatic_flow_preserves_manual_supply_and_room_target_in_snapshot(self):
        sim, _ = self.make_simulator("load")
        asyncio.run(sim.async_start())
        self.assertEqual(sim.hass.watched, [])
        sim.set_manual_flow_temperature(70.0)
        self.assertEqual(sim.model.flow_temperature, 40.0)
        sim.set_room_target_temperature(22.0)
        snap = sim._snapshot()
        self.assertEqual(snap["model"]["flow_temperature"], 61.0)
        self.assertEqual(snap["sim"]["room_target_temperature"], 22.0)

        async def load_snapshot():
            return snap

        restored, _ = self.make_simulator("disabled")
        restored._storage = SimpleNamespace(async_load=load_snapshot)
        asyncio.run(restored.async_restore_persisted_state())
        self.assertEqual(restored.model.flow_temperature, 61.0)
        self.assertEqual(restored.room_target_temperature, 22.0)
        asyncio.run(restored.async_start())
        self.assertEqual(restored.hass.watched, ["sensor.supply"])
        self.assertEqual(restored.model.flow_temperature, 65.0)

    def test_combined_flow_heats_only_when_valve_opens_in_both_models(self):
        for model_type in ("radiator", "r2c2_radiator"):
            with self.subTest(model_type=model_type):
                sim, clock = self.make_simulator(
                    "combined", outdoor_profile=lambda _: 5.0, model_type=model_type,
                )
                sim.set_room_target_temperature(21.0)
                asyncio.run(sim.async_start())
                self.assertEqual(sim.model.flow_temperature, 53.0)
                clock.now = 1.0
                sim.set_linear_power(100.0)
                self.assertEqual(sim.model.q_in_watts, 0.0)
                clock.now = 2.0
                sim._advance_to()
                self.assertGreater(sim.model.q_in_watts, 0.0)
                self.assertEqual(sim.model.flow_temperature, 53.0)


if __name__ == "__main__":
    unittest.main()
