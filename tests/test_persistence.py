"""Snapshot regressions, runnable without a Home Assistant install."""

from __future__ import annotations

import asyncio
from datetime import datetime, timedelta, timezone
from types import SimpleNamespace
import unittest

from test_timing import THERMAL_MODELS, load_coordinator

DAY = 86400.0
FULL_CONFIG = {
    "external_temperature_fixed": 5.0,
    "flow_temperature": 70.0,
    "solar_irradiance_fixed": 0.0,
    "weather_wind_speed_m_s": 0.0,
    "weather_rain_intensity": 0.0,
}


class FakeStore:
    def __init__(self, data=None):
        self.data = data
        self.delayed = []

    def async_delay_save(self, data_func, delay):
        self.delayed.append((data_func, delay))

    async def async_save(self, data):
        self.data = data

    async def async_load(self):
        return self.data


def make_simulator(config=None, *, stored=None, now=0.0):
    coordinator = load_coordinator(None)
    sim = coordinator.__new__(coordinator)
    sim.config = {**FULL_CONFIG, **(config or {})}
    sim.model_type = "r2c2_radiator"
    sim.model = THERMAL_MODELS["R2C2RadiatorModel"](
        flow_temperature=sim.config["flow_temperature"],
        initial_external_temp=sim.config["external_temperature_fixed"],
        initial_solar=sim.config["solar_irradiance_fixed"],
    )
    sim.compensation = None
    sim.trv = None
    sim._pwm_on = False
    sim._sim_time_s = now
    sim._save_pending = False
    sim._snapshot_restored = False
    sim._weather_profile = SimpleNamespace(
        wind_speed_m_s=sim.config["weather_wind_speed_m_s"],
        rain_intensity_fraction=sim.config["weather_rain_intensity"],
    )
    sim.entry = SimpleNamespace(entry_id="test")
    sim._storage = FakeStore(stored)
    return sim


def saved_with_live_overrides(config=None):
    sim = make_simulator(config)
    sim.model.t_air = 21.5
    sim.model.set_power_fraction(0.4)
    sim.model.external_temperature = 1.0
    sim.model.flow_temperature = 55.0
    sim.model.solar_irradiance = 200.0
    sim._weather_profile.wind_speed_m_s = 3.0
    sim._weather_profile.rain_intensity_fraction = 0.3
    return sim._snapshot()


def restore(config, stored, now=0.0):
    sim = make_simulator(config, stored=stored, now=now)
    asyncio.run(sim.async_restore_persisted_state())
    assert sim.snapshot_restored
    return sim


def inputs(sim):
    return {
        "external_temperature_fixed": sim.model.external_temperature,
        "flow_temperature": sim.model.flow_temperature,
        "solar_irradiance_fixed": sim.model.solar_irradiance,
        "weather_wind_speed_m_s": sim.wind_speed,
        "weather_rain_intensity": sim.rain_intensity,
    }


LIVE = dict(zip(FULL_CONFIG, (1.0, 55.0, 200.0, 3.0, 0.3)))


class SavedInputTests(unittest.TestCase):
    def test_unchanged_settings_keep_live_overrides(self):
        sim = restore({}, saved_with_live_overrides())
        self.assertEqual(inputs(sim), LIVE)

    def test_changed_setting_replaces_only_its_own_live_value(self):
        for key, value in zip(FULL_CONFIG, (-10.0, 45.0, 500.0, 10.0, 0.9)):
            with self.subTest(key=key):
                sim = restore({key: value}, saved_with_live_overrides())
                self.assertEqual(inputs(sim), {**LIVE, key: value})
                self.assertEqual(sim.model.t_air, 21.5)
                self.assertEqual(sim.power_percent, 40.0)

    def test_disabling_outdoor_profile_returns_to_fixed_temperature(self):
        stored = saved_with_live_overrides({"ext_temp_profile_enabled": True})
        sim = restore({"ext_temp_profile_enabled": False}, stored)
        self.assertEqual(sim.model.external_temperature, 5.0)

    def test_older_snapshot_uses_configured_inputs(self):
        stored = saved_with_live_overrides()
        del stored["inputs"]
        sim = restore({}, stored)
        self.assertEqual(inputs(sim), FULL_CONFIG)
        self.assertEqual(sim.model.t_air, 21.5)


class SaveScheduleTests(unittest.TestCase):
    def test_the_trv_keeps_its_settings(self):
        from trv import Trv

        before = make_simulator()
        before.trv = Trv(on=True, target=21.5, opening=35.0, closing=65.0, calling=True)
        after = make_simulator(stored=before._snapshot())
        after.trv = Trv()
        asyncio.run(after.async_restore_persisted_state())
        self.assertEqual(after.trv, before.trv)

    def test_repeated_requests_do_not_postpone_the_pending_save(self):
        sim = make_simulator()
        for temperature in (19.0, 20.0, 21.0):
            sim.model.t_air = temperature
            sim._schedule_state_save()
        self.assertEqual(len(sim._storage.delayed), 1)
        data_func, _ = sim._storage.delayed[0]
        self.assertEqual(data_func()["model"]["t_air"], 21.0)
        sim._schedule_state_save()
        self.assertEqual(len(sim._storage.delayed), 2)

    def test_immediate_save_allows_the_next_delayed_save(self):
        sim = make_simulator()
        sim._schedule_state_save()
        asyncio.run(sim.async_save_persisted_state())
        sim._schedule_state_save()
        self.assertEqual(len(sim._storage.delayed), 2)


class SimulatedClockTests(unittest.TestCase):
    def test_resume_uses_wall_time_and_counts_days(self):
        # saved simulated time, hours offline, time of day now, expected time
        hour = 3600.0
        for saved, offline, now, expected in (
            (3 * DAY + 10 * hour, 0.01, 10 * hour, 3 * DAY + 10 * hour),
            (3 * DAY + 10 * hour, 8, 18 * hour, 3 * DAY + 18 * hour),
            (3 * DAY + 23.9 * hour, 0.2, 0.1 * hour, 4 * DAY + 0.1 * hour),
            (3 * DAY + 10 * hour, 48, 10 * hour, 5 * DAY + 10 * hour),
            (1 * hour, 0.0, 23 * hour, 23 * hour),
        ):
            with self.subTest(saved=saved, offline=offline):
                stored = saved_with_live_overrides()
                stored["sim"]["sim_time_s"] = saved
                stored["saved_at"] = (
                    datetime.now(timezone.utc) - timedelta(hours=offline)
                ).isoformat()
                self.assertAlmostEqual(restore({}, stored, now)._sim_time_s, expected)


if __name__ == "__main__":
    unittest.main()
