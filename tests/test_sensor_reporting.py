"""Room sensor reporting rules, runnable without a Home Assistant install."""

from __future__ import annotations

import ast
from pathlib import Path
import random
import runpy
from types import SimpleNamespace
import unittest


ROOT = Path(__file__).resolve().parents[1]


def make_sensor(clock, **config):
    """Build the real TemperatureSensor on a stub entity base that counts writes."""
    source = ast.parse((ROOT / "sensor.py").read_text())
    body = [
        node for node in source.body
        if (isinstance(node, ast.ClassDef) and node.name == "TemperatureSensor")
        or (isinstance(node, ast.Assign) and node.targets[0].id == "_DELTA_TOLERANCE")
    ]
    future = ast.ImportFrom(module="__future__", names=[ast.alias(name="annotations")], level=0)

    class Base:
        def __init__(self, sim, entry):
            self._sim = sim
            self.writes = []

        def async_write_ha_state(self):
            self.writes.append((clock.now, self.native_value))

    namespace = runpy.run_path(str(ROOT / "const.py"))
    namespace.update(
        _Base=Base,
        callback=lambda fn: fn,
        random=random,
        time=SimpleNamespace(monotonic=lambda: clock.now),
        SensorDeviceClass=SimpleNamespace(TEMPERATURE="temperature"),
        SensorStateClass=SimpleNamespace(MEASUREMENT="measurement"),
        UnitOfTemperature=SimpleNamespace(CELSIUS="°C"),
    )
    module = ast.fix_missing_locations(ast.Module(body=[future, *body], type_ignores=[]))
    exec(compile(module, str(ROOT / "sensor.py"), "exec"), namespace)
    entry = SimpleNamespace(entry_id="test", data=config, options={})
    sim = SimpleNamespace(
        entry=entry, model=SimpleNamespace(temperature=20.0), model_type="simple", update_interval=10,
    )
    sensor = namespace["TemperatureSensor"](sim, entry)
    sensor._take_reading()  # the initial report made when the entity is added
    return sensor


def run(sensor, clock, temperatures):
    for temperature in temperatures:
        clock.now += 10.0
        sensor._sim.model.temperature = temperature
        sensor._on_update()
    return sensor.writes


class ReportingTests(unittest.TestCase):
    def setUp(self):
        self.clock = SimpleNamespace(now=1000.0)

    def test_every_quantised_step_crosses_an_equal_delta(self):
        for step in (0.1, 0.2, 0.5):
            with self.subTest(step=step):
                sensor = make_sensor(self.clock, sensor_quantisation=step, sensor_delta=step)
                writes = run(sensor, self.clock, [20.0 + step * i for i in range(1, 101)])
                self.assertEqual(len(writes), 100)

    def test_change_below_delta_is_not_written(self):
        sensor = make_sensor(self.clock, sensor_delta=0.5)
        self.assertEqual(run(sensor, self.clock, [20.1, 20.3, 20.49]), [])
        self.assertEqual(sensor.native_value, 20.0)
        self.assertEqual(run(sensor, self.clock, [20.5]), [(1040.0, 20.5)])

    def test_minimum_interval_and_heartbeat(self):
        sensor = make_sensor(
            self.clock, sensor_min_interval_s=30.0, sensor_max_interval_s=60.0, sensor_delta=0.5,
        )
        writes = run(sensor, self.clock, [21.0] * 10)
        # Change held until the minimum interval, then an unchanged heartbeat.
        self.assertEqual(writes, [(1030.0, 21.0), (1090.0, 21.0)])

    def test_fixed_rate_writes_only_when_due(self):
        sensor = make_sensor(self.clock, sensor_update_rate_s=30.0)
        writes = run(sensor, self.clock, [20.1, 20.2, 20.3, 20.4])
        self.assertEqual(writes, [(1030.0, 20.3)])

    def test_plain_sensor_writes_every_tick(self):
        sensor = make_sensor(self.clock)
        self.assertEqual(len(run(sensor, self.clock, [20.0] * 5)), 5)


if __name__ == "__main__":
    unittest.main()
