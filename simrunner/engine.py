"""Run one scenario in a temporary Home Assistant.

Import this module only after `SimClock.install`.
"""

from __future__ import annotations

import asyncio
import copy
import logging
import math
import os
import random
import re
import tempfile
import time
from pathlib import Path
from typing import Any

from homeassistant import bootstrap, loader
from homeassistant.config_entries import ConfigEntries, ConfigEntry, ConfigEntryState
from homeassistant.const import EVENT_HOMEASSISTANT_START, EVENT_HOMEASSISTANT_STARTED, EVENT_STATE_CHANGED
from homeassistant.core import CoreState, HomeAssistant, callback
from homeassistant.helpers import entity_registry as er
from homeassistant.setup import async_setup_component
from homeassistant.util.unit_system import METRIC_SYSTEM

from .clock import SimClock, create_loop
from .debug import DebugRecorder, with_debug_settings
from .scenario import ScenarioError, seconds

ROOM_DOMAIN = "heating_simulator"
ROOM_ID = "simulated_room"
REPO = Path(__file__).resolve().parents[1]
# Integrations that save often would otherwise spend most of a run waiting for the disk.
# The page sets the folder itself, so that it can clean up after stopping a run.
_MEMORY_DIR = os.environ.get("SIMRUNNER_FOLDER") or ("/dev/shm" if os.access("/dev/shm", os.W_OK) else None)
_PLACEHOLDER = re.compile(r"\{(\w+):(\w+)\}")


def _resolve(hass: HomeAssistant, value: Any) -> Any:
    """Replace "{entry:key}" with the entity whose unique ID is "<entry>_<key>"."""
    if isinstance(value, dict):
        return {key: _resolve(hass, item) for key, item in value.items()}
    if isinstance(value, list):
        return [_resolve(hass, item) for item in value]
    if not isinstance(value, str) or not (match := _PLACEHOLDER.fullmatch(value)):
        return value
    entry_id = ROOM_ID if match[1] == "room" else match[1]
    for entity in er.async_entries_for_config_entry(er.async_get(hass), entry_id):
        if entity.unique_id == f"{entry_id}_{match[2]}":
            return entity.entity_id
    raise ScenarioError(f"No entity matches {value}")


def _only_climate(hass: HomeAssistant) -> str:
    registry = er.async_get(hass)
    entities = [
        entity for entity in hass.states.async_entity_ids("climate")
        if not (known := registry.async_get(entity)) or known.config_entry_id != ROOM_ID  # the room can have a TRV
    ]
    if not entities:
        raise ScenarioError("The thermostat did not start with these settings. Check their names and values")
    if len(entities) != 1:
        raise ScenarioError(f"Set thermostat.entity: found climate entities {entities}")
    return entities[0]


async def _start_home_assistant(config_dir: str, time_zone: str) -> HomeAssistant:
    hass = HomeAssistant(config_dir)
    hass.config.skip_pip = True
    hass.config.units = METRIC_SYSTEM
    await hass.config.async_set_time_zone(time_zone)
    hass.config_entries = ConfigEntries(hass, {})
    loader.async_setup(hass)
    await bootstrap.async_load_base_functionality(hass)
    if not await async_setup_component(hass, "homeassistant", {}):
        raise ScenarioError("Home Assistant did not start")
    hass.set_state(CoreState.starting)
    return hass


async def _finish_start(hass: HomeAssistant) -> None:
    """Announce the end of startup, which thermostats wait for before they begin to control."""
    hass.bus.async_fire(EVENT_HOMEASSISTANT_START)
    await hass.async_block_till_done()
    hass.set_state(CoreState.running)
    hass.bus.async_fire(EVENT_HOMEASSISTANT_STARTED)
    await hass.async_block_till_done()


async def _add_entry(hass: HomeAssistant, config: dict[str, Any]) -> None:
    domain = config["domain"]
    entry = ConfigEntry(
        domain=domain,
        entry_id=config["id"],
        title=config.get("title", config["id"]),
        data=_resolve(hass, config.get("data", {})),
        options=_resolve(hass, config.get("options", {})),
        version=config.get("version", 1),
        minor_version=config.get("minor_version", 1),
        source="user",
        unique_id=config.get("unique_id"),
        discovery_keys={},
        subentries_data=config.get("subentries"),
    )
    await hass.config_entries.async_add(entry)
    await hass.async_block_till_done()
    if entry.state is not ConfigEntryState.LOADED:
        raise ScenarioError(f"{domain} did not load: {entry.state.value} {entry.reason or ''}")


class _Recorder:
    """Sample the room, its heater and the thermostat."""

    def __init__(self, hass: HomeAssistant, climate: str, actuator: str) -> None:
        self._hass = hass
        self._climate = climate
        self._actuator = actuator
        self._simulator = hass.data[ROOM_DOMAIN][ROOM_ID]
        self._room_sensor = _resolve(hass, "{room:temperature}")
        self._joules_before = self._simulator.model.delivered_joules
        self._actuator_changes = 0
        self.rows: list[dict[str, Any]] = []
        hass.bus.async_listen(EVENT_STATE_CHANGED, self._count_change)

    @callback
    def _count_change(self, event) -> None:
        old, new = event.data["old_state"], event.data["new_state"]
        if event.data["entity_id"] == self._actuator and old and new and old.state != new.state:
            self._actuator_changes += 1

    def _model_now(self) -> Any:
        """Return the room at this moment, which can fall between two of its updates.

        Only a copy is moved forward: watching the room must not change the run.
        """
        since_update = time.monotonic() - self._simulator._last_update_time
        if since_update <= 0:
            return self._simulator.model
        model = copy.deepcopy(self._simulator.model)
        model.step(since_update)
        return model

    def sample(self, elapsed: float) -> None:
        model = self._model_now()
        climate = self._hass.states.get(self._climate)
        room = self._hass.states.get(self._room_sensor)
        actuator = self._hass.states.get(self._actuator)
        self.rows.append({
            "elapsed_s": round(elapsed, 3),
            "target": climate.attributes.get("temperature"),
            "room_true": round(model.temperature, 4),
            "room_sensor": room.state,
            "hvac_mode": climate.state,
            "actuator": actuator.state,
            "energy_kwh": round((model.delivered_joules - self._joules_before) / 3.6e6, 5),
            "actuator_changes": self._actuator_changes,
        })


async def _run(scenario: dict[str, Any], config_dir: str, debug: DebugRecorder | None) -> dict[str, Any]:
    hass = await _start_home_assistant(config_dir, scenario.get("time_zone", "Europe/London"))
    try:
        await _add_entry(hass, {
            "id": ROOM_ID, "domain": ROOM_DOMAIN, "title": "Room",
            "data": {"name": "Room", **scenario["room"]},
        })
        if debug:
            debug.listen(hass, {config["id"] for config in scenario["thermostat"]["entries"]}, time.time())
        for config in scenario["thermostat"]["entries"]:
            await _add_entry(hass, with_debug_settings(config) if debug else config)
        await _finish_start(hass)

        climate = scenario["thermostat"].get("entity") or _only_climate(hass)
        actuator = _resolve(hass, scenario["thermostat"]["actuator"])
        for entity in (climate, actuator):
            if hass.states.get(entity) is None:
                raise ScenarioError(f"{entity} does not exist")

        recorder = _Recorder(hass, climate, actuator)
        duration = seconds(scenario["duration"])
        interval = seconds(scenario.get("record_every", 60))
        moments: list[tuple[float, int, dict[str, Any] | None]] = [
            (seconds(event["at"]), 0, event) for event in scenario.get("events", [])
        ]
        samples = [index * interval for index in range(math.ceil(duration / interval))] + [duration]
        moments += [(at, 1, None) for at in samples]
        moments.sort(key=lambda moment: moment[:2])

        loop = asyncio.get_running_loop()
        start = loop.time()
        for at, _, event in moments:
            if at > duration:
                break
            await asyncio.sleep(max(0.0, start + at - loop.time()))
            if event is None:
                recorder.sample(at)
                continue
            domain, service = event["action"].split(".")
            data = {"entity_id": climate, **_resolve(hass, event.get("data", {}))}
            await hass.services.async_call(domain, service, data, blocking=True)
        return {
            "rows": recorder.rows,
            "climate_attributes": dict(hass.states.get(climate).attributes),
        }
    finally:
        await hass.async_stop(force=True)


def run(scenario: dict[str, Any], base: Path, clock: SimClock, debug_folder: Path | None = None) -> dict[str, Any]:
    """Run a scenario and return its samples. Debug output goes to `debug_folder`."""
    random.seed(scenario.get("seed", 0))
    # Home Assistant resolves local times through the process time zone as well.
    os.environ["TZ"] = scenario.get("time_zone", "Europe/London")
    time.tzset()
    logging.getLogger().setLevel(scenario.get("log_level", "WARNING"))
    with tempfile.TemporaryDirectory(prefix="simrunner_", dir=_MEMORY_DIR) as config_dir:
        components = Path(config_dir) / "custom_components"
        components.mkdir()
        (components / "__init__.py").touch()
        paths = {ROOM_DOMAIN: str(REPO), **scenario["thermostat"].get("integrations", {})}
        for domain, path in paths.items():
            folder = (base / Path(os.path.expandvars(path)).expanduser()).resolve()
            if not (folder / "manifest.json").is_file():
                raise ScenarioError(f"No integration found in {folder}")
            (components / domain).symlink_to(folder)
        domains = {entry["domain"] for entry in scenario["thermostat"]["entries"]}
        debug = DebugRecorder(debug_folder, domains) if debug_folder else None
        loop = create_loop(clock)
        asyncio.set_event_loop(loop)
        try:
            return loop.run_until_complete(_run(scenario, config_dir, debug))
        finally:
            asyncio.set_event_loop(None)
            loop.close()
            if debug:
                debug.close()
