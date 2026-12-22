"""Record what a thermostat published and logged during a run.

states.jsonl.gz has a line for every state its entities wrote, with all their
attributes, and log.txt.gz has the debug log. Times in both are simulated times.
They are compressed while writing, because a few days come to hundreds of megabytes.
"""

from __future__ import annotations

import gzip
import json
import logging
from pathlib import Path
from typing import Any

from homeassistant.core import EVENT_STATE_CHANGED, HomeAssistant, callback
from homeassistant.helpers import entity_registry as er
from homeassistant.helpers.json import JSONEncoder

# Settings that make a thermostat publish more, without changing how it controls.
# SmartPI reads its own entry first and the thermostat's entry if it finds none.
_SETTINGS = dict.fromkeys(("vtherm_smartpi", "versatile_thermostat"), {"smart_pi_debug": True})


def with_debug_settings(entry: dict[str, Any]) -> dict[str, Any]:
    """Return a config entry with its integration's own debug option turned on."""
    if not (settings := _SETTINGS.get(entry["domain"])):
        return entry
    changed = {**entry, "data": {**entry.get("data", {}), **settings}}
    if entry.get("options"):  # these override the data
        changed["options"] = {**entry["options"], **settings}
    return changed


class DebugRecorder:
    """Write states and logs to a folder while a run is in progress."""

    def __init__(self, folder: Path, domains: set[str]) -> None:
        folder.mkdir(parents=True, exist_ok=True)
        self._states = gzip.open(folder / "states.jsonl.gz", "wt", compresslevel=5, encoding="utf-8")
        self._log = logging.StreamHandler(gzip.open(folder / "log.txt.gz", "wt", compresslevel=5, encoding="utf-8"))
        # Without a flush after every line, which would spoil the compression.
        self._log.flush = lambda: None
        self._log.setFormatter(logging.Formatter(
            "%(asctime)s.%(msecs)03d %(levelname)s %(name)s: %(message)s", "%Y-%m-%d %H:%M:%S"
        ))
        logging.getLogger().addHandler(self._log)
        for domain in domains:
            for package in ("custom_components", "homeassistant.components"):
                logging.getLogger(f"{package}.{domain}").setLevel(logging.DEBUG)
        self._entries: set[str] = set()
        self._start = 0.0

    def listen(self, hass: HomeAssistant, entries: set[str], start: float) -> None:
        """Record states of these config entries from now on. `start` is a timestamp."""
        self._registry = er.async_get(hass)
        self._entries = entries
        self._start = start
        hass.bus.async_listen(EVENT_STATE_CHANGED, self._write)

    @callback
    def _write(self, event) -> None:
        if (state := event.data["new_state"]) is None:
            return
        entity = self._registry.async_get(state.entity_id)
        if entity is None or entity.config_entry_id not in self._entries:
            return  # the room is in the samples already
        line = {
            "time": state.last_updated.isoformat(),
            "elapsed_s": round(state.last_updated.timestamp() - self._start, 3),
            "entity_id": state.entity_id,
            "state": state.state,
            "attributes": state.attributes,
        }
        self._states.write(json.dumps(line, cls=JSONEncoder, ensure_ascii=False) + "\n")

    def close(self) -> None:
        self._states.close()
        logging.getLogger().removeHandler(self._log)
        self._log.stream.close()
        self._log.close()
