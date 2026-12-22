"""Read scenario files, and work out the scenario for each variant."""

from __future__ import annotations

import re
from pathlib import Path
from typing import Any

import yaml

_UNITS = {"d": 86400, "h": 3600, "m": 60, "s": 1}


class ScenarioError(Exception):
    """The scenario cannot be run as written."""


def seconds(value: Any) -> float:
    """Convert a number of seconds or text such as "1d 6h 30m" to seconds."""
    if isinstance(value, (int, float)):
        return float(value)
    parts = str(value).split()
    if not parts or not all(re.fullmatch(r"\d+(\.\d+)?[dhms]", part) for part in parts):
        raise ScenarioError(f"Invalid duration: {value!r}")
    return sum(float(part[:-1]) * _UNITS[part[-1]] for part in parts)


def merge(base: Any, changes: Any) -> Any:
    """Return base with changes applied.

    Mappings merge key by key. A mapping given for a list changes the items with
    those IDs. Anything else replaces what was there.
    """
    if not isinstance(changes, dict):
        return changes
    if isinstance(base, list):
        by_id = {item.get("id"): item for item in base if isinstance(item, dict)}
        if unknown := changes.keys() - by_id.keys():
            raise ScenarioError(f"No item has the ID {sorted(map(str, unknown))}")
        return [
            merge(item, changes[item["id"]]) if isinstance(item, dict) and item.get("id") in changes else item
            for item in base
        ]
    if not isinstance(base, dict):
        return changes
    return {**base, **{key: merge(base.get(key), value) for key, value in changes.items()}}


def load(path: Path) -> dict[str, Any]:
    """Read a scenario, on top of the one named by its "base" key."""
    try:
        scenario = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError) as err:
        raise ScenarioError(f"Cannot read {path}: {err}") from err
    if not isinstance(scenario, dict):
        raise ScenarioError(f"{path} is not a scenario")
    if base := scenario.pop("base", None):
        scenario = merge(load(path.parent / base), scenario)
    return scenario


def variant_names(scenario: dict[str, Any]) -> list[str]:
    return [str(name) for name in scenario.get("variants") or {}]


def select(scenario: dict[str, Any], variant: str | None) -> dict[str, Any]:
    """Return the scenario for one variant."""
    scenario = dict(scenario)
    variants = {str(name): changes for name, changes in (scenario.pop("variants", None) or {}).items()}
    if variant is None:
        return _use_profile(scenario)
    if variant not in variants:
        raise ScenarioError(f"No variant is called {variant!r}")
    return _use_profile(merge(scenario, variants[variant] or {}))


def _use_profile(scenario: dict[str, Any]) -> dict[str, Any]:
    """Replace a room's "building" and "heating" with the settings of that profile."""
    room = dict(scenario.get("room") or {})
    building, heating = room.pop("building", None), room.pop("heating", None)
    if building is None and heating is None:
        return scenario
    import profiles  # noqa: PLC0415 - in the integration's folder

    try:
        return {**scenario, "room": {**profiles.room_config(building, heating), **room}}
    except profiles.ProfileError as err:
        raise ScenarioError(str(err)) from err
