"""Read the history of a real room from Home Assistant, and fit a simulated room to it.

Detailed history is used where the recorder still has it, and hourly statistics
otherwise. Nothing is written to Home Assistant.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from datetime import datetime, timedelta
from typing import Any

from homeassistant.core import HomeAssistant, split_entity_id
from homeassistant.util import dt as dt_util
from homeassistant.util.unit_conversion import EnergyConverter, PowerConverter, TemperatureConverter

from .room_fit import (
    HOUR, MIN_HOURS, History, Readings, Result, even_heat, even_temperatures, fit_room, reports,
)

SWITCHES = ("switch", "input_boolean")
MAX_DAYS = 31
_MAX_STEPS = 7200  # keeps a fit to some seconds
_UNKNOWN = ("unavailable", "unknown", "")
_ENERGY_SPREAD = 900.0  # s, the longest a meter is assumed to wait before it reports heat


class RoomHistoryError(Exception):
    """The history cannot be read. The message is for the user."""


def _heater_kind(hass: HomeAssistant, entity_id: str) -> str:
    if split_entity_id(entity_id)[0] in SWITCHES:
        return "switch"
    unit = _unit(hass, entity_id)
    if unit in PowerConverter.VALID_UNITS:
        return "power"
    if unit in EnergyConverter.VALID_UNITS:
        return "energy"
    raise RoomHistoryError(f"{entity_id} is not a switch, or a sensor of power or energy.")


def _unit(hass: HomeAssistant, entity_id: str) -> str | None:
    if (state := hass.states.get(entity_id)) is None:
        raise RoomHistoryError(f"There is no entity {entity_id}.")
    return state.attributes.get("unit_of_measurement")


def _check_temperature(hass: HomeAssistant, entity_id: str) -> None:
    if _unit(hass, entity_id) not in TemperatureConverter.VALID_UNITS:
        raise RoomHistoryError(f"{entity_id} is not a temperature sensor.")


def _numbers(states: Sequence[Any], convert) -> list[tuple[float, float | None]]:
    """Return the time and value of each state, None while there is no value."""
    result = []
    for state in states:
        try:
            value = float(state.state)
        except ValueError:
            value = math.nan
        result.append((state.last_updated.timestamp(), convert(value) if math.isfinite(value) else None))
    return result


def energy_to_power(readings: Readings, power: float) -> list[tuple[float, float | None]]:
    """Return the heat between the readings of an energy meter, in watts, from watt-hours."""
    result: list[tuple[float, float | None]] = []
    for (before, old), (now, new) in zip(readings, readings[1:]):
        if old is None or new is None:
            result.append((before, None))
            continue
        used = new - old if new >= old else max(0.0, new)  # lower means the meter was reset
        # A meter reports after it has counted something, so the heat came shortly before the
        # report. It cannot have come faster than the heater gives it.
        spread = min(now - before, max(_ENERGY_SPREAD, used * HOUR / power))
        if spread < now - before:
            result.append((before, 0.0))
        result.append((now - spread, used * HOUR / spread if spread else 0.0))
    if readings:
        result.append((readings[-1][0], None if readings[-1][1] is None else 0.0))
    return result


async def _detailed(
    hass: HomeAssistant, entities: Sequence[str], start: datetime, end: datetime
) -> dict[str, list[Any]]:
    from homeassistant.components.recorder import get_instance, history

    def read() -> dict[str, list[Any]]:
        return {
            entity_id: history.state_changes_during_period(
                hass, start, end, entity_id, no_attributes=True
            ).get(entity_id, [])
            for entity_id in entities
        }

    return await get_instance(hass).async_add_executor_job(read)


async def _hourly(
    hass: HomeAssistant, entities: Sequence[str], start: datetime, end: datetime
) -> dict[str, dict[float, Any]]:
    from homeassistant.components.recorder import get_instance
    from homeassistant.components.recorder.statistics import statistics_during_period

    rows = await get_instance(hass).async_add_executor_job(
        statistics_during_period, hass, start, end, set(entities), "hour",
        {"temperature": "°C", "power": "W", "energy": "Wh"}, {"mean", "change"},
    )
    return {entity_id: {row["start"]: row for row in rows.get(entity_id, [])} for entity_id in entities}


def _from_hourly(
    rows: dict[str, dict[float, Any]], room: str, outdoor: str, heater: str, start: float, end: float
) -> History:
    for entity_id, found in rows.items():
        if not found:
            raise RoomHistoryError(f"Home Assistant has no history of {entity_id} for this period.")
    first = math.ceil(start / HOUR) * HOUR
    hours = [first + i * HOUR for i in range(int((end - first) // HOUR))]

    def heat(hour: float) -> float | None:
        row = rows[heater].get(hour)
        if row is None:
            return None
        if row.get("mean") is not None:
            return row["mean"]
        # After a gap, the first hour also holds what was used during the gap.
        return row.get("change") if hour == hours[0] or hour - HOUR in rows[heater] else None

    def mean(entity_id: str) -> list[float | None]:
        return [(rows[entity_id].get(hour) or {}).get("mean") for hour in hours]

    return History(first, HOUR, [heat(hour) for hour in hours], mean(outdoor), mean(room))


def _from_detailed(
    states: dict[str, list[Any]], units: dict[str, str | None], kind: str, room: str, outdoor: str, heater: str,
    start: float, end: float, power: float | None,
) -> tuple[History, float]:
    step = 60.0 * math.ceil((end - start) / _MAX_STEPS / 60)
    count = int((end - start) // step)

    def temperature(entity_id: str) -> list[tuple[float, float | None]]:
        return _numbers(
            states[entity_id],
            lambda value: TemperatureConverter.convert(value, units[entity_id], "°C"),
        )

    if kind == "switch":
        readings = [
            (state.last_updated.timestamp(), None if state.state in _UNKNOWN else power * (state.state == "on"))
            for state in states[heater]
        ]
    elif kind == "power":
        readings = _numbers(states[heater], lambda value: PowerConverter.convert(value, units[heater], "W"))
    else:
        readings = energy_to_power(
            _numbers(states[heater], lambda value: EnergyConverter.convert(value, units[heater], "Wh")), power
        )
    if power is None:
        highest = max((value for _, value in readings if value is not None), default=0.0)
        running = sorted(value for _, value in readings if value is not None and value > highest / 2)
        if not running:
            raise RoomHistoryError(f"{heater} never used any power in this period.")
        power = running[len(running) // 2]
    measured = temperature(room)
    return History(
        start, step, even_heat(readings, start, step, count),
        even_temperatures(temperature(outdoor), start, step, count),
        even_temperatures(measured, start, step, count),
        reports(measured, start, step, count),
    ), power


async def async_fit_room(
    hass: HomeAssistant, *, room: str, outdoor: str, heater: str, start: datetime, end: datetime,
    power: float | None = None,
) -> tuple[Result, dict[str, Any]]:
    """Fit a simulated room to the history. Also return what was read."""
    if "recorder" not in hass.config.components:
        raise RoomHistoryError("The recorder integration is not running, so there is no history.")
    start, end = dt_util.as_utc(start), min(dt_util.as_utc(end), dt_util.utcnow())
    if end - start < timedelta(hours=MIN_HOURS):
        raise RoomHistoryError(f"The period must be at least {MIN_HOURS:.0f} hours, and not in the future.")
    if end - start > timedelta(days=MAX_DAYS):
        raise RoomHistoryError(f"The period can be at most {MAX_DAYS} days.")
    for entity_id in (room, outdoor):
        _check_temperature(hass, entity_id)
    kind = _heater_kind(hass, heater)
    if power is None and kind != "power":
        raise RoomHistoryError("Enter the power of the heater. Only a power sensor shows it.")

    entities = (room, outdoor, heater)
    units = {entity_id: _unit(hass, entity_id) for entity_id in entities}
    states = await _detailed(hass, entities, start, end)
    begins = max(found[0].last_updated if (found := states[item]) else end for item in entities)
    notes = []
    detailed = begins <= start + timedelta(hours=1)
    if not detailed and kind == "switch":
        # A switch has no statistics, so use the part of the period that is still there.
        if end - begins < timedelta(hours=MIN_HOURS):
            raise RoomHistoryError(
                "Home Assistant no longer has enough history of these entities for this period. It keeps the history "
                "of a switch for 10 days, unless the recorder is set to keep more."
            )
        notes.append(
            f"Detailed history starts at {dt_util.as_local(begins):%Y-%m-%d %H:%M}, so earlier days were not used."
        )
        start, detailed = begins, True
    if detailed:
        history, power = await hass.async_add_executor_job(
            _from_detailed, states, units, kind, room, outdoor, heater, start.timestamp(), end.timestamp(), power
        )
    else:
        rows = await _hourly(hass, entities, start, end)
        history = _from_hourly(rows, room, outdoor, heater, start.timestamp(), end.timestamp())
        if power is None:
            raise RoomHistoryError("Enter the power of the heater. Hourly values do not show it.")
    result = await hass.async_add_executor_job(fit_room, history, power, dt_util.get_default_time_zone())
    result.warnings[:0] = notes
    return result, {
        "from": dt_util.as_local(dt_util.utc_from_timestamp(history.start)).isoformat(timespec="minutes"),
        "to": dt_util.as_local(end).isoformat(timespec="minutes"),
        "source": "detailed history" if detailed else "hourly statistics",
        "heater_power_watts": round(power),
    }
