"""Home Assistant actions for running comparisons and reading their results.

They let an agent or a script do what the sidebar page does. docs/agent-guide.md
is written for agents, and the get_agent_guide action returns it.
"""

from __future__ import annotations

import asyncio
import csv
import dataclasses
import gzip
import json
import re
import zipfile
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import voluptuous as vol
from homeassistant.core import HomeAssistant, ServiceCall, SupportsResponse, callback
from homeassistant.exceptions import ServiceValidationError
from homeassistant.helpers import config_validation as cv, entity_registry as er
from homeassistant.helpers.service import async_register_admin_service

from .const import DOMAIN
from .room_history import RoomHistoryError, async_fit_room
from .runs import DATA_RUNS, REQUEST_SCHEMA, RunError, RunManager, available, default_jobs
from .thermostats import TEMPLATES, existing

_GUIDE = Path(__file__).parent / "docs" / "agent-guide.md"
_MAX_WAIT = 50  # s. ha-mcp gives up on an answer sooner than this.
_MAX_ROWS = 1000

# Defaults for what the page asks for, so that a short request is enough.
_DEFAULTS = {
    "comfort": 21, "setback": 18, "warm_from": "06:30", "warm_until": "22:00", "outdoor_mean": 5,
    "outdoor_swing": 6, "days": 3, "learning_days": 1, "repeats": 3, "debug": False,
}
_START_FIELDS = {
    vol.Optional("name"): str,
    vol.Optional("building", default="filled_cavity_semi"): str,
    vol.Optional("heating", default="boiler_radiator"): str,
    vol.Optional("room"): str,
    vol.Required("thermostats"): [{
        vol.Required("use"): str,
        vol.Optional("name"): str,
        vol.Optional("changes"): vol.Any(dict, str),
        vol.Optional("roles"): dict,
        vol.Optional("code"): {str: str},
    }],
    # REQUEST_SCHEMA checks these.
    **{vol.Optional(key): object for key in (*_DEFAULTS, "jobs", "targets", "room_changes")},
}
_FIT_FIELDS = {
    vol.Required("room"): cv.entity_id,
    vol.Required("outdoor"): cv.entity_id,
    vol.Required("heater"): cv.entity_id,
    vol.Required("start"): cv.datetime,
    vol.Required("end"): cv.datetime,
    vol.Optional("power"): vol.All(vol.Coerce(float), vol.Range(min=50, max=20000)),
}
_RUN = {vol.Optional("run_id"): str}
_PART = {
    **_RUN,
    vol.Required("thermostat"): str,
    vol.Optional("repeat", default=1): vol.All(vol.Coerce(int), vol.Range(min=1)),
    vol.Optional("from_hour", default=0): vol.Coerce(float),
    vol.Optional("to_hour", default=1e9): vol.Coerce(float),
    vol.Optional("max_rows", default=100): vol.All(vol.Coerce(int), vol.Range(min=1, max=_MAX_ROWS)),
}


def _manager(hass: HomeAssistant) -> RunManager:
    if (manager := hass.data.get(DATA_RUNS)) is None:
        raise RunError("Add a simulated room first")
    return manager


def _find(manager: RunManager, run_id: str | None) -> dict[str, Any]:
    """Return a run by its ID, or the newest."""
    run = next((run for run in manager.runs if run_id in (None, run["id"])), None)
    if run is None:
        raise RunError(f"There is no run {run_id}" if run_id else "Nothing has been run yet")
    return run


def _describe(run: dict[str, Any]) -> dict[str, Any]:
    """Return a run without the parts only the page needs."""
    names = [item["name"] for item in run["request"]["thermostats"]]
    return {
        "run_id": run["id"], "name": run["name"], "status": run["status"], "created": run["created"],
        "finished": run.get("finished"), "runs_done": run["done"], "runs_total": run["total"],
        "thermostats": names, "has_debug": bool(run.get("debug_bytes")),
    }


def _thermostat(hass: HomeAssistant, use: str) -> dict[str, str]:
    """Find a template, or an existing thermostat by entity ID, name or entry ID."""
    if use in TEMPLATES:
        return {"source": "template", "id": use}
    if entity := er.async_get(hass).async_get(use):
        if entity.config_entry_id is None:
            raise RunError(f"{use} was not set up in the user interface, so it cannot be copied")
        return {"source": "existing", "id": entity.config_entry_id}
    # Only thermostats: a plugin's settings for one can have the same name.
    matches = [item["id"] for item in existing(hass) if use in (item["id"], item["name"])]
    if len(matches) != 1:
        raise RunError(f"{len(matches) or 'No'} thermostats match {use!r}. See get_options")
    return {"source": "existing", "id": matches[0]}


def _request(hass: HomeAssistant, data: dict[str, Any]) -> dict[str, Any]:
    """Turn an action's fields into the request the page would send."""
    data = dict(data)
    building, heating, room = data.pop("building"), data.pop("heating"), data.pop("room", None)
    chosen = []
    for item in data.pop("thermostats"):
        found = _thermostat(hass, item["use"])
        chosen.append({"name": item["use"], **{k: v for k, v in item.items() if k != "use"}, **found})
    if room is not None:
        rooms = [entry for entry in hass.config_entries.async_entries(DOMAIN) if room in (entry.entry_id, entry.title)]
        if len(rooms) != 1:
            raise RunError(f"{len(rooms) or 'No'} simulated rooms match {room!r}. See get_options")
        room = {"entry_id": rooms[0].entry_id}
    request = {
        **_DEFAULTS, "jobs": default_jobs(),
        "name": " / ".join(item["name"] for item in chosen)[:250],
        "room": room or {"building": building, "heating": heating}, **data, "thermostats": chosen,
    }
    try:
        return REQUEST_SCHEMA(request)
    except vol.Invalid as err:
        raise RunError(f"Invalid request: {err}") from err


def _flatten(value: dict[str, Any], prefix: str = "") -> dict[str, Any]:
    flat = {}
    for key, item in value.items():
        if isinstance(item, dict):
            flat |= _flatten(item, f"{prefix}{key}.")
        else:
            flat[f"{prefix}{key}"] = item
    return flat


def _thin(rows: list[list[Any]], most: int) -> list[list[Any]]:
    """Keep evenly spaced rows, with the first and last."""
    if len(rows) <= most:
        return rows
    if most == 1:
        return rows[-1:]
    return [rows[round(index * (len(rows) - 1) / (most - 1))] for index in range(most)]


def _table(columns: list[str], rows: list[list[Any]], most: int) -> dict[str, Any]:
    shown = _thin(rows, most)
    return {"columns": columns, "rows": shown, "rows_found": len(rows), "rows_returned": len(shown)}


def _in_range(hour: float, data: dict[str, Any]) -> bool:
    return data["from_hour"] <= hour <= data["to_hour"]


def _debug_lines(archive: Path, number: int, data: dict[str, Any], name: str) -> Iterator[str]:
    with zipfile.ZipFile(archive) as files:
        path = next((
            path for path in files.namelist()
            if path.startswith(f"{number}-") and path.endswith(f"/repeat-{data['repeat']}/{name}")
        ), None)
        if path is None:
            raise RunError(f"There is no repeat {data['repeat']} for this thermostat")
        with files.open(path) as packed, gzip.open(packed, "rt", encoding="utf-8") as lines:
            yield from lines


def read_samples(file: Path, data: dict[str, Any]) -> dict[str, Any]:
    """Return the samples of one simulation."""
    if not file.is_file():
        raise RunError("This run has no samples")
    with file.open(newline="") as lines:
        reader = csv.DictReader(lines)
        columns = [name for name in reader.fieldnames or [] if name not in ("variant", "repeat", "elapsed_s")]
        rows = [
            [round(hour, 3), *(row[name] for name in columns)] for row in reader
            if row["variant"] == data["thermostat"] and row["repeat"] == str(data["repeat"])
            and _in_range(hour := float(row["elapsed_s"]) / 3600, data)
        ]

    def number(text: Any) -> Any:
        try:
            return float(text)
        except (TypeError, ValueError):
            return text or None

    return _table(["hour", *columns], [[number(cell) for cell in row] for row in rows], data["max_rows"])


def read_debug(archive: Path, number: int, data: dict[str, Any]) -> dict[str, Any]:
    """Return chosen debug values over time, or what there is to choose from."""
    fields = data.get("fields")
    entity = data.get("entity_id")
    counts: dict[str, int] = {}
    latest: dict[str, dict[str, Any]] = {}
    rows: dict[str, list[list[Any]]] = {}
    for line in _debug_lines(archive, number, data, "states.jsonl.gz"):
        state = json.loads(line)
        if not _in_range(hour := state["elapsed_s"] / 3600, data):
            continue
        name = state["entity_id"]
        counts[name] = counts.get(name, 0) + 1
        latest[name] = state
        if not fields or (entity and name != entity) or not (entity or _is_main(name)):
            continue
        flat = {"state": state["state"], **_flatten(state["attributes"])}
        values = [flat.get(field) for field in fields]
        kept = rows.setdefault(name, [])
        if not data["only_changes"] or not kept or kept[-1][1:] != values:
            kept.append([round(hour, 4), *values])
    if not counts:
        raise RunError("There are no debug records in that period")
    # SmartPI's diagnostics say more than the thermostat entity, where there are any.
    name = entity or min(filter(_is_main, counts), key=lambda item: item.startswith("climate."), default=None)
    if name not in counts:
        raise RunError(f"There is no entity {name}. Choose from: {', '.join(counts)}")
    known = {"state": latest[name]["state"], **_flatten(latest[name]["attributes"])}
    if not fields:
        return {"entity_id": name, "records": counts, "last_values": known}
    found = rows.get(name, [])
    unknown = [field for index, field in enumerate(fields, 1) if all(row[index] is None for row in found)]
    result = {"entity_id": name, **_table(["hour", *fields], found, data["max_rows"])}
    if unknown:
        # Names differ between versions of an integration, usually in the first part.
        result["fields_without_values"] = {
            field: [name for name in known if name.split(".")[-1] == field.split(".")[-1] and name != field][:5]
            for field in unknown
        }
    return result


def _is_main(entity_id: str) -> bool:
    return entity_id.startswith("climate.") or entity_id.endswith("_smartpi_diagnostics")


def read_log(archive: Path, number: int, data: dict[str, Any]) -> dict[str, Any]:
    """Return the log lines that match."""
    try:
        pattern = re.compile(data["pattern"], re.IGNORECASE)
    except re.error as err:
        raise RunError(f"The pattern is not a valid regular expression: {err}") from err
    from homeassistant.util import dt as dt_util  # noqa: PLC0415

    start, hour, found, lines = None, 0.0, 0, []
    for line in _debug_lines(archive, number, data, "log.txt.gz"):
        if (moment := dt_util.parse_datetime(line[:23])) is not None:
            start = start or moment
            hour = (moment - start).total_seconds() / 3600
        if _in_range(hour, data) and pattern.search(line):
            found += 1
            if len(lines) < data["max_rows"]:
                lines.append(line.rstrip()[:1000])
    return {"lines": lines, "lines_found": found, "lines_returned": len(lines)}


@callback
def async_register_actions(hass: HomeAssistant) -> None:
    """Register the actions. Only administrators and automations may use them."""

    def register(name: str, handler, fields: dict | None = None, response=SupportsResponse.ONLY) -> None:
        async def handle(call: ServiceCall) -> dict[str, Any] | None:
            try:
                return await handler(call.data)
            except (RunError, RoomHistoryError) as err:
                raise ServiceValidationError(str(err)) from err

        async_register_admin_service(hass, DOMAIN, name, handle, vol.Schema(fields or {}), response)

    async def get_agent_guide(_data) -> dict[str, Any]:
        return {"guide": await hass.async_add_executor_job(_GUIDE.read_text, "utf-8")}

    async def get_options(_data) -> dict[str, Any]:
        options = await available(hass)
        # The settings of thermostats that cannot be copied would only make the answer long.
        options["existing"] = [
            {key: item[key] for key in ("id", "name", "integration", "problem")} if item["problem"] else item
            for item in options["existing"]
        ]
        return {**options, "defaults": {**_DEFAULTS, "jobs": default_jobs()}}

    async def fit_room(data) -> dict[str, Any]:
        result, read = await async_fit_room(hass, **data)
        return {**read, **dataclasses.asdict(result)}

    async def start_comparison(data) -> dict[str, Any]:
        manager = _manager(hass)
        run_id = await manager.async_start(_request(hass, data))
        run = _find(manager, run_id)
        return {**_describe(run), "warnings": run["warnings"]}

    async def get_comparison(data) -> dict[str, Any]:
        manager = _manager(hass)
        run = _find(manager, data.get("run_id"))
        changed = asyncio.Event()
        stop = manager.async_listen(changed.set)
        try:
            async with asyncio.timeout(data["wait"]):
                while run["status"] == "running":
                    await changed.wait()
                    changed.clear()
        except TimeoutError:
            pass
        finally:
            stop()
        return {
            **_describe(run), "error": run["error"], "warnings": run["warnings"], "scores": run["summary"],
            "request": run["request"],
        }

    async def list_comparisons(_data) -> dict[str, Any]:
        return {"comparisons": [_describe(run) for run in _manager(hass).runs]}

    async def stop_comparison(_data) -> None:
        await _manager(hass).async_cancel()

    async def delete_comparison(data) -> None:
        manager = _manager(hass)
        await manager.async_delete(_find(manager, data["run_id"])["id"])

    def part(data) -> tuple[RunManager, dict[str, Any], int]:
        """Return the run, and the thermostat's number in it."""
        manager = _manager(hass)
        run = _find(manager, data.get("run_id"))
        if run["status"] == "running":
            raise RunError("The comparison is still running")
        names = [item["name"] for item in run["request"]["thermostats"]]
        if data["thermostat"] not in names:
            raise RunError(f"This run has no {data['thermostat']!r}. Choose from: {', '.join(names)}")
        return manager, run, names.index(data["thermostat"]) + 1

    async def get_samples(data) -> dict[str, Any]:
        manager, run, _number = part(data)
        return await hass.async_add_executor_job(read_samples, manager.folder(run["id"]) / "samples.csv", data)

    async def _read_archive(reader, data) -> dict[str, Any]:
        manager, run, number = part(data)
        if (archive := manager.debug_file(run["id"])) is None:
            raise RunError("This run has no debug output. Start it with debug: true")
        return await hass.async_add_executor_job(reader, archive, number, data)

    async def get_debug_values(data) -> dict[str, Any]:
        return await _read_archive(read_debug, data)

    async def search_debug_log(data) -> dict[str, Any]:
        return await _read_archive(read_log, data)

    register("get_agent_guide", get_agent_guide)
    register("get_options", get_options)
    register("start_comparison", start_comparison, _START_FIELDS, SupportsResponse.OPTIONAL)
    register("get_comparison", get_comparison, {
        **_RUN, vol.Optional("wait", default=0): vol.All(vol.Coerce(float), vol.Range(min=0, max=_MAX_WAIT)),
    })
    register("list_comparisons", list_comparisons)
    register("stop_comparison", stop_comparison, response=SupportsResponse.NONE)
    register("delete_comparison", delete_comparison, {vol.Required("run_id"): str}, SupportsResponse.NONE)
    register("get_samples", get_samples, _PART)
    register("get_debug_values", get_debug_values, {
        **_PART, vol.Optional("entity_id"): str, vol.Optional("fields"): [str],
        vol.Optional("only_changes", default=False): bool,
    })
    register("fit_room", fit_room, _FIT_FIELDS)
    register("search_debug_log", search_debug_log, {**_PART, vol.Required("pattern"): str})


ACTIONS = (
    "get_agent_guide", "get_options", "start_comparison", "get_comparison", "list_comparisons", "stop_comparison",
    "delete_comparison", "get_samples", "get_debug_values", "search_debug_log", "fit_room",
)


@callback
def async_remove_actions(hass: HomeAssistant) -> None:
    for name in ACTIONS:
        hass.services.async_remove(DOMAIN, name)
