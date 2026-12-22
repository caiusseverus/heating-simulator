"""Run simulations for the sidebar page, in processes of their own.

The live Home Assistant only starts the runner, reads its progress and keeps the
results. Nothing is simulated in its event loop.
"""

from __future__ import annotations

import asyncio
import csv
import json
import logging
import os
import re
import shutil
import signal
import sys
import tempfile
import zipfile
from collections import deque
from pathlib import Path
from typing import Any

import voluptuous as vol
import yaml
from aiohttp import web
from homeassistant.components import websocket_api
from homeassistant.components.http import KEY_HASS_USER
from homeassistant.core import HomeAssistant, callback
from homeassistant.helpers.http import KEY_HASS, HomeAssistantView
from homeassistant.helpers.json import JSONEncoder
from homeassistant.requirements import RequirementsNotFound, async_process_requirements
from homeassistant.util import dt as dt_util, ulid as ulid_util

from . import const, profiles, thermostats
from .const import (
    CONF_EXT_TEMP_AMPLITUDE,
    CONF_EXT_TEMP_BASE,
    CONF_EXT_TEMP_PROFILE_ENABLED,
    CONF_EXTERNAL_TEMP,
    CONF_FLOW_TEMP_ENTITY,
    CONF_INITIAL_TEMP,
    CONF_MODEL_TYPE,
    CONF_SOLAR_ENTITY,
    DOMAIN,
    MODEL_R2C2,
    MODEL_SIMPLE,
)

_LOGGER = logging.getLogger(__name__)

DATA_RUNS = f"{DOMAIN}_runs"
REQUIREMENT = "time-machine>=2.16,<4"
KEEP_RUNS = 30
MAX_VARIANTS = 6
CHART_POINTS = 1500
_PROGRESS = re.compile(r"(\d+) of (\d+) runs finished")
# The simulated Home Assistant has no business with these.
_PRIVATE_ENVIRONMENT = ("SUPERVISOR_TOKEN", "HASSIO_TOKEN")
_DAY = 86400


class RunError(Exception):
    """A run cannot be started as asked."""


def _clock(text: str) -> int:
    parsed = dt_util.parse_time(text)
    if parsed is None:
        raise RunError(f"{text!r} is not a time")
    return parsed.hour * 3600 + parsed.minute * 60


def schedule_events(request: dict[str, Any]) -> list[dict[str, Any]]:
    """Return the target changes for every day of a run."""
    warm, cool = _clock(request["warm_from"]), _clock(request["warm_until"])
    if warm == cool:
        raise RunError("The warm period must start and end at different times")
    comfort, setback = request["comfort"], request["setback"]
    if request.get("targets"):
        changes_at = sorted((item["hour"] * 3600, item["temperature"]) for item in request["targets"])
        targets = [(0, setback), *changes_at]
        return _heating_events(targets)
    changes = sorted([(warm, comfort), (cool, setback)])
    # Before the first change of the day, the last one of the day before applies.
    targets = [(0, changes[-1][1])] + [
        (day * _DAY + at, target) for day in range(request["days"]) for at, target in changes
    ]
    return _heating_events(targets)


def _heating_events(targets: list[tuple[float, float]]) -> list[dict[str, Any]]:
    return [{"at": 0, "action": "climate.set_hvac_mode", "data": {"hvac_mode": "heat"}}] + [
        {"at": at, "action": "climate.set_temperature", "data": {"temperature": target}} for at, target in targets
    ]


def _room(hass: HomeAssistant, request: dict[str, Any]) -> dict[str, Any]:
    room = request["room"]
    if "entry_id" in room:
        entry = hass.config_entries.async_get_entry(room["entry_id"])
        if entry is None or entry.domain != DOMAIN:
            raise RunError("That simulated room no longer exists")
        settings = {**entry.data, **entry.options}
        # Live entities do not exist in the simulation.
        for key in (CONF_EXTERNAL_TEMP, CONF_SOLAR_ENTITY, CONF_FLOW_TEMP_ENTITY):
            settings.pop(key, None)
    else:
        try:
            settings = profiles.room_config(room["building"], room["heating"])
        except profiles.ProfileError as err:
            raise RunError(str(err)) from err
    return {
        **settings,
        "name": "Room",
        CONF_INITIAL_TEMP: request["setback"],
        CONF_EXT_TEMP_PROFILE_ENABLED: True,
        CONF_EXT_TEMP_BASE: request["outdoor_mean"],
        CONF_EXT_TEMP_AMPLITUDE: request["outdoor_swing"] / 2,
        **request.get("room_changes", {}),
        # Given only to the thermostats that control one. It would override the others.
        const.CONF_SIMULATE_TRV: False,
    }


def _code_folder(hass: HomeAssistant, domain: str, path: str) -> str:
    """Return the folder of another version of an integration, kept below the configuration folder."""
    config = Path(hass.config.config_dir).resolve()
    folder = (config / path).resolve()
    if not folder.is_relative_to(config):
        raise RunError(f"{path} is not inside the Home Assistant configuration folder")
    try:
        found = json.loads((folder / "manifest.json").read_text())["domain"]
    except (OSError, ValueError, KeyError) as err:
        raise RunError(f"No integration found in {path}") from err
    if found != domain:
        raise RunError(f"{path} contains {found}, not {domain}")
    return str(folder)


async def build_scenario(hass: HomeAssistant, request: dict[str, Any]) -> tuple[dict[str, Any], list[str]]:
    """Return the scenario for a request, and warnings about it."""
    if request["learning_days"] >= request["days"]:
        raise RunError("There must be more days than learning days")
    room = _room(hass, request)
    electric = room.get(CONF_MODEL_TYPE, MODEL_SIMPLE) in (MODEL_SIMPLE, MODEL_R2C2)
    variants = {}
    known = {value for name, value in vars(const).items() if name.startswith("CONF_")} - {const.CONF_SIMULATE_TRV}
    warnings = [
        f"Room: “{key}” is not a simulator setting. It has no effect."
        for key in request.get("room_changes", {}) if key not in known
    ]
    for wanted in request["thermostats"]:
        name = wanted["name"].strip()
        if not name or name in variants:
            raise RunError("Give each thermostat a different name")
        changes = wanted.get("changes") or ""
        try:
            changes = yaml.safe_load(changes) or {} if isinstance(changes, str) else changes
        except yaml.YAMLError as err:
            raise RunError(f"The changed settings of {name} are not valid YAML") from err
        if not isinstance(changes, dict):
            raise RunError(f"Write the changed settings of {name} as name: value")
        try:
            copied = await thermostats.prepare(hass, {**wanted, "changes": changes}, electric)
        except thermostats.CopyError as err:
            raise RunError(str(err)) from err
        for domain, path in wanted.get("code", {}).items():
            copied.thermostat["integrations"][domain] = await hass.async_add_executor_job(_code_folder, hass, domain, path)
        variants[name] = {"thermostat": copied.thermostat}
        if copied.needs_trv:
            variants[name]["room"] = {const.CONF_SIMULATE_TRV: True}
        warnings += [
            f"{name}: “{key}” was not among its settings. Check the spelling if it has no effect."
            for key in copied.unknown_settings
        ]
    return {
        "duration": request["days"] * _DAY,
        "score_after": request["learning_days"] * _DAY,
        "time_zone": hass.config.time_zone,
        "room": room,
        "events": schedule_events(request),
        "variants": variants,
    }, warnings


def read_series(csv_file: Path) -> dict[str, list[list[Any]]]:
    """Read the first repeat of each variant, thinned for a chart.

    Heat is the average over each step, so switching stays visible as an amount
    of heat however long the run is.
    """
    rows: dict[str, list[dict[str, str]]] = {}
    with csv_file.open(newline="") as file:
        for row in csv.DictReader(file):
            if row["repeat"] == "1":
                rows.setdefault(row["variant"], []).append(row)
    series = {}
    for name, samples in rows.items():
        every = max(1, -(-len(samples) // CHART_POINTS))
        points, last = [], samples[0]
        for row in samples[::every]:
            seconds = float(row["elapsed_s"]) - float(last["elapsed_s"])
            heat = (float(row["energy_kwh"]) - float(last["energy_kwh"])) * 3.6e6 / seconds if seconds else 0
            points.append([
                round(float(row["elapsed_s"]) / 3600, 3),
                float(row["target"]) if row["target"] else None,
                round(float(row["room_true"]), 2),
                round(heat),
            ])
            last = row
        series[name] = points
    return series


def pack_debug(folder: Path) -> int:
    """Put a run's debug output and everything needed to repeat it in one file. Return its size."""
    with zipfile.ZipFile(folder / "debug.zip", "w", zipfile.ZIP_DEFLATED) as archive:
        for name in ("scenario.yaml", "samples.csv"):
            if (folder / name).exists():
                archive.write(folder / name, name)
        for file in sorted((folder / "debug").rglob("*.gz")):
            archive.write(file, file.relative_to(folder / "debug"), zipfile.ZIP_STORED)
    shutil.rmtree(folder / "debug", ignore_errors=True)
    return (folder / "debug.zip").stat().st_size


async def _finish(work: asyncio.Future) -> Any:
    """Wait for work on files. When cancelled, let it end first, so it cannot write after the clean-up."""
    try:
        return await asyncio.shield(work)
    except asyncio.CancelledError:
        await asyncio.wait([work])
        raise


class RunManager:
    """Start, follow and store runs. One comparison runs at a time."""

    def __init__(self, hass: HomeAssistant) -> None:
        self._hass = hass
        self._folder = Path(hass.config.path(".storage", f"{DOMAIN}_runs"))
        self._runs: dict[str, dict[str, Any]] = {}
        self._preparing: object | None = None  # identifies the request that is being prepared
        self._task: asyncio.Task | None = None
        self._listeners: list[Any] = []

    async def async_load(self) -> None:
        self._runs = await self._hass.async_add_executor_job(self._read_all)

    def _read_all(self) -> dict[str, dict[str, Any]]:
        runs = {}
        for file in sorted(self._folder.glob("*/run.json")):
            try:
                run = json.loads(file.read_text())
                runs[run["id"]] = run
            except (OSError, ValueError, KeyError):
                _LOGGER.warning("Ignoring unreadable simulation result %s", file)
                continue
            if run["status"] == "running":  # Home Assistant stopped meanwhile
                run |= {"status": "failed", "error": "Home Assistant was restarted during the run"}
        return runs

    @property
    def runs(self) -> list[dict[str, Any]]:
        """Return the runs, newest first."""
        return sorted(self._runs.values(), key=lambda run: run["created"], reverse=True)

    @callback
    def async_listen(self, listener) -> Any:
        self._listeners.append(listener)
        return lambda: self._listeners.remove(listener)

    @callback
    def _changed(self) -> None:
        for listener in list(self._listeners):
            listener()

    async def async_start(self, request: dict[str, Any]) -> str:
        if self._preparing or (self._task and not self._task.done()):
            raise RunError("Another comparison is still running")
        self._preparing = this = object()
        try:
            scenario, warnings = await build_scenario(self._hass, request)
            if self._preparing is not this:
                raise RunError("The comparison was stopped before it started")
        finally:
            if self._preparing is this:
                self._preparing = None
        run_id = ulid_util.ulid_now()
        run = {
            "id": run_id, "name": request["name"], "created": dt_util.utcnow().isoformat(),
            "status": "running", "done": 0, "total": len(request["thermostats"]) * request["repeats"],
            "request": request, "warnings": warnings, "error": None, "summary": None,
        }
        self._runs[run_id] = run
        self._task = self._hass.async_create_background_task(self._run(run, scenario), f"{DOMAIN} comparison")
        self._changed()
        return run_id

    async def _run(self, run: dict[str, Any], scenario: dict[str, Any]) -> None:
        folder = self._folder / run["id"]
        # In memory where possible: thermostats that save often would wait for the disk.
        memory = "/dev/shm" if os.access("/dev/shm", os.W_OK) else tempfile.gettempdir()
        work_folder = Path(memory, f"heating_simulator_{run['id']}")
        outcome: dict[str, Any] = {}
        try:
            await _finish(self._hass.async_add_executor_job(self._prepare, folder, work_folder, run, scenario))
            await async_process_requirements(self._hass, DOMAIN, [REQUIREMENT], False)
            outcome |= await self._execute(run, folder, work_folder)
            if (folder / "debug").is_dir():  # also after a failure, when it matters most
                outcome["debug_bytes"] = await _finish(self._hass.async_add_executor_job(pack_debug, folder))
        except asyncio.CancelledError:
            outcome.setdefault("status", "cancelled")
        except RequirementsNotFound:
            outcome |= {"status": "failed", "error": f"Could not install {REQUIREMENT}. See the Home Assistant log."}
        except Exception:
            _LOGGER.exception("Simulation failed")
            outcome |= {"status": "failed", "error": "Unexpected error. See the Home Assistant log."}
        outcome["finished"] = dt_util.utcnow().isoformat()
        try:
            await _finish(self._hass.async_add_executor_job(self._close, folder, work_folder, {**run, **outcome}))
            await self._prune()
        except OSError as err:
            _LOGGER.exception("Could not store the simulation result")
            outcome |= {"status": "failed", "error": f"The result could not be saved: {err.strerror or err}"}
        finally:
            # Last, because a run can be deleted as soon as it is no longer running.
            run |= outcome
            self._changed()

    def _prepare(self, folder: Path, work_folder: Path, run: dict[str, Any], scenario: dict[str, Any]) -> None:
        work_folder.mkdir(mode=0o700)
        folder.mkdir(parents=True, exist_ok=True)
        # JSON is also YAML, and it accepts the text types that live settings can hold.
        (folder / "scenario.yaml").write_text(json.dumps(scenario, cls=JSONEncoder, indent=2))
        self._write_run(folder, run)

    def _close(self, folder: Path, work_folder: Path, run: dict[str, Any]) -> None:
        for unfinished in (work_folder, folder / "debug"):
            shutil.rmtree(unfinished, ignore_errors=True)
        self._write_run(folder, run)

    @staticmethod
    def _write_run(folder: Path, run: dict[str, Any]) -> None:
        if folder.is_dir():
            temporary = folder / "run.json.new"
            temporary.write_text(json.dumps(run))
            temporary.replace(folder / "run.json")

    def _environment(self, work_folder: Path) -> dict[str, str]:
        environment = {key: value for key, value in os.environ.items() if key not in _PRIVATE_ENVIRONMENT}
        # Packages that Home Assistant installed below its own folder.
        folder = self._hass.config.config_dir
        extra = [path for path in sys.path if path.startswith(folder + os.sep)]
        if extra:
            environment["PYTHONPATH"] = os.pathsep.join(extra)
        environment["PYTHONDONTWRITEBYTECODE"] = "1"
        environment["SIMRUNNER_FOLDER"] = str(work_folder)
        return environment

    async def _execute(self, run: dict[str, Any], folder: Path, work_folder: Path) -> dict[str, Any]:
        request = run["request"]
        debug = ("--debug", str(folder / "debug")) if request.get("debug") else ()
        process = await asyncio.create_subprocess_exec(
            sys.executable, "-m", "simrunner", str(folder / "scenario.yaml"),
            "--json", "--low-priority", "--csv", str(folder / "samples.csv"),
            "--repeats", str(request["repeats"]), "--jobs", str(request["jobs"]), *debug,
            cwd=Path(__file__).parent, env=self._environment(work_folder), start_new_session=True,
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE,
        )
        errors: deque[str] = deque(maxlen=20)

        async def follow() -> None:
            async for line in process.stderr:
                text = line.decode(errors="replace").strip()
                if match := _PROGRESS.search(text):
                    run["done"] = int(match[1])
                    self._changed()
                elif text:
                    errors.append(text)

        try:
            output, _ = await asyncio.gather(process.stdout.read(), follow())
            await process.wait()
        finally:
            await self._kill(process)
        try:
            result = json.loads(output)
        except ValueError:
            _LOGGER.error("The simulation runner stopped: %s", "\n".join(errors))
            return {"status": "failed", "error": errors[-1].removeprefix("Error: ") if errors else "The runner stopped"}
        failures = {item["variant"]: item["error"] for item in result["runs"] if "error" in item}
        problems = [f"{name}: {error}" for name, error in failures.items()]
        if not any(scores["runs"] for scores in result["summary"].values()):
            return {"status": "failed", "error": "; ".join(problems)}
        series = await self._hass.async_add_executor_job(read_series, folder / "samples.csv")
        await self._hass.async_add_executor_job(
            (folder / "series.json").write_text, json.dumps(series)
        )
        return {"status": "done", "summary": result["summary"], "warnings": run["warnings"] + problems}

    @staticmethod
    async def _kill(process: asyncio.subprocess.Process) -> None:
        """Stop the runner and every run it started; they share a process group."""
        if process.returncode is None:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            await process.wait()

    async def async_cancel(self) -> None:
        """Stop the current run, and wait until its processes are gone."""
        self._preparing = None
        if self._task and not self._task.done():
            if not self._task.cancelling():  # a second request must not interrupt the clean-up
                self._task.cancel()
            await asyncio.wait([self._task])

    async def async_series(self, run_id: str) -> dict[str, Any]:
        if run_id not in self._runs:
            raise RunError("That result no longer exists")
        file = self._folder / run_id / "series.json"
        return json.loads(await self._hass.async_add_executor_job(file.read_text))

    def folder(self, run_id: str) -> Path:
        return self._folder / run_id

    def debug_file(self, run_id: str) -> Path | None:
        """Return the debug output of a run, if it has any."""
        run = self._runs.get(run_id)
        return self._folder / run_id / "debug.zip" if run and run.get("debug_bytes") else None

    async def async_delete(self, run_id: str) -> None:
        run = self._runs.get(run_id)
        if run is None:
            return
        if run["status"] == "running":
            raise RunError("Stop the run before deleting it")
        del self._runs[run_id]
        await self._hass.async_add_executor_job(shutil.rmtree, self._folder / run_id, True)
        self._changed()

    async def _prune(self) -> None:
        for run in self.runs[KEEP_RUNS:]:
            await self.async_delete(run["id"])


# ---------------------------------------------------------------------------
# Websocket API used by the page
# ---------------------------------------------------------------------------

_TEMPERATURE = vol.All(vol.Coerce(float), vol.Range(min=5, max=30))
REQUEST_SCHEMA = vol.Schema({
    vol.Required("name"): vol.All(str, vol.Length(min=1, max=250)),
    vol.Required("room"): vol.Any(
        {vol.Required("building"): str, vol.Required("heating"): str}, {vol.Required("entry_id"): str}
    ),
    vol.Required("thermostats"): vol.All([{
        vol.Required("name"): vol.All(str, vol.Length(max=60)),
        vol.Required("source"): vol.In(["template", "existing"]),
        vol.Required("id"): str,
        vol.Optional("roles"): {str: vol.In([*thermostats.PLACEHOLDERS, thermostats.REMOVE])},
        vol.Optional("changes"): vol.Any(vol.All(str, vol.Length(max=5000)), dict),
        vol.Optional("code"): {str: str},
    }], vol.Length(min=1, max=MAX_VARIANTS)),
    vol.Required("comfort"): _TEMPERATURE,
    vol.Required("setback"): _TEMPERATURE,
    vol.Required("warm_from"): str,
    vol.Required("warm_until"): str,
    vol.Required("outdoor_mean"): vol.All(vol.Coerce(float), vol.Range(min=-30, max=25)),
    vol.Required("outdoor_swing"): vol.All(vol.Coerce(float), vol.Range(min=0.5, max=30)),
    vol.Required("days"): vol.All(int, vol.Range(min=1, max=31)),
    vol.Required("learning_days"): vol.All(int, vol.Range(min=0, max=30)),
    vol.Required("repeats"): vol.All(int, vol.Range(min=1, max=10)),
    vol.Required("jobs"): vol.All(int, vol.Range(min=1, max=32)),
    vol.Optional("debug", default=False): bool,
    # Only the actions offer these. Targets replace the daily schedule.
    vol.Optional("targets"): vol.All([{
        vol.Required("hour"): vol.All(vol.Coerce(float), vol.Range(min=0)), vol.Required("temperature"): _TEMPERATURE,
    }], vol.Length(min=1, max=1000)),
    vol.Optional("room_changes"): dict,
})


def _manager(hass: HomeAssistant) -> RunManager:
    return hass.data[DATA_RUNS]


def default_jobs() -> int:
    return max(1, min(2, (os.cpu_count() or 1) // 2))


async def available(hass: HomeAssistant) -> dict[str, Any]:
    """Return everything a comparison can be made from."""
    return {
        "buildings": [
            {"id": key, "name": item.name, "description": item.description}
            for key, item in profiles.BUILDINGS.items()
        ],
        "heating": [
            {"id": key, "name": item.name, "description": item.description}
            for key, item in profiles.HEATING.items()
        ],
        "combinations": profiles.combinations(),
        "rooms": [
            {"id": entry.entry_id, "name": entry.title} for entry in hass.config_entries.async_entries(DOMAIN)
        ],
        "templates": await thermostats.templates(hass),
        "existing": thermostats.existing(hass),
        "processors": os.cpu_count() or 1,
        "max_thermostats": MAX_VARIANTS,
    }


@websocket_api.require_admin
@websocket_api.websocket_command({vol.Required("type"): f"{DOMAIN}/runs/options"})
@websocket_api.async_response
async def _ws_options(hass, connection, msg) -> None:
    connection.send_result(msg["id"], await available(hass))


@websocket_api.require_admin
@websocket_api.websocket_command({vol.Required("type"): f"{DOMAIN}/runs/subscribe"})
@callback
def _ws_subscribe(hass, connection, msg) -> None:
    """Send the list of runs now and after every change."""
    @callback
    def send() -> None:
        connection.send_message(websocket_api.event_message(msg["id"], {"runs": _manager(hass).runs}))

    connection.subscriptions[msg["id"]] = _manager(hass).async_listen(send)
    connection.send_result(msg["id"])
    send()


@websocket_api.require_admin
@websocket_api.websocket_command({
    vol.Required("type"): f"{DOMAIN}/runs/start", vol.Required("request"): REQUEST_SCHEMA,
})
@websocket_api.async_response
async def _ws_start(hass, connection, msg) -> None:
    try:
        run_id = await _manager(hass).async_start(msg["request"])
    except RunError as err:
        connection.send_error(msg["id"], "cannot_start", str(err))
        return
    connection.send_result(msg["id"], {"id": run_id})


@websocket_api.require_admin
@websocket_api.websocket_command({vol.Required("type"): f"{DOMAIN}/runs/cancel"})
@websocket_api.async_response
async def _ws_cancel(hass, connection, msg) -> None:
    await _manager(hass).async_cancel()
    connection.send_result(msg["id"])


@websocket_api.require_admin
@websocket_api.websocket_command({
    vol.Required("type"): f"{DOMAIN}/runs/series", vol.Required("run_id"): str,
})
@websocket_api.async_response
async def _ws_series(hass, connection, msg) -> None:
    try:
        series = await _manager(hass).async_series(msg["run_id"])
    except (RunError, OSError, ValueError):
        connection.send_error(msg["id"], "not_found", "This run has no chart data")
        return
    connection.send_result(msg["id"], series)


@websocket_api.require_admin
@websocket_api.websocket_command({vol.Required("type"): f"{DOMAIN}/runs/delete", vol.Required("run_id"): str})
@websocket_api.async_response
async def _ws_delete(hass, connection, msg) -> None:
    try:
        await _manager(hass).async_delete(msg["run_id"])
    except RunError as err:
        connection.send_error(msg["id"], "cannot_delete", str(err))
        return
    connection.send_result(msg["id"])


class DebugView(HomeAssistantView):
    """Download the debug output of a run."""

    url = f"/api/{DOMAIN}/runs/{{run_id}}/debug"
    name = f"api:{DOMAIN}:runs:debug"

    async def get(self, request: web.Request, run_id: str) -> web.StreamResponse:
        if not request[KEY_HASS_USER].is_admin:
            raise web.HTTPForbidden
        manager = request.app[KEY_HASS].data.get(DATA_RUNS)
        if manager is None or (file := manager.debug_file(run_id)) is None:
            raise web.HTTPNotFound
        return web.FileResponse(
            file, headers={"Content-Disposition": f'attachment; filename="simulation-{run_id}.zip"'}
        )


PANEL_URL = "heating-simulator"
_FRONTEND = Path(__file__).parent / "frontend"


async def async_setup_page(hass: HomeAssistant) -> None:
    """Add the sidebar page, once, where there is a user interface to add it to."""
    if DATA_RUNS in hass.data or not {"frontend", "http"} <= hass.config.components:
        return
    from homeassistant.components import panel_custom  # noqa: PLC0415 - needs the frontend
    from homeassistant.components.http import StaticPathConfig  # noqa: PLC0415

    manager = hass.data[DATA_RUNS] = RunManager(hass)
    await manager.async_load()
    from .actions import async_register_actions  # noqa: PLC0415 - it imports this module

    async_register_actions(hass)
    script = _FRONTEND / "panel.js"
    version = int((await hass.async_add_executor_job(script.stat)).st_mtime)
    url = f"/{DOMAIN}_static"
    if not hass.data.get(f"{DATA_RUNS}_registered"):  # these cannot be taken away again
        await hass.http.async_register_static_paths([StaticPathConfig(url, str(_FRONTEND), False)])
        for command in (_ws_options, _ws_subscribe, _ws_start, _ws_cancel, _ws_series, _ws_delete):
            websocket_api.async_register_command(hass, command)
        hass.http.register_view(DebugView())
        hass.data[f"{DATA_RUNS}_registered"] = True
    await panel_custom.async_register_panel(
        hass, PANEL_URL, "heating-simulator-panel",
        sidebar_title="Heating Simulator", sidebar_icon="mdi:home-thermometer-outline",
        module_url=f"{url}/panel.js?v={version}", require_admin=True,
    )


async def async_remove_page(hass: HomeAssistant) -> None:
    """Take the page away and stop any run, once no simulated room is left."""
    manager = hass.data.pop(DATA_RUNS, None)
    if manager is None:
        return
    from homeassistant.components import frontend  # noqa: PLC0415

    from .actions import async_remove_actions  # noqa: PLC0415

    async_remove_actions(hass)

    frontend.async_remove_panel(hass, PANEL_URL)
    await manager.async_cancel()
