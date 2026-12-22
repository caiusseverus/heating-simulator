"""Find thermostats that can be simulated, and copy their settings.

A copy is only ever read from the live entry. Its entities are swapped for the
simulated room's before it is handed to the runner.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
from typing import Any

from homeassistant import config_entries, loader
from homeassistant.const import Platform
from homeassistant.core import HomeAssistant, valid_entity_id
from homeassistant.helpers import entity_registry as er

from .const import DOMAIN

VTHERM = "versatile_thermostat"
SMARTPI = "vtherm_smartpi"

# What a thermostat's entity can stand for in the simulated room.
ROOM_TEMP, OUTDOOR_TEMP, SWITCH, VALVE, REMOVE = "room", "outdoor", "switch", "valve", "remove"
WATER_TEMP = "water"
TRV, TRV_OPENING, TRV_CLOSING = "trv", "trv_opening", "trv_closing"
PLACEHOLDERS = {
    ROOM_TEMP: "{room:temperature}",
    OUTDOOR_TEMP: "{room:external_temp}",
    WATER_TEMP: "{room:flow_temperature}",
    SWITCH: "{room:heater_switch}",
    VALVE: "{room:power_input}",
    TRV: "{room:trv}",
    TRV_OPENING: "{room:trv_opening}",
    TRV_CLOSING: "{room:trv_closing}",
}
_GONE = object()
# What some Versatile Thermostat settings always hold.
_VTHERM_ROLES = {
    "opening_degree_entity_ids": TRV_OPENING, "closing_degree_entity_ids": TRV_CLOSING,
    # They correct the thermometer of a real TRV. The simulated one needs no correction.
    "sync_entity_ids": REMOVE, "offset_calibration_entity_ids": REMOVE,
    # Often helpers that look like a switch.
    "presence_sensor_entity_id": REMOVE, "motion_sensor_entity_id": REMOVE, "window_sensor_entity_id": REMOVE,
}
_SWITCHES = {"switch", "input_boolean", "light", "fan"}
_VALVES = {"number", "input_number", "valve"}
_ENTITY_DOMAINS = {platform.value for platform in Platform} | {
    "input_boolean", "input_number", "input_select", "input_datetime", "input_text",
    "person", "group", "zone", "timer", "schedule", "counter", "sun", "automation", "script",
}
# Features that need sensors the simulated room does not have.
_VTHERM_FEATURES_OFF = (
    "use_window_feature", "use_motion_feature", "use_power_feature", "use_presence_feature",
    "use_central_boiler_feature", "sync_device_internal_temp",
)
_VTHERM_BASE = {
    "name": "Thermostat", "temperature_sensor_entity_id": PLACEHOLDERS[ROOM_TEMP],
    "external_temperature_sensor_entity_id": PLACEHOLDERS[OUTDOOR_TEMP],
    "cycle_min": 5, "temp_min": 7, "temp_max": 30, "step_temperature": 0.1,
    "use_central_mode": False, "use_main_central_config": False,
    "minimal_activation_delay": 0, "minimal_deactivation_delay": 0,
    "safety_delay_min": 60, "safety_min_on_percent": 0.5, "safety_default_on_percent": 0.1,
    **dict.fromkeys(_VTHERM_FEATURES_OFF[:4], False),
}


class CopyError(Exception):
    """A thermostat cannot be simulated as asked."""


@dataclass
class Copy:
    """A thermostat ready for a scenario file."""

    thermostat: dict[str, Any]
    unknown_settings: list[str]
    needs_trv: bool


def _is_entity(value: Any) -> bool:
    return isinstance(value, str) and valid_entity_id(value) and value.split(".")[0] in _ENTITY_DOMAINS


def _references(settings: Any, key: str = "") -> dict[str, str]:
    """Return each entity in the settings, with the name of its setting."""
    if isinstance(settings, dict):
        return {e: k for name, item in settings.items() for e, k in _references(item, str(name)).items()}
    if isinstance(settings, (list, tuple)):
        return {e: k for item in settings for e, k in _references(item, key).items()}
    return {settings: key} if _is_entity(settings) else {}


def _suggest(hass: HomeAssistant, entity_id: str, setting: str) -> str:
    """Guess what an entity stands for. The page lets the user correct it."""
    domain = entity_id.split(".")[0]
    if setting in _VTHERM_ROLES:
        return _VTHERM_ROLES[setting]
    if domain == "climate" and setting == "underlying_entity_ids":
        return TRV
    if domain in _SWITCHES:
        return SWITCH
    if domain in _VALVES and "temp" not in setting:
        return VALVE
    if domain in {"sensor", "number", "input_number"}:
        if any(word in setting for word in ("external", "outdoor", "outside")):
            return OUTDOOR_TEMP
        if any(word in setting for word in ("water", "flow")):
            return WATER_TEMP
        state = hass.states.get(entity_id)
        unit = state.attributes.get("unit_of_measurement") if state else None
        if "last_seen" in setting:
            return REMOVE  # a time, although the name of the setting mentions temperature
        if unit in ("°C", "°F") or "temp" in setting or setting == "target_sensor":
            return ROOM_TEMP
    return REMOVE


def _merged(entry: config_entries.ConfigEntry) -> dict[str, Any]:
    return {**entry.data, **entry.options}


def _regulates_valve(entry: config_entries.ConfigEntry) -> bool:
    """Tell whether it sets a TRV's valve itself, instead of leaving that to the TRV."""
    settings = _merged(entry)
    return (
        entry.domain == VTHERM
        and settings.get("auto_regulation_mode") == "auto_regulation_valve"
        and bool(settings.get("opening_degree_entity_ids"))
    )


def _companions(hass: HomeAssistant, entry: config_entries.ConfigEntry) -> list[config_entries.ConfigEntry]:
    """Return other entries this thermostat takes settings from."""
    if entry.domain != VTHERM:
        return []
    central = [
        other for other in hass.config_entries.async_entries(VTHERM)
        if other.data.get("thermostat_type") == "thermostat_central_config" and other is not entry
    ]

    def is_for_this(plugin: config_entries.ConfigEntry) -> bool:
        # A plugin entry made for one thermostat does not apply to the others.
        return _merged(plugin).get("target_vtherm_unique_id") in (None, "", entry.unique_id, entry.entry_id)

    plugins = [
        # Named after its algorithm. Others, such as a dashboard, have no part in the control.
        other for other in hass.config_entries.async_entries(f"vtherm_{_merged(entry).get('proportional_function')}")
        if is_for_this(other)
    ]
    return central + plugins


def _entities(hass: HomeAssistant, entry: config_entries.ConfigEntry) -> dict[str, tuple[str, str]]:
    """Return each entity a copy would refer to, with the name of its setting and its suggested role."""
    own = _references(_merged(entry))
    found = {}
    for item in (*_companions(hass, entry), entry):
        # Subentries can name entities as well.
        for settings in (*(dict(sub.data) for sub in item.subentries.values()), _merged(item)):
            for entity, setting in _references(settings).items():
                role = _suggest(hass, entity, setting)
                if role == ROOM_TEMP and entity not in own:
                    role = REMOVE  # The thermostat itself names its room sensor. This is some other temperature.
                found[entity] = (setting, role)
    return found


def existing(hass: HomeAssistant) -> list[dict[str, Any]]:
    """List thermostats set up in the user interface that can be copied."""
    registry = er.async_get(hass)
    found = []
    for entry in hass.config_entries.async_entries():
        if entry.domain == DOMAIN or entry.disabled_by:
            continue
        climates = [
            entity for entity in er.async_entries_for_config_entry(registry, entry.entry_id)
            if entity.domain == "climate"
        ]
        references = _references(_merged(entry))
        # Without entities of its own to control, it is a real device, not a
        # thermostat algorithm, and running it could contact that device.
        if not climates or not references:
            continue
        entities = _entities(hass, entry)
        roles = {entity: entities[entity][1] for entity in references}
        problem = None
        if any(entity.startswith("climate.") for entity in references) and not _regulates_valve(entry):
            problem = (
                "It controls another thermostat, and only Versatile Thermostats that set the valve of a TRV "
                "directly can be simulated."
            )
        elif not {SWITCH, VALVE, TRV_OPENING} & set(roles.values()):
            problem = "No switch or valve was found in its settings."
        found.append({
            "id": entry.entry_id,
            "name": entry.title,
            "integration": entry.domain,
            "problem": problem,
            "entities": [
                {"entity_id": entity, "setting": setting, "role": role}
                for entity, (setting, role) in entities.items()
            ],
            "settings": {
                key: value for key, value in _merged(entry).items() if isinstance(value, (bool, int, float, str))
            },
        })
    return sorted(found, key=lambda item: item["name"].lower())


async def _is_installed(hass: HomeAssistant, domain: str) -> bool:
    try:
        await loader.async_get_integration(hass, domain)
    except loader.IntegrationNotFound:
        return False
    return True


TEMPLATES = ("generic", "tpi", "smartpi")


async def templates(hass: HomeAssistant) -> list[dict[str, Any]]:
    """List thermostats with default settings, for the integrations installed here."""
    found = [{"id": "generic", "name": "Generic thermostat, ±0.3 °C", "integration": "generic_thermostat"}]
    if await _is_installed(hass, VTHERM):
        found.append({"id": "tpi", "name": "Versatile Thermostat, TPI defaults", "integration": VTHERM})
        if await _is_installed(hass, SMARTPI):
            found.append({"id": "smartpi", "name": "Versatile Thermostat, SmartPI defaults", "integration": SMARTPI})
    return found


async def _flow_version(hass: HomeAssistant, domain: str) -> dict[str, int]:
    integration = await loader.async_get_integration(hass, domain)
    await integration.async_get_platform("config_flow")
    handler = config_entries.HANDLERS[domain]
    return {"version": handler.VERSION, "minor_version": handler.MINOR_VERSION}


async def _from_template(hass: HomeAssistant, key: str, electric: bool) -> tuple[list[dict[str, Any]], str]:
    if key == "generic":
        return [{
            "id": "thermostat", "domain": "generic_thermostat", "title": "Thermostat",
            **await _flow_version(hass, "generic_thermostat"),
            "options": {
                "name": "Thermostat", "heater": PLACEHOLDERS[SWITCH], "target_sensor": PLACEHOLDERS[ROOM_TEMP],
                "ac_mode": False, "cold_tolerance": 0.3, "hot_tolerance": 0.3,
            },
        }], SWITCH
    if key not in TEMPLATES:
        raise CopyError("That thermostat no longer exists")
    role = SWITCH if electric else VALVE
    data = {
        **_VTHERM_BASE,
        "thermostat_type": f"thermostat_over_{role}",
        "underlying_entity_ids": [PLACEHOLDERS[role]],
        "proportional_function": key,
    }
    entries = []
    if key == "tpi":
        data |= {"tpi_coef_int": 0.6, "tpi_coef_ext": 0.01}
    else:
        version = await _flow_version(hass, SMARTPI)
        constants = await (await loader.async_get_integration(hass, SMARTPI)).async_get_platform("const")
        entries.append({
            # SmartPI finds the settings for all thermostats by this unique ID.
            "id": "smartpi", "domain": SMARTPI, "title": "SmartPI", "unique_id": SMARTPI, **version,
            "data": dict(getattr(constants, "DEFAULT_OPTIONS", {})),
        })
    entries.append({
        "id": "thermostat", "domain": VTHERM, "title": "Thermostat", "unique_id": "thermostat",
        **await _flow_version(hass, VTHERM), "data": data,
    })
    return entries, role


def _swap(settings: Any, roles: dict[str, str]) -> Any:
    """Replace entities by role, leaving out those with no part in the simulation."""
    if isinstance(settings, dict):
        swapped = {key: _swap(item, roles) for key, item in settings.items()}
        return {key: item for key, item in swapped.items() if item is not _GONE}
    if isinstance(settings, (list, tuple)):
        items = []
        for item in settings:
            swapped = _swap(item, roles)
            # Several radiators in one zone become the one that is simulated.
            # Items without an entity stay as they are, repeats included.
            if swapped is not _GONE and (swapped == item or swapped not in items):
                items.append(swapped)
        return items
    if _is_entity(settings):
        return PLACEHOLDERS.get(roles[settings], _GONE)
    return settings


def _copy_entry(entry: config_entries.ConfigEntry, roles: dict[str, str]) -> dict[str, Any]:
    data, options = (_swap(copy.deepcopy(dict(part)), roles) for part in (entry.data, entry.options))
    if entry.domain == VTHERM:
        for part in (data, options):
            part.update({key: False for key in _VTHERM_FEATURES_OFF if key in part})
    return {
        # The same IDs, because entries may refer to one another by them.
        "id": entry.entry_id, "domain": entry.domain, "title": entry.title, "unique_id": entry.unique_id,
        "version": entry.version, "minor_version": entry.minor_version, "data": data, "options": options,
        "subentries": [
            {**item, "data": _swap(dict(item["data"]), roles)}
            for item in (sub.as_dict() for sub in entry.subentries.values())
        ],
    }


def _change(entries: list[dict[str, Any]], changes: dict[str, Any]) -> list[str]:
    """Apply changed settings, and return the names that no entry already had."""
    unknown = []
    main = entries[-1]
    for key, value in changes.items():
        domain_entries = [entry for entry in entries if entry["domain"] == key]
        if domain_entries and isinstance(value, dict):
            unknown += _change(domain_entries, value)
            continue
        owners = [
            (entry, part) for entry in entries for part in ("options", "data") if key in entry.get(part, {})
        ]
        if not owners:
            owners = [(main, "options" if main.get("options") else "data")]
            unknown.append(key)
        # In every place that has it, because one entry's settings can override another's.
        for entry, part in owners:
            entry.setdefault(part, {})[key] = value
    return unknown


async def _custom_folders(hass: HomeAssistant, domains: set[str]) -> dict[str, str]:
    """Return the folders of custom integrations, with those they depend on."""
    folders: dict[str, str] = {}
    waiting = list(domains)
    while waiting:
        domain = waiting.pop()
        integration = await loader.async_get_integration(hass, domain)
        if integration.is_built_in or domain in folders:
            continue
        folders[domain] = str(integration.file_path)
        waiting += integration.dependencies
    return folders


async def prepare(hass: HomeAssistant, wanted: dict[str, Any], electric: bool) -> Copy:
    """Turn a choice made on the page into a scenario's thermostat."""
    changes = wanted.get("changes") or {}
    needs_trv = False
    if wanted["source"] == "template":
        entries, role = await _from_template(hass, wanted["id"], electric)
    else:
        entry = hass.config_entries.async_get_entry(wanted["id"])
        if entry is None or entry.domain == DOMAIN:
            raise CopyError("That thermostat no longer exists")
        if any(entity.startswith("climate.") for entity in _references(_merged(entry))) and not _regulates_valve(entry):
            raise CopyError(f"{entry.title} controls another thermostat, but does not set its valve directly")
        companions = _companions(hass, entry)
        roles = {entity: role for entity, (_, role) in _entities(hass, entry).items()}
        roles |= {e: r for e, r in (wanted.get("roles") or {}).items() if e in roles}
        if electric:
            roles = {e: REMOVE if r == WATER_TEMP else r for e, r in roles.items()}
        controls = [roles[entity] for entity in _references(_merged(entry)) if roles[entity] in (SWITCH, VALVE, TRV_OPENING)]
        if not controls:
            raise CopyError(f"{entry.title} has no switch or valve to control")
        if ROOM_TEMP not in roles.values():
            raise CopyError(f"{entry.title} has no room temperature sensor")
        needs_trv = TRV_OPENING in controls
        # A TRV moves the same valve.
        role = VALVE if needs_trv else controls[0]
        entries = [_copy_entry(item, roles) for item in (*companions, entry)]
        if electric:
            for item in entries:
                for part in (item["data"], item["options"]):
                    if "smart_pi_water_curve" in part:
                        part["smart_pi_water_curve"] = False  # no water in the room
    unknown = _change(entries, changes)
    # Plugins last. A new Versatile Thermostat then starts its algorithm once it is
    # registered, which SmartPI needs before it can add its diagnostics sensor.
    entries.sort(key=lambda entry: entry["domain"].startswith("vtherm_"))
    return Copy(
        {
            "actuator": PLACEHOLDERS[role],
            "integrations": await _custom_folders(hass, {entry["domain"] for entry in entries}),
            "entries": entries,
        },
        unknown,
        needs_trv,
    )
