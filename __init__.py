"""Heating Simulator integration for Home Assistant."""
from __future__ import annotations

import copy
import logging
import math
import time
from datetime import timedelta
from typing import Any

import voluptuous as vol

from homeassistant.config_entries import ConfigEntry
from homeassistant.const import EVENT_HOMEASSISTANT_STOP, Platform
from homeassistant.core import HomeAssistant, ServiceCall, callback
from homeassistant.exceptions import ServiceValidationError
from homeassistant.helpers import config_validation as cv
from homeassistant.helpers.event import (
    async_track_state_change_event,
    async_track_time_interval,
)
from homeassistant.helpers.service import async_extract_config_entry_ids
from homeassistant.helpers.storage import Store
from homeassistant.util import dt as dt_util

from .const import (
    DOMAIN,
    # shared
    CONF_MODEL_TYPE,
    CONF_INITIAL_TEMP,
    CONF_EXTERNAL_TEMP,
    CONF_EXTERNAL_TEMP_FIXED,
    CONF_UPDATE_INTERVAL,
    CONF_SIMULATE_TRV,
    # simple
    CONF_HEATER_POWER,
    CONF_HEAT_LOSS_COEFF,
    CONF_THERMAL_MASS,
    CONF_THERMAL_INERTIA,
    # R2C2
    CONF_C_AIR,
    CONF_C_FABRIC,
    CONF_R_FABRIC,
    CONF_R_EXT,
    CONF_R_INF,
    CONF_HEATER_POWER_R2C2,
    CONF_SOLAR_ENTITY,
    CONF_SOLAR_FIXED,
    CONF_WINDOW_AREA,
    CONF_WINDOW_TRANSMITTANCE,
    # radiator
    CONF_FLOW_TEMP,
    CONF_FLOW_TEMP_ENTITY,
    CONF_C_RAD,
    CONF_K_RAD,
    CONF_RAD_EXPONENT,
    CONF_RAD_CONVECTIVE_FRACTION,
    CONF_FLOW_RATE_MAX,
    CONF_HEAT_LOSS_COEFF_RAD,
    CONF_C_ROOM_RAD,
    CONF_PIPE_DELAY,
    CONF_VALVE_CHARACTERISTIC,
    CONF_VALVE_CURVE,
    # model types
    MODEL_SIMPLE,
    MODEL_R2C2,
    MODEL_RADIATOR,
    MODEL_R2C2_RADIATOR,
    # defaults — simple
    DEFAULT_HEATER_POWER,
    DEFAULT_HEAT_LOSS_COEFF,
    DEFAULT_THERMAL_MASS,
    DEFAULT_THERMAL_INERTIA,
    # defaults — R2C2
    DEFAULT_C_AIR,
    DEFAULT_C_FABRIC,
    DEFAULT_R_FABRIC,
    DEFAULT_R_EXT,
    DEFAULT_R_INF,
    DEFAULT_HEATER_POWER_R2C2,
    DEFAULT_SOLAR_FIXED,
    DEFAULT_WINDOW_AREA,
    DEFAULT_WINDOW_TRANSMITTANCE,
    # defaults — radiator
    DEFAULT_FLOW_TEMP,
    DEFAULT_C_RAD,
    DEFAULT_K_RAD,
    DEFAULT_RAD_EXPONENT,
    DEFAULT_RAD_CONVECTIVE_FRACTION,
    DEFAULT_FLOW_RATE_MAX,
    DEFAULT_HEAT_LOSS_COEFF_RAD,
    DEFAULT_C_ROOM_RAD,
    DEFAULT_PIPE_DELAY,
    DEFAULT_VALVE_CHARACTERISTIC,
    # defaults — shared
    DEFAULT_INITIAL_TEMP,
    DEFAULT_EXTERNAL_TEMP_FIXED,
    DEFAULT_UPDATE_INTERVAL,
    # reset action
    ACTION_RESET,
    ACTION_SET_WEATHER,
    PRESET_COLD_START,
    PRESET_OVERNIGHT,
    PRESET_ROOM_TEMPERATURE,
    RESET_PRESETS,
    # F-11 external temp profile
    CONF_EXT_TEMP_PROFILE_ENABLED, CONF_EXT_TEMP_BASE, CONF_EXT_TEMP_AMPLITUDE,
    CONF_EXT_TEMP_MIN_HOUR, CONF_EXT_TEMP_MAX_HOUR,
    DEFAULT_EXT_TEMP_PROFILE_ENABLED, DEFAULT_EXT_TEMP_BASE, DEFAULT_EXT_TEMP_AMPLITUDE,
    DEFAULT_EXT_TEMP_MIN_HOUR, DEFAULT_EXT_TEMP_MAX_HOUR,
    # F-05 occupancy
    CONF_EXTRA_HEAT, CONF_OCCUPANCY_ENABLED, CONF_OCCUPANCY_MAX_OCCUPANTS, CONF_OCCUPANCY_COOKING_POWER,
    CONF_OCCUPANCY_COOKING_DURATION, CONF_OCCUPANCY_COOKING_EVENTS_PER_DAY, CONF_OCCUPANCY_SEED,
    DEFAULT_EXTRA_HEAT, DEFAULT_OCCUPANCY_ENABLED, DEFAULT_OCCUPANCY_MAX_OCCUPANTS, DEFAULT_OCCUPANCY_COOKING_POWER,
    DEFAULT_OCCUPANCY_COOKING_DURATION, DEFAULT_OCCUPANCY_COOKING_EVENTS_PER_DAY, DEFAULT_OCCUPANCY_SEED,
    # F-06, F-14 weather
    CONF_WIND_SPEED, CONF_WIND_COEFFICIENT, CONF_RAIN_INTENSITY, CONF_RAIN_MOISTURE_FACTOR,
    DEFAULT_WIND_SPEED, DEFAULT_WIND_COEFFICIENT, DEFAULT_RAIN_INTENSITY, DEFAULT_RAIN_MOISTURE_FACTOR,
)
from .thermal_model import (
    SimpleThermalModel,
    R2C2ThermalModel,
    WetRadiatorModel,
    R2C2RadiatorModel,
    parse_valve_curve,
)
from .disturbances import ExternalTempProfile, OccupancyProfile, WeatherProfile
from .compensation import CompensationResult, FlowCompensation
from .trv import Trv

_LOGGER = logging.getLogger(__name__)

PLATFORMS = [Platform.SENSOR, Platform.NUMBER, Platform.SWITCH, Platform.CLIMATE]
_STORAGE_VERSION = 1
_SAVE_DELAY_SECONDS = 30

_SET_WEATHER_SERVICE_SCHEMA = vol.Schema(
    {
        **cv.TARGET_SERVICE_FIELDS,
        vol.Optional("wind_speed_m_s"): vol.All(vol.Coerce(float), vol.Range(min=0, max=50)),
        vol.Optional("rain_intensity_fraction"): vol.All(vol.Coerce(float), vol.Range(min=0, max=1)),
    }
)

_RESET_SERVICE_SCHEMA = vol.Schema(
    {
        **cv.TARGET_SERVICE_FIELDS,
        vol.Optional("preset"): vol.In(
            [PRESET_COLD_START, PRESET_OVERNIGHT, PRESET_ROOM_TEMPERATURE]
        ),
        vol.Optional("t_room"):   vol.Coerce(float),
        vol.Optional("t_fabric"): vol.Coerce(float),
        vol.Optional("t_rad"):    vol.Coerce(float),
    }
)


async def _async_target_simulators(call: ServiceCall) -> list[HeatingSimulator]:
    """Return the targeted simulators, or every simulator without a target."""
    simulators: dict[str, HeatingSimulator] = call.hass.data[DOMAIN]
    if not any(str(field) in call.data for field in cv.TARGET_SERVICE_FIELDS):
        return list(simulators.values())
    entry_ids = await async_extract_config_entry_ids(call)
    targeted = [sim for entry_id, sim in simulators.items() if entry_id in entry_ids]
    if not targeted:
        raise ServiceValidationError("The target does not include a loaded Heating Simulator")
    return targeted


async def async_setup_entry(hass: HomeAssistant, entry: ConfigEntry) -> bool:
    """Set up Heating Simulator from a config entry."""
    hass.data.setdefault(DOMAIN, {})
    config = {**entry.data, **entry.options}
    simulator = HeatingSimulator(hass, entry, config)
    hass.data[DOMAIN][entry.entry_id] = simulator
    await simulator.async_restore_persisted_state()
    await hass.config_entries.async_forward_entry_setups(entry, PLATFORMS)
    await simulator.async_start()
    entry.async_on_unload(entry.add_update_listener(_async_update_options))

    async def _handle_reset(call: ServiceCall) -> None:
        for sim in await _async_target_simulators(call):
            sim.reset_model(
                t_room=call.data.get("t_room"),
                t_fabric=call.data.get("t_fabric"),
                t_rad=call.data.get("t_rad"),
                preset=call.data.get("preset"),
            )

    if "frontend" in hass.config.components:
        from .runs import async_setup_page  # noqa: PLC0415 - a simulated Home Assistant has no page

        await async_setup_page(hass)

    if not hass.services.has_service(DOMAIN, ACTION_RESET):
        hass.services.async_register(
            DOMAIN,
            ACTION_RESET,
            _handle_reset,
            schema=_RESET_SERVICE_SCHEMA,
        )

    async def _handle_set_weather(call: ServiceCall) -> None:
        for sim in await _async_target_simulators(call):
            sim.set_weather(
                wind_speed_m_s=call.data.get("wind_speed_m_s"),
                rain_intensity_fraction=call.data.get("rain_intensity_fraction"),
            )

    if not hass.services.has_service(DOMAIN, ACTION_SET_WEATHER):
        hass.services.async_register(
            DOMAIN,
            ACTION_SET_WEATHER,
            _handle_set_weather,
            schema=_SET_WEATHER_SERVICE_SCHEMA,
        )

    return True


async def async_migrate_entry(hass: HomeAssistant, entry: ConfigEntry) -> bool:
    """Migrate config entries to the current schema version (2).

    All parameters added across versions are optional with zero/False defaults,
    so no data transformation is ever required between any two versions.
    This handler stamps entries stored at any version ≤ 2 up to version 2,
    eliminating the "migration handler not found" errors on startup.

    If the stored version is somehow higher than what the code supports,
    we refuse the migration and log an error rather than silently corrupting
    the entry.
    """
    _LOGGER.debug(
        "Migrating %s entry %s from version %s to version 2",
        DOMAIN,
        entry.entry_id,
        entry.version,
    )

    if entry.version > 2:
        _LOGGER.error(
            "Cannot migrate %s entry %s: stored version %s is newer than "
            "the integration supports (2). Upgrade the integration.",
            DOMAIN,
            entry.entry_id,
            entry.version,
        )
        return False

    # version 1 → 2 and version 2 → 2: no data transformation needed
    hass.config_entries.async_update_entry(entry, version=2)
    _LOGGER.info(
        "Migrated %s entry %s to version 2 (no data changes needed)",
        DOMAIN,
        entry.entry_id,
    )
    return True


async def async_unload_entry(hass: HomeAssistant, entry: ConfigEntry) -> bool:
    """Unload a config entry."""
    unload_ok = await hass.config_entries.async_unload_platforms(entry, PLATFORMS)
    if not unload_ok:
        return False

    domain_data = hass.data.get(DOMAIN)
    simulator: HeatingSimulator | None = None
    if domain_data is not None:
        simulator = domain_data.get(entry.entry_id)
    if simulator is not None:
        simulator.async_stop()
        # Finish writing before a reload can read the snapshot back.
        await simulator.async_save_persisted_state()
    if domain_data is not None:
        domain_data.pop(entry.entry_id, None)
    # Remove the service only when the last instance is unloaded
    if domain_data is not None and not domain_data:
        hass.services.async_remove(DOMAIN, ACTION_RESET)
        hass.services.async_remove(DOMAIN, ACTION_SET_WEATHER)
    return True


async def async_remove_entry(hass: HomeAssistant, entry: ConfigEntry) -> None:
    """Remove the page with the last simulated room."""
    if "frontend" in hass.config.components and not hass.config_entries.async_entries(DOMAIN):
        from .runs import async_remove_page  # noqa: PLC0415

        await async_remove_page(hass)


async def _async_update_options(hass: HomeAssistant, entry: ConfigEntry) -> None:
    await hass.config_entries.async_reload(entry.entry_id)


# ---------------------------------------------------------------------------
# Coordinator
# ---------------------------------------------------------------------------

class HeatingSimulator:
    """
    Coordinates the active thermal model and exposes its state to HA entities.

    Responsibilities:
    - Instantiate the correct ThermalModel subclass from config.
    - Advance physics at input changes and scheduled publications.
    - Track external temperature, solar irradiance, and flow temperature entities.
    - Provide a unified set_power_fraction / set_pwm_switch API for entities.
    - Publish sensors on each tick; notify controls immediately on input changes.
    """

    # Settings that supply each restorable input. A saved live value is reused
    # only while these are unchanged, so edits made in Configure take effect.
    _INPUT_SETTINGS = {
        "external_temperature": (
            (CONF_EXTERNAL_TEMP_FIXED, DEFAULT_EXTERNAL_TEMP_FIXED),
            (CONF_EXTERNAL_TEMP, ""),
            (CONF_EXT_TEMP_PROFILE_ENABLED, DEFAULT_EXT_TEMP_PROFILE_ENABLED),
        ),
        "solar_irradiance": (
            (CONF_SOLAR_FIXED, DEFAULT_SOLAR_FIXED),
            (CONF_SOLAR_ENTITY, ""),
        ),
        "flow_temperature": (
            (CONF_FLOW_TEMP, DEFAULT_FLOW_TEMP),
            (CONF_FLOW_TEMP_ENTITY, ""),
        ),
        "wind_speed_m_s": ((CONF_WIND_SPEED, DEFAULT_WIND_SPEED),),
        "rain_intensity_fraction": ((CONF_RAIN_INTENSITY, DEFAULT_RAIN_INTENSITY),),
    }

    def __init__(
        self,
        hass: HomeAssistant,
        entry: ConfigEntry,
        config: dict[str, Any],
    ) -> None:
        self.hass = hass
        self.entry = entry
        self.config = config

        self.model_type: str = config.get(CONF_MODEL_TYPE, MODEL_SIMPLE)
        self.update_interval: int = int(config.get(CONF_UPDATE_INTERVAL, DEFAULT_UPDATE_INTERVAL))

        initial_temp = float(config.get(CONF_INITIAL_TEMP, DEFAULT_INITIAL_TEMP))
        initial_ext = float(config.get(CONF_EXTERNAL_TEMP_FIXED, DEFAULT_EXTERNAL_TEMP_FIXED))

        self.model = self._build_model(config, initial_temp, initial_ext)
        self.compensation = (
            FlowCompensation.from_config(config)
            if self.model_type in (MODEL_RADIATOR, MODEL_R2C2_RADIATOR)
            else None
        )
        self.compensation_result: CompensationResult | None = None
        self.trv = Trv() if config.get(CONF_SIMULATE_TRV) else None
        self._manual_flow_temperature = getattr(self.model, "flow_temperature", None)
        self._next_compensation_time: float | None = None
        self._unsub_compensation = None

        self._pwm_on: bool = False
        self._listeners: list = []
        self._control_listeners: list = []
        self._last_update_time: float | None = None
        self._unsub_interval = None
        self._unsub_ext_temp = None
        self._unsub_solar = None
        self._unsub_flow_temp = None
        self._unsub_stop = None

        # Simulated time counter (seconds since midnight of day 0).
        # Seeded from the real wall-clock so that simulated day aligns with the
        # actual calendar day.
        import datetime as _dt
        _now = _dt.datetime.now()
        _midnight = _now.replace(hour=0, minute=0, second=0, microsecond=0)
        self._sim_time_s: float = (_now - _midnight).total_seconds()
        self._snapshot_restored: bool = False
        self._save_pending: bool = False
        self._storage = Store[dict[str, Any]](
            hass,
            _STORAGE_VERSION,
            f"{DOMAIN}.{entry.entry_id}",
        )

        # Disturbance profiles — rebuilt from config on each reload.
        cfg = config
        self._ext_temp_profile  = self._build_ext_temp_profile(cfg)
        self._extra_heat = float(cfg.get(CONF_EXTRA_HEAT, DEFAULT_EXTRA_HEAT))
        self._occupancy_profile = self._build_occupancy_profile(cfg)
        self._weather_profile   = self._build_weather_profile(cfg)

    @property
    def outdoor_profile_enabled(self) -> bool:
        return self._ext_temp_profile.enabled

    @property
    def snapshot_restored(self) -> bool:
        return self._snapshot_restored

    # ------------------------------------------------------------------
    # Model factory
    # ------------------------------------------------------------------

    def _build_model(self, cfg: dict, initial_temp: float, initial_ext: float):
        if self.model_type == MODEL_R2C2_RADIATOR:
            return R2C2RadiatorModel(
                flow_temperature=float(cfg.get(CONF_FLOW_TEMP, DEFAULT_FLOW_TEMP)),
                c_radiator=float(cfg.get(CONF_C_RAD, DEFAULT_C_RAD)),
                k_radiator=float(cfg.get(CONF_K_RAD, DEFAULT_K_RAD)),
                radiator_exponent=float(cfg.get(CONF_RAD_EXPONENT, DEFAULT_RAD_EXPONENT)),
                radiator_convective_fraction=float(
                    cfg.get(CONF_RAD_CONVECTIVE_FRACTION, DEFAULT_RAD_CONVECTIVE_FRACTION)
                ),
                flow_rate_max=float(cfg.get(CONF_FLOW_RATE_MAX, DEFAULT_FLOW_RATE_MAX)),
                pipe_delay=float(cfg.get(CONF_PIPE_DELAY, DEFAULT_PIPE_DELAY)),
                valve_characteristic=cfg.get(CONF_VALVE_CHARACTERISTIC, DEFAULT_VALVE_CHARACTERISTIC),
                valve_curve=parse_valve_curve(cfg.get(CONF_VALVE_CURVE, "")),
                c_air=float(cfg.get(CONF_C_AIR, DEFAULT_C_AIR)),
                c_fabric=float(cfg.get(CONF_C_FABRIC, DEFAULT_C_FABRIC)),
                r_fabric=float(cfg.get(CONF_R_FABRIC, DEFAULT_R_FABRIC)),
                r_ext=float(cfg.get(CONF_R_EXT, DEFAULT_R_EXT)),
                r_inf=float(cfg.get(CONF_R_INF, DEFAULT_R_INF)),
                window_area=float(cfg.get(CONF_WINDOW_AREA, DEFAULT_WINDOW_AREA)),
                window_transmittance=float(cfg.get(CONF_WINDOW_TRANSMITTANCE, DEFAULT_WINDOW_TRANSMITTANCE)),
                initial_temp=initial_temp,
                initial_external_temp=initial_ext,
                initial_solar=float(cfg.get(CONF_SOLAR_FIXED, DEFAULT_SOLAR_FIXED)),
            )
        elif self.model_type == MODEL_RADIATOR:
            return WetRadiatorModel(
                flow_temperature=float(cfg.get(CONF_FLOW_TEMP, DEFAULT_FLOW_TEMP)),
                c_radiator=float(cfg.get(CONF_C_RAD, DEFAULT_C_RAD)),
                k_radiator=float(cfg.get(CONF_K_RAD, DEFAULT_K_RAD)),
                radiator_exponent=float(cfg.get(CONF_RAD_EXPONENT, DEFAULT_RAD_EXPONENT)),
                flow_rate_max=float(cfg.get(CONF_FLOW_RATE_MAX, DEFAULT_FLOW_RATE_MAX)),
                heat_loss_coeff=float(cfg.get(CONF_HEAT_LOSS_COEFF_RAD, DEFAULT_HEAT_LOSS_COEFF_RAD)),
                c_room=float(cfg.get(CONF_C_ROOM_RAD, DEFAULT_C_ROOM_RAD)),
                pipe_delay=float(cfg.get(CONF_PIPE_DELAY, DEFAULT_PIPE_DELAY)),
                valve_characteristic=cfg.get(CONF_VALVE_CHARACTERISTIC, DEFAULT_VALVE_CHARACTERISTIC),
                valve_curve=parse_valve_curve(cfg.get(CONF_VALVE_CURVE, "")),
                initial_temp=initial_temp,
                initial_external_temp=initial_ext,
            )
        elif self.model_type == MODEL_R2C2:
            return R2C2ThermalModel(
                heater_power_watts=float(cfg.get(CONF_HEATER_POWER_R2C2, DEFAULT_HEATER_POWER_R2C2)),
                c_air=float(cfg.get(CONF_C_AIR, DEFAULT_C_AIR)),
                c_fabric=float(cfg.get(CONF_C_FABRIC, DEFAULT_C_FABRIC)),
                r_fabric=float(cfg.get(CONF_R_FABRIC, DEFAULT_R_FABRIC)),
                r_ext=float(cfg.get(CONF_R_EXT, DEFAULT_R_EXT)),
                r_inf=float(cfg.get(CONF_R_INF, DEFAULT_R_INF)),
                window_area=float(cfg.get(CONF_WINDOW_AREA, DEFAULT_WINDOW_AREA)),
                window_transmittance=float(cfg.get(CONF_WINDOW_TRANSMITTANCE, DEFAULT_WINDOW_TRANSMITTANCE)),
                initial_temp=initial_temp,
                initial_external_temp=initial_ext,
                initial_solar=float(cfg.get(CONF_SOLAR_FIXED, DEFAULT_SOLAR_FIXED)),
                thermal_inertia_tau=float(cfg.get(CONF_THERMAL_INERTIA, DEFAULT_THERMAL_INERTIA)),
            )
        else:  # MODEL_SIMPLE
            return SimpleThermalModel(
                heater_power_watts=float(cfg.get(CONF_HEATER_POWER, DEFAULT_HEATER_POWER)),
                heat_loss_coeff=float(cfg.get(CONF_HEAT_LOSS_COEFF, DEFAULT_HEAT_LOSS_COEFF)),
                thermal_mass=float(cfg.get(CONF_THERMAL_MASS, DEFAULT_THERMAL_MASS)),
                thermal_inertia_tau=float(cfg.get(CONF_THERMAL_INERTIA, DEFAULT_THERMAL_INERTIA)),
                initial_temp=initial_temp,
                initial_external_temp=initial_ext,
            )

    # ------------------------------------------------------------------
    # Disturbance profile factories
    # ------------------------------------------------------------------

    def _build_ext_temp_profile(self, cfg: dict) -> ExternalTempProfile:
        return ExternalTempProfile(
            enabled=bool(cfg.get(CONF_EXT_TEMP_PROFILE_ENABLED, DEFAULT_EXT_TEMP_PROFILE_ENABLED)),
            base_temp=float(cfg.get(CONF_EXT_TEMP_BASE, DEFAULT_EXT_TEMP_BASE)),
            temp_amplitude=float(cfg.get(CONF_EXT_TEMP_AMPLITUDE, DEFAULT_EXT_TEMP_AMPLITUDE)),
            min_hour=float(cfg.get(CONF_EXT_TEMP_MIN_HOUR, DEFAULT_EXT_TEMP_MIN_HOUR)),
            max_hour=float(cfg.get(CONF_EXT_TEMP_MAX_HOUR, DEFAULT_EXT_TEMP_MAX_HOUR)),
        )

    def _build_occupancy_profile(self, cfg: dict) -> OccupancyProfile:
        return OccupancyProfile(
            enabled=bool(cfg.get(CONF_OCCUPANCY_ENABLED, DEFAULT_OCCUPANCY_ENABLED)),
            max_occupants=int(cfg.get(CONF_OCCUPANCY_MAX_OCCUPANTS, DEFAULT_OCCUPANCY_MAX_OCCUPANTS)),
            cooking_power_watts=float(cfg.get(CONF_OCCUPANCY_COOKING_POWER, DEFAULT_OCCUPANCY_COOKING_POWER)),
            cooking_duration_s=float(cfg.get(CONF_OCCUPANCY_COOKING_DURATION, DEFAULT_OCCUPANCY_COOKING_DURATION)),
            cooking_events_per_day=float(cfg.get(CONF_OCCUPANCY_COOKING_EVENTS_PER_DAY, DEFAULT_OCCUPANCY_COOKING_EVENTS_PER_DAY)),
            seed=int(cfg.get(CONF_OCCUPANCY_SEED, DEFAULT_OCCUPANCY_SEED)),
        )

    def _build_weather_profile(self, cfg: dict) -> WeatherProfile:
        return WeatherProfile(
            wind_speed_m_s=float(cfg.get(CONF_WIND_SPEED, DEFAULT_WIND_SPEED)),
            wind_coefficient=float(cfg.get(CONF_WIND_COEFFICIENT, DEFAULT_WIND_COEFFICIENT)),
            rain_intensity_fraction=float(cfg.get(CONF_RAIN_INTENSITY, DEFAULT_RAIN_INTENSITY)),
            rain_moisture_factor=float(cfg.get(CONF_RAIN_MOISTURE_FACTOR, DEFAULT_RAIN_MOISTURE_FACTOR)),
        )

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    async def async_restore_persisted_state(self) -> None:
        """Restore the persisted simulator snapshot before entities are added."""
        snapshot = await self._storage.async_load()
        if not isinstance(snapshot, dict):
            return
        if snapshot.get("model_type") != self.model_type:
            _LOGGER.warning(
                "Skipping persisted state for %s because model type changed from %s to %s",
                self.entry.entry_id,
                snapshot.get("model_type"),
                self.model_type,
            )
            return

        model_state = snapshot.get("model")
        sim_state = snapshot.get("sim")
        if not isinstance(model_state, dict) or not isinstance(sim_state, dict):
            _LOGGER.warning(
                "Skipping persisted state for %s due to invalid snapshot structure",
                self.entry.entry_id,
            )
            return

        saved_inputs = snapshot.get("inputs")
        if not isinstance(saved_inputs, dict):
            saved_inputs = {}
        changed = {
            name
            for name, settings in self._configured_inputs().items()
            if saved_inputs.get(name) != settings
        }
        model_state = {k: v for k, v in model_state.items() if k not in changed}
        sim_state = {k: v for k, v in sim_state.items() if k not in changed}

        try:
            self.model.from_state_dict(model_state)
            if self.compensation is not None:
                self._manual_flow_temperature = self.model.flow_temperature
                if "room_target_temperature" in sim_state:
                    try:
                        self.compensation.set_target_room_temperature(float(sim_state["room_target_temperature"]))
                    except (TypeError, ValueError):
                        _LOGGER.warning("Ignoring invalid stored room target for %s", self.entry.entry_id)
            if "pwm_on" in sim_state:
                self._pwm_on = bool(sim_state["pwm_on"])
            if "sim_time_s" in sim_state:
                self._sim_time_s = self._resumed_sim_time(
                    float(sim_state["sim_time_s"]), snapshot.get("saved_at")
                )
            if "wind_speed_m_s" in sim_state:
                self._weather_profile.wind_speed_m_s = max(0.0, float(sim_state["wind_speed_m_s"]))
            if "rain_intensity_fraction" in sim_state:
                self._weather_profile.rain_intensity_fraction = max(
                    0.0, min(1.0, float(sim_state["rain_intensity_fraction"]))
                )
            if self.trv is not None and isinstance(saved_trv := sim_state.get("trv"), dict):
                self.trv.restore(saved_trv)
            self._snapshot_restored = True
            _LOGGER.debug("Restored persisted simulator snapshot for %s", self.entry.entry_id)
        except (TypeError, ValueError) as exc:
            _LOGGER.warning("Could not restore persisted state for %s: %s", self.entry.entry_id, exc)

    def _configured_inputs(self) -> dict[str, list]:
        """Return the settings behind each restorable input, in JSON form."""
        return {
            name: [self.config.get(key, default) for key, default in settings]
            for name, settings in self._INPUT_SETTINGS.items()
        }

    def _resumed_sim_time(self, saved: float, saved_at: Any) -> float:
        """Keep the simulated day count, but take the time of day from now.

        The clock already holds today's wall-clock seconds since midnight.
        """
        saved_time = dt_util.parse_datetime(saved_at) if isinstance(saved_at, str) else None
        offline = (dt_util.utcnow() - saved_time).total_seconds() if saved_time else 0.0
        day = round((saved + max(0.0, offline) - self._sim_time_s) / 86400)
        return self._sim_time_s + max(0, day) * 86400

    async def async_save_persisted_state(self) -> None:
        """Persist the current simulator runtime snapshot immediately."""
        self._save_pending = False
        await self._storage.async_save(self._snapshot())

    async def async_start(self) -> None:
        """Start the simulation loop and subscribe to input entities."""
        self._unsub_stop = self.hass.bus.async_listen_once(
            EVENT_HOMEASSISTANT_STOP,
            self._async_handle_stop,
        )
        self._sync_bound_entity_states()
        self._last_update_time = time.monotonic()
        if self.compensation_enabled:
            self._update_compensated_flow()
            self._notify_listeners()
            self._next_compensation_time = self._last_update_time + self.compensation.interval
            self._unsub_compensation = async_track_time_interval(
                self.hass,
                self._async_compensation_tick,
                timedelta(seconds=self.compensation.interval),
            )
        self._unsub_interval = async_track_time_interval(
            self.hass,
            self._async_tick,
            timedelta(seconds=self.update_interval),
        )
        self._subscribe_ext_temp()
        self._subscribe_solar()
        self._subscribe_flow_temp()
        self._schedule_state_save()

    def restore_temperatures(
        self,
        t_room: float | None,
        t_fabric: float | None = None,
        t_rad: float | None = None,
    ) -> None:
        """Inject previously-persisted temperatures into the model after HA restarts."""
        if t_room is not None:
            self.model.restore_room_temp(t_room)
        if t_fabric is not None and hasattr(self.model, "restore_fabric_temp"):
            self.model.restore_fabric_temp(t_fabric)
        if t_rad is not None and hasattr(self.model, "restore_radiator_temp"):
            self.model.restore_radiator_temp(t_rad)
        self._schedule_state_save()

    def reset_model(
        self,
        t_room: float | None = None,
        t_fabric: float | None = None,
        t_rad: float | None = None,
        preset: str | None = None,
    ) -> None:
        """Reset to a preset, given temperatures, or the initial temperature."""
        self._advance_to()
        if preset is None and t_room is None and t_fabric is None and t_rad is None:
            t_room = float(self.config.get(CONF_INITIAL_TEMP, DEFAULT_INITIAL_TEMP))
        if preset is not None and preset in RESET_PRESETS:
            p = RESET_PRESETS[preset]
            t_room   = p["t_room"]   if t_room   is None else t_room
            t_fabric = p["t_fabric"] if t_fabric is None else t_fabric
            if t_room is None:
                t_room = self.model.external_temperature

        if t_room is not None:
            self.model.restore_room_temp(float(t_room))
        if t_fabric is not None and hasattr(self.model, "restore_fabric_temp"):
            self.model.restore_fabric_temp(float(t_fabric))
        elif t_room is not None and hasattr(self.model, "restore_fabric_temp"):
            self.model.restore_fabric_temp(float(t_room))
        if t_rad is not None and hasattr(self.model, "restore_radiator_temp"):
            self.model.restore_radiator_temp(float(t_rad))
        elif t_room is not None and hasattr(self.model, "restore_radiator_temp"):
            self.model.restore_radiator_temp(float(t_room))

        if self.compensation_enabled:
            self._update_compensated_flow()
        self._notify_listeners()
        self._schedule_state_save()

    def async_stop(self) -> None:
        """Stop the simulation loop and unsubscribe from input entities."""
        self._advance_to()
        self._last_update_time = None
        if self._unsub_interval:
            self._unsub_interval()
        if self._unsub_compensation:
            self._unsub_compensation()
        if self._unsub_ext_temp:
            self._unsub_ext_temp()
        if self._unsub_solar:
            self._unsub_solar()
        if self._unsub_flow_temp:
            self._unsub_flow_temp()
        if self._unsub_stop:
            self._unsub_stop()

    def _subscribe_ext_temp(self) -> None:
        entity_id = self.config.get(CONF_EXTERNAL_TEMP, "")
        if entity_id:
            self._unsub_ext_temp = async_track_state_change_event(
                self.hass, [entity_id], self._async_ext_temp_changed
            )

    def _subscribe_solar(self) -> None:
        entity_id = self.config.get(CONF_SOLAR_ENTITY, "")
        if entity_id and hasattr(self.model, "set_solar_irradiance"):
            self._unsub_solar = async_track_state_change_event(
                self.hass, [entity_id], self._async_solar_changed
            )

    def _subscribe_flow_temp(self) -> None:
        entity_id = self.config.get(CONF_FLOW_TEMP_ENTITY, "")
        if entity_id and self.compensation is not None and not self.compensation_enabled:
            self._unsub_flow_temp = async_track_state_change_event(
                self.hass, [entity_id], self._async_flow_temp_changed
            )

    # ------------------------------------------------------------------
    # Tick
    # ------------------------------------------------------------------

    async def _async_tick(self, now) -> None:
        self._advance_to()
        if self.trv is not None:
            self._move_trv_valve()
        self._notify_listeners()
        self._schedule_state_save()

    async def _async_compensation_tick(self, _now) -> None:
        """Run due controller samples even when no sensor publication is due."""
        self._advance_to()

    def _advance_to(self, now: float | None = None) -> None:
        """Integrate elapsed time with the inputs that held before this event."""
        if self._last_update_time is None:
            return  # Startup/restoration or stopped; never simulate offline time.
        if now is None:
            now = time.monotonic()
        while self._next_compensation_time is not None and self._next_compensation_time <= now:
            boundary = self._next_compensation_time
            self._integrate_to(boundary)
            self._update_compensated_flow()
            self._next_compensation_time = boundary + self.compensation.interval
        self._integrate_to(now)

    def model_now(self):
        """Return a copy of the model as it is at this moment, between two updates.

        The simulation itself stays where it is, because an extra step would
        change how it continues.
        """
        preview = copy.copy(self)
        preview.model = copy.deepcopy(self.model)
        preview._advance_to()
        return preview.model

    def _integrate_to(self, now: float) -> None:
        dt = now - self._last_update_time
        if dt <= 0.0:
            return
        # F-11: external temperature profile
        if self._ext_temp_profile.enabled:
            t_ext = self._ext_temp_profile.temperature_at(self._sim_time_s)
            self.model.set_external_temperature(t_ext)

        # F-05: Occupancy / internal gain
        self.model.internal_gain_watts = self._extra_heat + self._occupancy_profile.gain_at(self._sim_time_s)

        # F-06, F-14: Wind and rain effects on heat loss
        self.model.wind_factor = self._weather_profile.wind_factor
        self.model.rain_factor = self._weather_profile.rain_factor

        self._sim_time_s += dt
        self.model.step(dt)
        self._last_update_time = now

    # ------------------------------------------------------------------
    # Entity state callbacks
    # ------------------------------------------------------------------

    def _apply_state_event_update(self, event, setter, label: str) -> None:
        new_state = event.data.get("new_state")
        if new_state is None or new_state.state in ("unknown", "unavailable"):
            return
        entity_id = getattr(new_state, "entity_id", "<unknown>")
        try:
            value = float(new_state.state)
            if not math.isfinite(value):
                return
            self._advance_to()
            setter(value)
            self._schedule_state_save()
        except (TypeError, ValueError, AttributeError) as exc:
            _LOGGER.debug(
                "Ignoring %s update from %s with state %r: %s",
                label,
                entity_id,
                new_state.state,
                exc,
            )

    @callback
    def _async_ext_temp_changed(self, event) -> None:
        self._apply_state_event_update(
            event,
            self.model.set_external_temperature,
            "external temperature",
        )

    @callback
    def _async_solar_changed(self, event) -> None:
        self._apply_state_event_update(
            event,
            self.model.set_solar_irradiance,
            "solar irradiance",
        )

    @callback
    def _async_flow_temp_changed(self, event) -> None:
        if not self.compensation_enabled:
            self._apply_state_event_update(
                event,
                self._apply_manual_flow_temperature,
                "flow temperature",
            )

    @property
    def compensation_enabled(self) -> bool:
        return self.compensation is not None and self.compensation.enabled

    @property
    def room_target_temperature(self) -> float:
        return self.compensation.target_room_temperature

    def set_room_target_temperature(self, value: float) -> None:
        self._advance_to()
        self.compensation.set_target_room_temperature(value)
        self._notify_control_listeners()
        self._schedule_state_save()

    def set_manual_flow_temperature(self, value: float) -> None:
        if self.compensation_enabled:
            return
        self._advance_to()
        self._apply_manual_flow_temperature(value)
        self._notify_control_listeners()
        self._schedule_state_save()

    def _apply_manual_flow_temperature(self, value: float) -> None:
        self.model.set_flow_temperature(value)
        self._manual_flow_temperature = value

    def _update_compensated_flow(self) -> None:
        outdoor = self.model.external_temperature
        if self._ext_temp_profile.enabled:
            outdoor = self._ext_temp_profile.temperature_at(self._sim_time_s)
        try:
            result = self.compensation.calculate(outdoor, self.model.temperature)
        except ValueError:
            _LOGGER.debug("Ignoring invalid flow compensation inputs for %s", self.entry.entry_id)
            return
        if result is None:
            return
        self.model.set_flow_temperature(result.flow_temperature)
        self.compensation_result = result

    # ------------------------------------------------------------------
    # Weather control (live update without reload)
    # ------------------------------------------------------------------

    def set_weather(
        self,
        wind_speed_m_s: float | None = None,
        rain_intensity_fraction: float | None = None,
    ) -> None:
        """Update weather disturbance inputs live."""
        self._advance_to()
        if wind_speed_m_s is not None:
            self._weather_profile.wind_speed_m_s = max(0.0, float(wind_speed_m_s))
        if rain_intensity_fraction is not None:
            self._weather_profile.rain_intensity_fraction = max(0.0, min(1.0, float(rain_intensity_fraction)))
        self._notify_control_listeners()
        self._schedule_state_save()

    @property
    def wind_speed(self) -> float:
        return self._weather_profile.wind_speed_m_s

    @property
    def rain_intensity(self) -> float:
        return self._weather_profile.rain_intensity_fraction

    # ------------------------------------------------------------------
    # Power control (unified API for entities)
    # ------------------------------------------------------------------

    def set_linear_power(self, percent: float) -> None:
        fraction = max(0.0, min(1.0, percent / 100.0))
        self._advance_to()
        self.model.set_power_fraction(fraction)
        self._pwm_on = fraction > 0.0
        self._notify_control_listeners()
        self._schedule_state_save()

    def set_pwm_switch(self, on: bool) -> None:
        self._advance_to()
        self._pwm_on = on
        self.model.set_power_fraction(1.0 if on else 0.0)
        self._notify_control_listeners()
        self._schedule_state_save()

    def update_trv(self, **changes: Any) -> None:
        """Change the TRV's settings, and move its valve if they call for that."""
        self._advance_to()
        for name, value in changes.items():
            setattr(self.trv, name, value)
        if not self._move_trv_valve():
            self._notify_control_listeners()
            self._schedule_state_save()

    def check_direct_control(self) -> None:
        """Refuse a command to the valve while the TRV sets it, because the TRV would undo it."""
        if self.trv is not None:
            raise ServiceValidationError(
                "The simulated TRV sets this valve. Use its climate entity and its opening and closing degrees, "
                "or turn off the TRV under Configure"
            )

    def _move_trv_valve(self) -> bool:
        position = self.trv.position(self.model.temperature)
        if abs(position - self.power_percent) < 1e-6:
            return False
        self.set_linear_power(position)
        return True

    @property
    def pwm_on(self) -> bool:
        return self._pwm_on or self.model.power_setpoint > 0.0

    @property
    def power_percent(self) -> float:
        return self.model.power_setpoint * 100.0

    # ------------------------------------------------------------------
    # Listeners
    # ------------------------------------------------------------------

    def register_listener(self, cb, *, control: bool = False) -> callback:
        """Subscribe to publications, or also to immediate control changes."""
        listeners = self._control_listeners if control else self._listeners
        listeners.append(cb)

        @callback
        def unsubscribe():
            if cb in listeners:
                listeners.remove(cb)

        return unsubscribe

    @callback
    def _notify_control_listeners(self) -> None:
        for cb in tuple(self._control_listeners):
            cb()

    @callback
    def _notify_listeners(self) -> None:
        self._notify_control_listeners()
        for cb in tuple(self._listeners):
            cb()

    def _schedule_state_save(self) -> None:
        """Save within the delay; repeated calls must not postpone the write."""
        if not self._save_pending:
            self._save_pending = True
            self._storage.async_delay_save(self._pending_snapshot, _SAVE_DELAY_SECONDS)

    def _pending_snapshot(self) -> dict[str, Any]:
        """Build the delayed snapshot at write time and allow the next save."""
        self._save_pending = False
        return self._snapshot()

    def _snapshot(self) -> dict[str, Any]:
        snapshot = {
            "version": _STORAGE_VERSION,
            "saved_at": dt_util.utcnow().isoformat(),
            "model_type": self.model_type,
            "inputs": self._configured_inputs(),
            "model": self.model.to_state_dict(),
            "sim": {
                "pwm_on": self._pwm_on,
                "sim_time_s": self._sim_time_s,
                "wind_speed_m_s": self._weather_profile.wind_speed_m_s,
                "rain_intensity_fraction": self._weather_profile.rain_intensity_fraction,
            },
        }
        if self.compensation is not None:
            snapshot["sim"]["room_target_temperature"] = self.room_target_temperature
        if self.trv is not None:
            snapshot["sim"]["trv"] = vars(self.trv).copy()
        if self.compensation_enabled:
            # Derived automatic output must not become the restored manual input.
            snapshot["model"]["flow_temperature"] = self._manual_flow_temperature
        return snapshot

    def _sync_bound_entity_states(self) -> None:
        """Apply the current state of bound HA input entities on startup."""
        self._apply_bound_state(
            self.config.get(CONF_EXTERNAL_TEMP, ""),
            self.model.set_external_temperature,
        )
        if hasattr(self.model, "set_solar_irradiance"):
            self._apply_bound_state(
                self.config.get(CONF_SOLAR_ENTITY, ""),
                self.model.set_solar_irradiance,
            )
        if self.compensation is not None and not self.compensation_enabled:
            self._apply_bound_state(
                self.config.get(CONF_FLOW_TEMP_ENTITY, ""),
                self._apply_manual_flow_temperature,
            )

    def _apply_bound_state(self, entity_id: str, setter) -> None:
        if not entity_id:
            return
        state = self.hass.states.get(entity_id)
        if state is None or state.state in ("unknown", "unavailable"):
            return
        try:
            value = float(state.state)
            if math.isfinite(value):
                setter(value)
        except (TypeError, ValueError):
            _LOGGER.debug("Ignoring non-numeric startup state from %s", entity_id)

    async def _async_handle_stop(self, _event) -> None:
        self._advance_to()
        self._last_update_time = None
        await self.async_save_persisted_state()
