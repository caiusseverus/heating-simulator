"""Simulated TRV, for thermostats that control a radiator valve through its climate entity."""
from __future__ import annotations

from homeassistant.components.climate import ClimateEntity, ClimateEntityFeature, HVACAction, HVACMode
from homeassistant.config_entries import ConfigEntry
from homeassistant.const import ATTR_TEMPERATURE, UnitOfTemperature
from homeassistant.core import HomeAssistant, callback
from homeassistant.helpers.device_registry import DeviceInfo
from homeassistant.helpers.entity_platform import AddEntitiesCallback

from .const import DOMAIN
from . import HeatingSimulator


async def async_setup_entry(
    hass: HomeAssistant,
    entry: ConfigEntry,
    async_add_entities: AddEntitiesCallback,
) -> None:
    simulator: HeatingSimulator = hass.data[DOMAIN][entry.entry_id]
    if simulator.trv is not None:
        async_add_entities([TrvClimate(simulator, entry)])


class TrvClimate(ClimateEntity):
    """The TRV's own thermostat, with the range and step of a Sonoff TRVZB."""

    _attr_has_entity_name = True
    _attr_name = "TRV"
    _attr_should_poll = False
    _attr_native_temperature_unit = UnitOfTemperature.CELSIUS
    _attr_hvac_modes = [HVACMode.OFF, HVACMode.HEAT]
    _attr_min_temp = 4.0
    _attr_max_temp = 35.0
    _attr_target_temperature_step = 0.5
    _attr_supported_features = (
        ClimateEntityFeature.TARGET_TEMPERATURE | ClimateEntityFeature.TURN_ON | ClimateEntityFeature.TURN_OFF
    )

    def __init__(self, simulator: HeatingSimulator, entry: ConfigEntry) -> None:
        self._sim = simulator
        self._attr_unique_id = f"{entry.entry_id}_trv"
        self._attr_device_info = DeviceInfo(identifiers={(DOMAIN, entry.entry_id)}, name=entry.title)

    async def async_added_to_hass(self) -> None:
        await super().async_added_to_hass()
        self.async_on_remove(self._sim.register_listener(self._on_update, control=True))

    @callback
    def _on_update(self) -> None:
        self.async_write_ha_state()

    @property
    def native_current_temperature(self) -> float:
        return round(self._sim.model.temperature, 1)

    @property
    def native_target_temperature(self) -> float:
        return self._sim.trv.target

    @property
    def hvac_mode(self) -> HVACMode:
        return HVACMode.HEAT if self._sim.trv.on else HVACMode.OFF

    @property
    def hvac_action(self) -> HVACAction:
        if not self._sim.trv.on:
            return HVACAction.OFF
        return HVACAction.HEATING if self._sim.trv.calling else HVACAction.IDLE

    async def async_set_hvac_mode(self, hvac_mode: HVACMode) -> None:
        self._sim.update_trv(on=hvac_mode == HVACMode.HEAT)

    async def async_set_temperature(self, **kwargs) -> None:
        if (mode := kwargs.get("hvac_mode")) is not None:
            await self.async_set_hvac_mode(mode)
        if (target := kwargs.get(ATTR_TEMPERATURE)) is not None:
            self._sim.update_trv(target=target)


if not hasattr(ClimateEntity, "native_temperature_unit"):
    # Before Home Assistant 2026.12 the same properties had other names.
    TrvClimate.temperature_unit = property(lambda self: UnitOfTemperature.CELSIUS)
    TrvClimate.current_temperature = TrvClimate.native_current_temperature
    TrvClimate.target_temperature = TrvClimate.native_target_temperature
