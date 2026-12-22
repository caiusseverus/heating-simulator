"""Calculate radiator supply temperatures without Home Assistant dependencies."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from math import isfinite
from typing import ClassVar

from .const import (
    COMPENSATION_COMBINED,
    COMPENSATION_DISABLED,
    COMPENSATION_LOAD,
    COMPENSATION_MODES,
    COMPENSATION_WEATHER,
    CONF_COMPENSATION_MAX_FLOW_TEMP,
    CONF_COMPENSATION_MIN_FLOW_TEMP,
    CONF_COMPENSATION_MODE,
    CONF_LOAD_BASE_TEMP,
    CONF_LOAD_COEFFICIENT,
    CONF_WEATHER_COEFFICIENT,
    DEFAULT_COMPENSATION_INTERVAL,
    DEFAULT_COMPENSATION_MAX_FLOW_TEMP,
    DEFAULT_COMPENSATION_MIN_FLOW_TEMP,
    DEFAULT_COMPENSATION_MODE,
    DEFAULT_LOAD_BASE_TEMP,
    DEFAULT_LOAD_COEFFICIENT,
    DEFAULT_TARGET_ROOM_TEMP,
    DEFAULT_WEATHER_COEFFICIENT,
    MAX_COMPENSATION_FLOW_TEMP,
    MAX_TARGET_ROOM_TEMP,
    MIN_COMPENSATION_FLOW_TEMP,
    MIN_TARGET_ROOM_TEMP,
)


class CompensationConfigError(ValueError):
    """A compensation setting failed validation."""

    def __init__(self, field: str, code: str = "invalid_compensation_setting") -> None:
        super().__init__(f"Invalid flow compensation setting: {field}")
        self.field = field
        self.code = code


@dataclass(frozen=True)
class CompensationResult:
    """Applied flow temperature and the components of its calculation."""

    flow_temperature: float
    base_temperature: float
    room_error: float | None
    load_adjustment: float
    raw_temperature: float

    @property
    def limited(self) -> bool:
        return self.flow_temperature != self.raw_temperature


@dataclass
class FlowCompensation:
    """Outdoor reset and proportional room feedback for radiator supply."""

    mode: str
    weather_coefficient: float
    load_coefficient: float
    load_base_temperature: float
    min_flow_temperature: float
    max_flow_temperature: float
    target_room_temperature: float = DEFAULT_TARGET_ROOM_TEMP
    interval: ClassVar[int] = DEFAULT_COMPENSATION_INTERVAL

    @classmethod
    def from_config(cls, config: Mapping[str, object]) -> FlowCompensation:
        """Read and validate compensation settings from a merged config entry."""

        def number(field: str, default: float) -> float:
            try:
                value = float(config.get(field, default))
            except (TypeError, ValueError, OverflowError) as exc:
                raise CompensationConfigError(field) from exc
            if not isfinite(value):
                raise CompensationConfigError(field)
            return value

        def coefficient(field: str, default: float) -> float:
            value = number(field, default)
            if value < 0:
                raise CompensationConfigError(field)
            return value

        def flow_temperature(field: str, default: float) -> float:
            value = number(field, default)
            if not MIN_COMPENSATION_FLOW_TEMP <= value <= MAX_COMPENSATION_FLOW_TEMP:
                raise CompensationConfigError(field, "invalid_flow_temperature")
            return value

        mode = config.get(CONF_COMPENSATION_MODE, DEFAULT_COMPENSATION_MODE)
        if mode not in COMPENSATION_MODES:
            raise CompensationConfigError(CONF_COMPENSATION_MODE)
        min_flow_temperature = flow_temperature(
            CONF_COMPENSATION_MIN_FLOW_TEMP, DEFAULT_COMPENSATION_MIN_FLOW_TEMP
        )
        max_flow_temperature = flow_temperature(
            CONF_COMPENSATION_MAX_FLOW_TEMP, DEFAULT_COMPENSATION_MAX_FLOW_TEMP
        )

        if min_flow_temperature > max_flow_temperature:
            raise CompensationConfigError(CONF_COMPENSATION_MAX_FLOW_TEMP, "invalid_flow_limits")
        return cls(
            mode=mode,
            weather_coefficient=coefficient(CONF_WEATHER_COEFFICIENT, DEFAULT_WEATHER_COEFFICIENT),
            load_coefficient=coefficient(CONF_LOAD_COEFFICIENT, DEFAULT_LOAD_COEFFICIENT),
            load_base_temperature=flow_temperature(CONF_LOAD_BASE_TEMP, DEFAULT_LOAD_BASE_TEMP),
            min_flow_temperature=min_flow_temperature,
            max_flow_temperature=max_flow_temperature,
        )

    @property
    def enabled(self) -> bool:
        return self.mode != COMPENSATION_DISABLED

    @property
    def uses_room(self) -> bool:
        return self.mode in (COMPENSATION_LOAD, COMPENSATION_COMBINED)

    def set_target_room_temperature(self, value: float) -> None:
        """Set a live target without applying an immediate control sample."""
        if not MIN_TARGET_ROOM_TEMP <= value <= MAX_TARGET_ROOM_TEMP:
            raise ValueError("Target room temperature is outside the supported range")
        self.target_room_temperature = value

    def calculate(
        self, outdoor_temperature: float, room_temperature: float
    ) -> CompensationResult | None:
        """Compute one supply command from the current measured inputs."""
        if not self.enabled:
            return None

        base = self.load_base_temperature
        if self.mode in (COMPENSATION_WEATHER, COMPENSATION_COMBINED):
            if not isfinite(outdoor_temperature):
                raise ValueError("Outdoor temperature must be finite")
            base = 30.0 + self.weather_coefficient * (20.0 - outdoor_temperature)

        error = None
        adjustment = 0.0
        if self.uses_room:
            if not isfinite(room_temperature):
                raise ValueError("Room temperature must be finite")
            error = self.target_room_temperature - room_temperature
            adjustment = self.load_coefficient * error

        raw = base + adjustment
        if not isfinite(raw):
            raise ValueError("Calculated supply temperature must be finite")
        flow = min(self.max_flow_temperature, max(self.min_flow_temperature, raw))
        return CompensationResult(flow, base, error, adjustment, raw)
