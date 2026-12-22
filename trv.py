"""A radiator valve with its own thermostat, such as a Sonoff TRVZB."""

from __future__ import annotations

from dataclasses import dataclass

# °C below its target at which the TRV starts to call for heat. It stops at the target.
HYSTERESIS = 0.2


@dataclass
class Trv:
    """Two valve positions, of which the TRV's own state picks one.

    `opening` applies while it calls for heat. `closing` applies while it does
    not, or is off, and counts from the open end: 100% is shut.
    """

    on: bool = False
    target: float = 20.0
    opening: float = 0.0
    closing: float = 100.0
    calling: bool = False

    def position(self, temperature: float) -> float:
        """Return the valve position in percent, at the TRV's own temperature reading."""
        if not self.on or temperature >= self.target:
            self.calling = False
        elif temperature <= self.target - HYSTERESIS:
            self.calling = True
        return self.opening if self.calling else 100.0 - self.closing
