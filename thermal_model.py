"""
Thermal simulation models for the Heating Simulator.

Three models are available:

1. SimpleThermalModel  (R1C1 + first-order lag)
   -----------------------------------------------
   Original single-node model.  Fast, easy to parameterise.
   C·dT/dt = Q_heater − K·(T − T_ext)

2. R2C2ThermalModel  (two-node room + solar gain)
   -------------------------------------------------
   Splits the room into air node (C_air) and fabric node (C_fabric).
   Based on ISO 13790 simplified hourly method.

   C_air·dT_air/dt    = Q_heater + Q_solar + (T_fab − T_air)/R_fab
                        − (T_air − T_ext)/R_inf
   C_fab·dT_fab/dt    = (T_air − T_fab)/R_fab − (T_fab − T_ext)/R_ext

   Where:
     R_fab  = thermal resistance between air and fabric (°C/W)
     R_ext  = thermal resistance between fabric and outside (°C/W)
     R_inf  = infiltration/ventilation path air→outside (°C/W)
     Q_solar = irradiance × window_area × transmittance

3. WetRadiatorModel
   ------------------
   Explicit radiator water temperature T_rad. Valve position (0–1)
   controls mass flow rate, which determines heat input to radiator.
   Heat output to room follows BS EN 442 power law.

   C_rad·dT_rad/dt = Q_in − Q_out
     Q_in  = valve × m_dot_max × C_water × (T_flow − T_return)
     Q_out = K_rad × |T_rad − T_room|^n × sign(T_rad − T_room)

   C_room·dT_room/dt = Q_out − K_loss·(T_room − T_ext)

   The water is split into elements in series, so T_rad is their mean and
   T_return is the last one. Pipe delay is the time needed to flush cooled
   water out of the supply pipe after the valve opens.

All models expose a common interface:
  .set_power_fraction(0–1)
  .set_external_temperature(°C)
  .step(dt_seconds)
  .temperature          → primary (air) temperature
  .heating_rate         → °C/s from heat source
  .heat_loss_rate       → °C/s to outside
  .net_heat_rate        → °C/s net
  .effective_heater_power → W delivered to air node
  .delivered_joules     → J the heater gave the room since the model was created
  .extra_state          → dict of model-specific diagnostics
"""

from __future__ import annotations
import math
from collections.abc import Callable
from typing import Any


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def lagged_power(power: float, target: float, tau: float, dt: float) -> tuple[float, float]:
    """Return a heater's average output over a step and its output at the end.

    First-order lag, solved exactly. The average is what the room receives, so
    the energy of a pulse does not depend on the tick length.
    """
    if tau <= 0:
        return target, target
    ratio = dt / tau
    offset = power - target
    return target - offset * math.expm1(-ratio) / ratio, target + offset * math.exp(-ratio)


def _split_node_rates(capacitance: float, *terms: float) -> tuple[float, float, float]:
    """Return heating, loss, and net rates from signed node heat-flow terms."""
    if capacitance <= 0:
        return 0.0, 0.0, 0.0
    heating = sum(max(0.0, term) for term in terms) / capacitance
    loss = sum(max(0.0, -term) for term in terms) / capacitance
    net = sum(terms) / capacitance
    return heating, loss, net


C_WATER = 4182.0  # J/(kg·°C)


def _stable_substep(*nodes: tuple[float, float]) -> float:
    """Return a stable Euler step from each node's (conductance, capacitance).

    The fastest rate in the network is at most twice the largest conductance to
    capacitance ratio. Half the matching time constant therefore never overshoots.
    Steps are a tenth of it, or 0.5 s where that is longer and still stable.
    """
    tau = 1.0 / max(conductance / capacitance for conductance, capacitance in nodes)
    return min(tau / 2.0, max(tau / 10.0, 0.5))


# ---------------------------------------------------------------------------
# R2C2 cooling calibration
# ---------------------------------------------------------------------------

# Range accepted for r_ext by the config flow (°C/W).
R_EXT_MIN = 0.0001
R_EXT_MAX = 50.0


class CoolingTauError(ValueError):
    """The requested cooling time constant is not reachable with r_ext alone."""

    def __init__(self, min_tau: float, max_tau: float) -> None:
        super().__init__(f"Cooling time constant must be {min_tau:.0f}–{max_tau:.0f} s")
        self.min_tau = min_tau
        self.max_tau = max_tau


def r2c2_cooling_tau(
    c_air: float, c_fabric: float, r_fabric: float, r_ext: float, r_inf: float
) -> float:
    """Return the slow (long-term) cooling time constant of the R2C2 room (s)."""
    g_fab, g_ext, g_inf = 1.0 / r_fabric, 1.0 / r_ext, 1.0 / r_inf
    air = (g_fab + g_inf) / c_air
    fabric = (g_fab + g_ext) / c_fabric
    product = (g_fab * g_inf + g_fab * g_ext + g_inf * g_ext) / (c_air * c_fabric)
    fast = (air + fabric + math.sqrt((air - fabric) ** 2 + 4.0 * g_fab**2 / (c_air * c_fabric))) / 2.0
    # The two rates multiply to `product`; dividing avoids subtractive rounding.
    return fast / product


def solve_r_ext(
    tau: float, c_air: float, c_fabric: float, r_fabric: float, r_inf: float
) -> float:
    """Find the r_ext that gives the requested slow cooling time constant (s)."""

    def cooling_tau(r_ext: float) -> float:
        return r2c2_cooling_tau(c_air, c_fabric, r_fabric, r_ext, r_inf)

    lo, hi = R_EXT_MIN, R_EXT_MAX
    if not cooling_tau(lo) <= tau <= cooling_tau(hi):
        raise CoolingTauError(cooling_tau(lo), cooling_tau(hi))
    # The time constant rises with r_ext, which spans several decades.
    for _ in range(60):
        mid = math.sqrt(lo * hi)
        if cooling_tau(mid) < tau:
            lo = mid
        else:
            hi = mid
    return math.sqrt(lo * hi)

# ---------------------------------------------------------------------------
# Valve characteristic curves
# ---------------------------------------------------------------------------
# Many radiator TRVs are "quick opening" types: very little flow at small
# openings, then a rapid crack-open followed by near-saturation.  The curve
# below is a piecewise-linear fit to typical TRV behaviour:
#
#   Position  Flow
#      0%      0%
#      1%      1%    — nearly sealed, seat leakage only
#      2%      3.1%  — quadratic-ish seat flow
#      3%      8.5%  — still seat-dominated
#      5%     65%    — valve cracks open rapidly
#      7%     80%
#      9%     83%
#     10%     84.5%
#     14%     89%    — then linear through to 100% at full stroke
#    100%    100%
#
_QUICK_OPENING_CURVE: tuple[tuple[float, float], ...] = (
    (0.00, 0.000),
    (0.01, 0.010),
    (0.02, 0.031),
    (0.03, 0.085),
    (0.05, 0.650),
    (0.07, 0.800),
    (0.09, 0.830),
    (0.10, 0.845),
    (0.14, 0.890),
    (1.00, 1.000),
)


def parse_valve_curve(text: str) -> tuple[tuple[float, float], ...] | None:
    """Validate percentage pairs and convert them to fractional points."""
    if not text.strip():
        return None

    points = []
    previous_position, previous_flow = -1.0, 0.0
    for pair in text.split(","):
        position, flow = (float(value) for value in pair.split(":"))
        if not (previous_position < position <= 100.0 and 0.0 <= position):
            raise ValueError("Valve positions must increase within 0–100%")
        if not previous_flow <= flow <= 100.0:
            raise ValueError("Valve flow must be nondecreasing within 0–100%")
        points.append((position / 100.0, flow / 100.0))
        previous_position, previous_flow = position, flow

    if points[0] != (0.0, 0.0) or points[-1] != (1.0, 1.0):
        raise ValueError("Valve curve must start at 0:0 and end at 100:100")
    return tuple(points)


def _interp1d(x: float, curve: tuple[tuple[float, float], ...]) -> float:
    """Piecewise-linear interpolation through a sorted (x, y) table."""
    if x <= curve[0][0]:
        return curve[0][1]
    if x >= curve[-1][0]:
        return curve[-1][1]
    for i in range(len(curve) - 1):
        x0, y0 = curve[i]
        x1, y1 = curve[i + 1]
        if x0 <= x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return curve[-1][1]


def _valve_flow(
    position: float,
    characteristic: str,
    valve_curve: tuple[tuple[float, float], ...] | None = None,
) -> float:
    """Map valve position (0–1) to actual flow fraction (0–1).

    Parameters
    ----------
    position:
        Valve position from 0 (closed) to 1 (fully open).
    characteristic:
        ``"linear"``        — flow proportional to position
        ``"quick_opening"`` — piecewise-linear curve modelling typical TRV
                              crack-open behaviour (see _QUICK_OPENING_CURVE)
    valve_curve:
        Normalized position and flow pairs that override the preset when supplied.
    """
    if position <= 0.0:
        return 0.0
    if valve_curve is not None:
        return _interp1d(position, valve_curve)
    if characteristic == "quick_opening":
        return _interp1d(position, _QUICK_OPENING_CURVE)
    return position  # linear


# ---------------------------------------------------------------------------
# Model 1 — Simple R1C1
# ---------------------------------------------------------------------------

class SimpleThermalModel:
    """
    Single-node lumped capacitance model with first-order heater lag.

    Parameters
    ----------
    heater_power_watts : float
        Nominal heater power at 100% input (W).
    heat_loss_coeff : float
        K-value: heat loss per °C difference to outside (W/°C).
    thermal_mass : float
        Room thermal mass C (J/°C).
    thermal_inertia_tau : float
        First-order lag τ for heater output (s). 0 = instant.
    initial_temp : float
        Starting room temperature (°C).
    initial_external_temp : float
        Starting external temperature (°C).
    """

    def __init__(
        self,
        heater_power_watts: float = 2000.0,
        heat_loss_coeff: float = 50.0,
        thermal_mass: float = 10_000.0,
        thermal_inertia_tau: float = 0.0,
        initial_temp: float = 18.0,
        initial_external_temp: float = 5.0,
    ):
        self.heater_power_watts = heater_power_watts
        self.heat_loss_coeff = heat_loss_coeff
        self.thermal_mass = thermal_mass
        self.thermal_inertia_tau = thermal_inertia_tau

        self.delivered_joules: float = 0.0
        self.temperature: float = initial_temp
        self.external_temperature: float = initial_external_temp
        self.effective_heater_power: float = 0.0
        self.power_setpoint: float = 0.0

        # Disturbance inputs (F-05, F-06, F-14) — default to neutral values.
        # Set each tick by the simulator coordinator before calling step().
        self.internal_gain_watts: float = 0.0   # F-05: occupancy + cooking (W)
        self.wind_factor: float = 1.0   # F-06: scales infiltration loss
        self.rain_factor: float = 1.0   # F-14: scales fabric loss

        self.heating_rate: float = 0.0
        self.heat_loss_rate: float = 0.0
        self.net_heat_rate: float = 0.0

    def set_power_fraction(self, fraction: float) -> None:
        self.power_setpoint = _clamp(fraction, 0.0, 1.0)

    def set_external_temperature(self, temp: float) -> None:
        self.external_temperature = temp

    def restore_room_temp(self, temp: float) -> None:
        self.temperature = temp

    def to_state_dict(self) -> dict[str, Any]:
        return {
            "temperature": self.temperature,
            "external_temperature": self.external_temperature,
            "effective_heater_power": self.effective_heater_power,
            "power_setpoint": self.power_setpoint,
            "internal_gain_watts": self.internal_gain_watts,
            "wind_factor": self.wind_factor,
            "rain_factor": self.rain_factor,
        }

    def from_state_dict(self, state: dict[str, Any]) -> None:
        if "temperature" in state:
            self.temperature = float(state["temperature"])
        if "external_temperature" in state:
            self.external_temperature = float(state["external_temperature"])
        if "effective_heater_power" in state:
            self.effective_heater_power = float(state["effective_heater_power"])
        if "power_setpoint" in state:
            self.power_setpoint = _clamp(float(state["power_setpoint"]), 0.0, 1.0)
        if "internal_gain_watts" in state:
            self.internal_gain_watts = float(state["internal_gain_watts"])
        for factor in ("wind_factor", "rain_factor"):
            if factor in state:
                setattr(self, factor, max(0.0, float(state[factor])))

    def step(self, dt: float) -> None:
        if dt <= 0:
            return
        # Both stages use exponential solutions, so any dt is stable.
        self._integrate(dt)
        k_eff = self.heat_loss_coeff * self.weather_k_multiplier
        self.heating_rate = (self.effective_heater_power + self.internal_gain_watts) / self.thermal_mass
        self.heat_loss_rate = (
            k_eff * (self.temperature - self.external_temperature) / self.thermal_mass
        )
        self.net_heat_rate = self.heating_rate - self.heat_loss_rate

    def _integrate(self, dt: float) -> None:
        average_power, self.effective_heater_power = lagged_power(
            self.effective_heater_power, self.power_setpoint * self.heater_power_watts, self.thermal_inertia_tau, dt
        )
        self.delivered_joules += average_power * dt
        # F-06/F-14: apply weather multiplier to effective K before computing loss
        k_eff = self.heat_loss_coeff * self.weather_k_multiplier
        q_loss = k_eff * (self.temperature - self.external_temperature)
        # F-05: internal gain (occupancy + cooking) alongside heater output
        change = (average_power + self.internal_gain_watts - q_loss) / self.thermal_mass * dt
        # Exact room response to constant power: the net heat decays as the
        # temperature approaches equilibrium.
        decay = k_eff * dt / self.thermal_mass
        if decay > 0:
            change *= -math.expm1(-decay) / decay
        self.temperature += change

    @property
    def weather_k_multiplier(self) -> float:
        """Weather factor on the single loss coefficient of this model."""
        return self.wind_factor * self.rain_factor

    @property
    def steady_state_temperature(self) -> float:
        q = self.power_setpoint * self.heater_power_watts
        k_eff = self.heat_loss_coeff * self.weather_k_multiplier
        return self.external_temperature + (q + self.internal_gain_watts) / k_eff

    @property
    def time_to_equilibrium_tau(self) -> float:
        return self.thermal_mass / self.heat_loss_coeff

    @property
    def extra_state(self) -> dict:
        return {
            "steady_state_temp": round(self.steady_state_temperature, 2),
            "room_tau_s": round(self.time_to_equilibrium_tau, 1),
            "heater_inertia_tau_s": self.thermal_inertia_tau,
            "internal_gain_w": round(self.internal_gain_watts, 1),
            "weather_k_multiplier": round(self.weather_k_multiplier, 3),
        }


# ---------------------------------------------------------------------------
# Model 2 — R2C2 with solar gain
# ---------------------------------------------------------------------------

class R2C2ThermalModel:
    """
    Two-node room model (air + fabric) with solar gain.

    Nodes
    -----
    T_air  : room air temperature (the "measured" temperature)
    T_fab  : building fabric temperature (walls, floor, ceiling)

    Heat flows
    ----------
    Q_heater  → T_air node directly
    Q_solar   → T_air node  (irradiance × window_area × g-value)
    T_air ↔ T_fab  via R_fab  (internal convection/radiation)
    T_fab → T_ext  via R_ext  (conduction through fabric)
    T_air → T_ext  via R_inf  (infiltration / ventilation)

    ODEs
    ----
    C_air · dT_air/dt = Q_heater + Q_solar
                        + (T_fab − T_air) / R_fab
                        − (T_air − T_ext) / R_inf

    C_fab · dT_fab/dt = (T_air − T_fab) / R_fab
                        − (T_fab − T_ext) / R_ext

    Parameters — resistances in °C/W
    ---------------------------------
    R_fab ≈ 0.005   good internal coupling (small room, lots of surfaces)
    R_ext ≈ 0.02    moderate insulation (~50 W/°C loss via fabric)
    R_inf ≈ 0.067   ~0.5 ACH infiltration in 100 m³ room

    thermal_inertia_tau : first-order lag τ for heater output (s). 0 = instant.
    """

    def __init__(
        self,
        heater_power_watts: float = 2000.0,
        c_air: float = 5_000.0,
        c_fabric: float = 80_000.0,
        r_fabric: float = 0.005,
        r_ext: float = 0.020,
        r_inf: float = 0.067,
        window_area: float = 2.0,
        window_transmittance: float = 0.6,
        initial_temp: float = 18.0,
        initial_external_temp: float = 5.0,
        initial_solar: float = 0.0,
        thermal_inertia_tau: float = 0.0,
    ):
        self.heater_power_watts = heater_power_watts
        self.thermal_inertia_tau = thermal_inertia_tau
        self.c_air = c_air
        self.c_fabric = c_fabric
        self.r_fabric = r_fabric
        self.r_ext = r_ext
        self.r_inf = r_inf
        self.window_area = window_area
        self.window_transmittance = window_transmittance

        # State
        self.t_air: float = initial_temp
        self.t_fabric: float = initial_temp      # fabric starts at same temp as air
        self.external_temperature: float = initial_external_temp
        self.solar_irradiance: float = initial_solar   # W/m²
        self.power_setpoint: float = 0.0
        self.delivered_joules: float = 0.0
        self.effective_heater_power: float = 0.0

        # Disturbance inputs (F-05, F-06, F-14) — default to neutral values.
        self.internal_gain_watts: float = 0.0   # F-05: occupancy + cooking (W) → air node
        self.wind_factor: float = 1.0   # F-06: scales infiltration loss
        self.rain_factor: float = 1.0   # F-14: scales fabric loss

        # Diagnostics
        self.heating_rate: float = 0.0
        self.heat_loss_rate: float = 0.0
        self.net_heat_rate: float = 0.0
        self.solar_gain_watts: float = 0.0
        self.fabric_heat_flux: float = 0.0   # W: positive = fabric heating air

    def set_power_fraction(self, fraction: float) -> None:
        self.power_setpoint = _clamp(fraction, 0.0, 1.0)

    def set_external_temperature(self, temp: float) -> None:
        self.external_temperature = temp

    def set_solar_irradiance(self, irradiance: float) -> None:
        """Set solar irradiance in W/m²."""
        self.solar_irradiance = max(0.0, irradiance)

    def restore_room_temp(self, temp: float) -> None:
        self.t_air = temp

    def restore_fabric_temp(self, temp: float) -> None:
        self.t_fabric = temp

    def to_state_dict(self) -> dict[str, Any]:
        return {
            "t_air": self.t_air,
            "t_fabric": self.t_fabric,
            "external_temperature": self.external_temperature,
            "solar_irradiance": self.solar_irradiance,
            "power_setpoint": self.power_setpoint,
            "effective_heater_power": self.effective_heater_power,
            "internal_gain_watts": self.internal_gain_watts,
            "wind_factor": self.wind_factor,
            "rain_factor": self.rain_factor,
        }

    def from_state_dict(self, state: dict[str, Any]) -> None:
        if "t_air" in state:
            self.t_air = float(state["t_air"])
        if "t_fabric" in state:
            self.t_fabric = float(state["t_fabric"])
        if "external_temperature" in state:
            self.external_temperature = float(state["external_temperature"])
        if "solar_irradiance" in state:
            self.solar_irradiance = max(0.0, float(state["solar_irradiance"]))
        if "power_setpoint" in state:
            self.power_setpoint = _clamp(float(state["power_setpoint"]), 0.0, 1.0)
        if "effective_heater_power" in state:
            self.effective_heater_power = float(state["effective_heater_power"])
        if "internal_gain_watts" in state:
            self.internal_gain_watts = float(state["internal_gain_watts"])
        for factor in ("wind_factor", "rain_factor"):
            if factor in state:
                setattr(self, factor, max(0.0, float(state[factor])))

    @property
    def temperature(self) -> float:
        """Primary output — air temperature."""
        return self.t_air

    def step(self, dt: float) -> None:
        if dt <= 0:
            return
        max_sub = _stable_substep(
            (1.0 / self.r_fabric + self.wind_factor / self.r_inf, self.c_air),
            (1.0 / self.r_fabric + self.rain_factor / self.r_ext, self.c_fabric),
        )
        remaining = dt
        while remaining > 0:
            sub = min(remaining, max_sub)
            self._euler(sub)
            remaining -= sub
        self._update_diagnostics()

    # Fraction of solar gain absorbed directly by the fabric (floors, walls).
    # Shortwave radiation passes through the air and is absorbed primarily by
    # opaque surfaces; a small fraction heats the air directly via dust/humidity.
    SOLAR_FABRIC_FRACTION = 0.9

    def _euler(self, dt: float) -> None:
        heater_power, self.effective_heater_power = lagged_power(
            self.effective_heater_power, self.power_setpoint * self.heater_power_watts, self.thermal_inertia_tau, dt
        )
        self.delivered_joules += heater_power * dt

        # Solar gain — split between fabric (90%) and air (10%)
        q_solar_total = self.solar_irradiance * self.window_area * self.window_transmittance
        q_solar_fabric = q_solar_total * self.SOLAR_FABRIC_FRACTION
        q_solar_air = q_solar_total * (1.0 - self.SOLAR_FABRIC_FRACTION)

        # Fabric ↔ air exchange
        q_fab_to_air = (self.t_fabric - self.t_air) / self.r_fabric

        # F-06/F-14: r_ext and r_inf are resistances, so conductance = factor / r.
        # Wind drives air leakage; wet walls conduct better but do not leak more.
        # Air → outside via infiltration (wind raises effective conductance)
        q_inf = (self.t_air - self.external_temperature) * (self.wind_factor / self.r_inf)

        # Fabric → outside via conduction (rain/moisture raises fabric conductance)
        q_fab_to_ext = (self.t_fabric - self.external_temperature) * (self.rain_factor / self.r_ext)

        # F-05: internal gain (occupancy + cooking) enters the air node
        dT_air = (
            heater_power + self.internal_gain_watts
            + q_solar_air + q_fab_to_air - q_inf
        ) / self.c_air

        dT_fab = (
            q_solar_fabric - q_fab_to_air - q_fab_to_ext
        ) / self.c_fabric

        self.t_air += dT_air * dt
        self.t_fabric += dT_fab * dt
        self.solar_gain_watts = q_solar_total
        self.fabric_heat_flux = q_fab_to_air

    def _update_diagnostics(self) -> None:
        q_solar_air = self.solar_gain_watts * (1.0 - self.SOLAR_FABRIC_FRACTION)
        q_inf_loss = (self.t_air - self.external_temperature) * (self.wind_factor / self.r_inf)
        self.heating_rate, self.heat_loss_rate, self.net_heat_rate = _split_node_rates(
            self.c_air,
            self.effective_heater_power,
            self.internal_gain_watts,
            q_solar_air,
            self.fabric_heat_flux,
            -q_inf_loss,
        )

    @property
    def total_heat_loss_watts(self) -> float:
        """Total instantaneous heat loss through all paths (W), including weather effects."""
        q_inf = (self.t_air - self.external_temperature) * (self.wind_factor / self.r_inf)
        q_fab = (self.t_fabric - self.external_temperature) * (self.rain_factor / self.r_ext)
        return q_inf + q_fab

    @property
    def effective_u_value(self) -> float:
        """Effective overall heat loss coefficient (W/°C) at current state."""
        delta = self.t_air - self.external_temperature
        if abs(delta) < 0.01:
            return 0.0
        return self.total_heat_loss_watts / delta

    @property
    def extra_state(self) -> dict:
        return {
            "fabric_temperature": round(self.t_fabric, 2),
            "solar_gain_w": round(self.solar_gain_watts, 1),
            "internal_gain_w": round(self.internal_gain_watts, 1),
            "fabric_to_air_flux_w": round(self.fabric_heat_flux, 1),
            "total_heat_loss_w": round(self.total_heat_loss_watts, 1),
            "effective_u_value_W_per_C": round(self.effective_u_value, 2),
            "wind_factor": round(self.wind_factor, 3),
            "rain_factor": round(self.rain_factor, 3),
            "infiltration_loss_w": round(
                (self.t_air - self.external_temperature) * (self.wind_factor / self.r_inf), 1
            ),
            "fabric_loss_w": round(
                (self.t_fabric - self.external_temperature) * (self.rain_factor / self.r_ext), 1
            ),
        }


# ---------------------------------------------------------------------------
# Shared radiator water side
# ---------------------------------------------------------------------------

# Water elements in series along a radiator. The inlet is hotter than the outlet,
# so output follows the mean water temperature, as EN 442 ratings assume.
RADIATOR_ELEMENTS = 10


def steady_radiator_output(
    k_radiator: float, exponent: float, t_flow: float, t_room: float, flow_rate: float
) -> float:
    """Return the steady output (W) of the radiator model at a fixed room temperature."""
    conductance = flow_rate * C_WATER
    k_element = k_radiator / RADIATOR_ELEMENTS
    water = t_flow
    for _ in range(RADIATOR_ELEMENTS):
        inlet, lo, hi = water, min(t_room, water), water
        for _ in range(60):
            water = (lo + hi) / 2.0
            if conductance * (inlet - water) > k_element * max(0.0, water - t_room) ** exponent:
                lo = water
            else:
                hi = water
    return conductance * (t_flow - water)


class _SupplyPipe:
    """Cooled water that must be flushed out before hot water reaches the radiator.

    `delay` is the flushing time at maximum flow, so lower flow takes longer.
    Closing the valve stops flow at once. The standing water then cools gradually,
    so a short pause needs only a short flush.
    """

    COOLING_TAU = 900.0  # s, typical of bare 15 mm copper pipe

    def __init__(self, delay: float) -> None:
        self.delay = max(0.0, delay)
        self.cold = self.delay  # seconds of flushing left at maximum flow

    def integrate(
        self, dt: float, flow_fraction: float, max_sub: float, euler: Callable[[float], None]
    ) -> None:
        if flow_fraction <= 0.0:
            self._integrate_interval(dt, max_sub, euler)
            warm = (self.delay - self.cold) * math.exp(-dt / self.COOLING_TAU)
            self.cold = self.delay - warm
            return
        flush = min(dt, self.cold / flow_fraction)
        self._integrate_interval(flush, max_sub, euler)
        self.cold = max(0.0, self.cold - dt * flow_fraction)
        self._integrate_interval(dt - flush, max_sub, euler)

    @staticmethod
    def _integrate_interval(dt: float, max_sub: float, euler: Callable[[float], None]) -> None:
        while dt > 0.0:
            sub = min(dt, max_sub)
            euler(sub)
            dt -= sub


class _RadiatorModel:
    """Common water-side behavior for the radiator models."""

    def __init__(self, pipe_delay: float, initial_temp: float) -> None:
        self.pipe_delay = pipe_delay
        self.valve_fraction = 0.0
        self.delivered_joules = 0.0
        self._pipe = _SupplyPipe(pipe_delay)
        self.t_rad = initial_temp  # radiator starts cold (= room temp)

    @property
    def t_rad(self) -> float:
        """Mean water and metal temperature (°C). Setting it makes it uniform."""
        return sum(self._water) / RADIATOR_ELEMENTS

    @t_rad.setter
    def t_rad(self, temp: float) -> None:
        self._water = [temp] * RADIATOR_ELEMENTS

    @property
    def return_temperature(self) -> float:
        """Temperature of the last water element, at the radiator outlet."""
        return self._water[-1]

    @property
    def power_setpoint(self) -> float:
        return self.valve_fraction

    def set_power_fraction(self, fraction: float) -> None:
        """Set valve position 0–1."""
        self.valve_fraction = _clamp(fraction, 0.0, 1.0)

    @property
    def _valve_flow_fraction(self) -> float:
        return _valve_flow(self.valve_fraction, self.valve_characteristic, self.valve_curve)

    @property
    def _supply_conductance(self) -> float:
        """Heat capacity flow of hot water into the radiator (W/°C)."""
        if self._pipe.cold > 0.0:
            return 0.0
        return self._valve_flow_fraction * self.flow_rate_max * C_WATER

    @property
    def current_water_heat_input(self) -> float:
        """Water-side heat flow at the current supply, return and valve position."""
        return self._supply_conductance * (self.flow_temperature - self.return_temperature)

    def _water_state(self) -> dict[str, Any]:
        state: dict[str, Any] = {"t_rad": self.t_rad, "radiator_water": list(self._water)}
        if self._pipe.delay > 0.0:
            state["pipe_cold_fraction"] = self._pipe.cold / self._pipe.delay
        return state

    def _restore_water_state(self, state: dict[str, Any]) -> None:
        """Restore after the valve position, which older snapshots need here."""
        if "t_rad" in state:
            self.t_rad = float(state["t_rad"])
        water = state.get("radiator_water")
        if isinstance(water, list) and len(water) == RADIATOR_ELEMENTS:
            self._water = [float(temp) for temp in water]
        if "pipe_cold_fraction" in state:
            self._pipe.cold = self._pipe.delay * _clamp(float(state["pipe_cold_fraction"]), 0.0, 1.0)
        elif self._valve_flow_fraction > 0.0:
            self._pipe.cold = 0.0

    def _advance_water(self, dt: float) -> tuple[float, float]:
        """Advance the water one Euler step and return heat input and output (W)."""
        supply = self._supply_conductance
        q_in = self.current_water_heat_input
        room = self.temperature
        k_element = self.k_radiator / RADIATOR_ELEMENTS
        scale = dt * RADIATOR_ELEMENTS / self.c_radiator
        q_out = 0.0
        upstream = self.flow_temperature
        water = []
        for temp in self._water:
            # BS EN 442 power law. Below room temperature the element absorbs heat.
            delta = temp - room
            emitted = math.copysign(k_element * abs(delta) ** self.radiator_exponent, delta)
            q_out += emitted
            water.append(temp + (supply * (upstream - temp) - emitted) * scale)
            upstream = temp
        self._water = water
        self.delivered_joules += q_out * dt
        return q_in, q_out

    @property
    def _emission_conductance(self) -> float:
        """Largest slope of the emission power law in the current state (W/°C)."""
        room = self.temperature
        delta = max(abs(temp - room) for temp in (self.flow_temperature, *self._water))
        exponent = self.radiator_exponent
        return self.k_radiator * exponent * delta ** (exponent - 1.0)

    @property
    def _water_node(self) -> tuple[float, float]:
        """Conductance and capacitance that limit the stable water step."""
        flow = RADIATOR_ELEMENTS * self.flow_rate_max * C_WATER
        return flow + self._emission_conductance, self.c_radiator


# ---------------------------------------------------------------------------
# Model 3 — Wet Radiator
# ---------------------------------------------------------------------------

class WetRadiatorModel(_RadiatorModel):
    """
    Explicit wet radiator model with valve position control.

    State variables
    ---------------
    T_rad  : radiator mean water/metal temperature (°C)
    T_room : room air temperature (°C)

    Heat flows
    ----------
    Q_in   = valve_fraction × m_dot_max × C_water × (T_flow − T_return)
             — heat delivered by hot water to radiator body
             — negative when cooler supply water draws heat from the radiator

    Q_out  = K_rad × |ΔT_rad_room|^n × sign(ΔT)
             — heat emitted by radiator to room (BS EN 442 power law)
             — n ≈ 1.3 for panel radiators

    Q_loss = K_loss × (T_room − T_ext)
             — room heat loss to outside

    ODEs
    ----
    C_rad  · dT_rad/dt  = Q_in − Q_out
    C_room · dT_room/dt = Q_out − Q_loss

    Asymmetry
    ---------
    Heating: Q_in is large (driven by boiler ΔT ~50°C) → fast warm-up
    Cooling: Q_in = 0, Q_out decays as T_rad → T_room → slow cool-down
    This naturally produces the asymmetric response real radiators show.

    Pipe delay
    ----------
    Optional. Cooled water in the supply pipe is flushed out before hot water
    arrives. Closing the valve stops flow at once. See _SupplyPipe.

    Parameters
    ----------
    flow_temperature : float
        Boiler/heat pump flow temperature (°C). Default 70°C (traditional boiler).
    c_radiator : float
        Thermal mass of radiator (water + metal) in J/°C.
        Small single panel: ~3000, large double panel: ~15000.
    k_radiator : float
        BS EN 442 emission coefficient (W/°C^n).
        Sized so that at ΔT=50°C (70°C flow, 20°C room) output ≈ nominal power:
        k_rad = P_nominal / 50^n
    radiator_exponent : float
        BS EN 442 exponent n. Typically 1.3 for panel rads.
    flow_rate_max : float
        Water mass flow at full valve opening (kg/s).
    heat_loss_coeff : float
        Room K-value (W/°C).
    c_room : float
        Room thermal mass (J/°C).
    pipe_delay : float
        Time to flush a fully cooled supply pipe at maximum flow (s).
    valve_curve : tuple or None
        Optional normalized position-to-flow table from parse_valve_curve.
    """

    def __init__(
        self,
        flow_temperature: float = 70.0,
        c_radiator: float = 8_000.0,
        k_radiator: float = 10.0,
        radiator_exponent: float = 1.3,
        flow_rate_max: float = 0.05,
        heat_loss_coeff: float = 50.0,
        c_room: float = 15_000.0,
        pipe_delay: float = 0.0,
        valve_characteristic: str = "linear",
        initial_temp: float = 18.0,
        initial_external_temp: float = 5.0,
        *,
        valve_curve: tuple[tuple[float, float], ...] | None = None,
    ):
        super().__init__(pipe_delay, initial_temp)
        self.flow_temperature = flow_temperature
        self.c_radiator = c_radiator
        self.k_radiator = k_radiator
        self.radiator_exponent = radiator_exponent
        self.flow_rate_max = flow_rate_max
        self.heat_loss_coeff = heat_loss_coeff
        self.c_room = c_room
        self.valve_characteristic = valve_characteristic
        self.valve_curve = valve_curve

        # State
        self.t_room: float = initial_temp
        self.external_temperature: float = initial_external_temp

        # Disturbance inputs (F-05, F-06, F-14) — default to neutral values.
        self.internal_gain_watts: float = 0.0   # F-05: occupancy + cooking (W)
        self.wind_factor: float = 1.0   # F-06: scales infiltration loss
        self.rain_factor: float = 1.0   # F-14: scales fabric loss

        # Diagnostics
        self.effective_heater_power: float = 0.0   # Q_out (W to room)
        self.q_in_watts: float = 0.0               # Q_in (W to radiator)
        self.q_out_watts: float = 0.0              # Q_out (W radiator→room)
        self.heating_rate: float = 0.0             # °C/s room
        self.heat_loss_rate: float = 0.0           # °C/s room
        self.net_heat_rate: float = 0.0            # °C/s room

    @property
    def weather_k_multiplier(self) -> float:
        """Weather factor on the single loss coefficient of this model."""
        return self.wind_factor * self.rain_factor

    @property
    def temperature(self) -> float:
        """Primary output — room temperature."""
        return self.t_room

    def set_external_temperature(self, temp: float) -> None:
        self.external_temperature = temp

    def set_flow_temperature(self, temp: float) -> None:
        self.flow_temperature = temp

    def restore_room_temp(self, temp: float) -> None:
        self.t_room = temp

    def restore_radiator_temp(self, temp: float) -> None:
        self.t_rad = temp

    def to_state_dict(self) -> dict[str, Any]:
        return {
            "t_room": self.t_room,
            "external_temperature": self.external_temperature,
            "flow_temperature": self.flow_temperature,
            "valve_fraction": self.valve_fraction,
            "effective_heater_power": self.effective_heater_power,
            "q_in_watts": self.q_in_watts,
            "q_out_watts": self.q_out_watts,
            "internal_gain_watts": self.internal_gain_watts,
            "wind_factor": self.wind_factor,
            "rain_factor": self.rain_factor,
            **self._water_state(),
        }

    def from_state_dict(self, state: dict[str, Any]) -> None:
        if "t_room" in state:
            self.t_room = float(state["t_room"])
        if "external_temperature" in state:
            self.external_temperature = float(state["external_temperature"])
        if "flow_temperature" in state:
            self.flow_temperature = float(state["flow_temperature"])
        if "valve_fraction" in state:
            self.valve_fraction = _clamp(float(state["valve_fraction"]), 0.0, 1.0)
        if "effective_heater_power" in state:
            self.effective_heater_power = float(state["effective_heater_power"])
        if "q_in_watts" in state:
            self.q_in_watts = float(state["q_in_watts"])
        if "q_out_watts" in state:
            self.q_out_watts = float(state["q_out_watts"])
        if "internal_gain_watts" in state:
            self.internal_gain_watts = float(state["internal_gain_watts"])
        for factor in ("wind_factor", "rain_factor"):
            if factor in state:
                setattr(self, factor, max(0.0, float(state[factor])))
        self._restore_water_state(state)

    def step(self, dt: float) -> None:
        if dt <= 0:
            return
        emission = self._emission_conductance
        max_sub = _stable_substep(
            self._water_node,
            (emission + self.heat_loss_coeff * self.weather_k_multiplier, self.c_room),
        )
        self._pipe.integrate(dt, self._valve_flow_fraction, max_sub, self._euler)
        self._update_diagnostics()

    def _euler(self, dt: float) -> None:
        q_in, q_out = self._advance_water(dt)

        # --- Room heat loss ---
        # F-06/F-14: weather multiplier scales the effective K for room→outside loss
        k_eff = self.heat_loss_coeff * self.weather_k_multiplier
        q_loss = k_eff * (self.t_room - self.external_temperature)

        # --- Integrate ---
        # F-05: internal gain (occupancy + cooking) enters room directly
        dT_room = (q_out + self.internal_gain_watts - q_loss) / self.c_room

        self.t_room += dT_room * dt

        self.q_in_watts = q_in
        self.q_out_watts = q_out
        self.effective_heater_power = q_out  # what matters for the room

    def _update_diagnostics(self) -> None:
        k_eff = self.heat_loss_coeff * self.weather_k_multiplier
        self.heating_rate = (self.q_out_watts + self.internal_gain_watts) / self.c_room
        self.heat_loss_rate = k_eff * (self.t_room - self.external_temperature) / self.c_room
        self.net_heat_rate = self.heating_rate - self.heat_loss_rate

    @property
    def nominal_output_at_dt50(self) -> float:
        """Nominal radiator output at standard ΔT=50°C (W). Useful for sizing check."""
        return self.k_radiator * (50.0 ** self.radiator_exponent)

    @property
    def current_output_fraction(self) -> float:
        """Current heat output as fraction of nominal (at ΔT50)."""
        nom = self.nominal_output_at_dt50
        return self.q_out_watts / nom if nom > 0 else 0.0

    @property
    def extra_state(self) -> dict:
        return {
            "radiator_temperature": round(self.t_rad, 2),
            "internal_gain_w": round(self.internal_gain_watts, 1),
            "weather_k_multiplier": round(self.weather_k_multiplier, 3),
            "q_in_watts": round(self.current_water_heat_input, 1),
            "q_out_watts": round(self.q_out_watts, 1),
            "return_temperature": round(self.return_temperature, 2),
            "nominal_output_w_at_dt50": round(self.nominal_output_at_dt50, 1),
            "output_fraction": round(self.current_output_fraction, 3),
            "valve_position_pct": round(self.valve_fraction * 100, 1),
            "pipe_delay_s": self.pipe_delay,
        }


# ---------------------------------------------------------------------------
# Model 4 — R2C2 Room + Wet Radiator (full combined model)
# ---------------------------------------------------------------------------

class R2C2RadiatorModel(_RadiatorModel):
    """
    Full combined model: wet radiator heating an R2C2 two-node room with solar gain.

    This is the most physically complete model. It has three state variables:

      T_rad  : radiator mean water/metal temperature (°C)
      T_air  : room air temperature (°C)           ← the "measured" temperature
      T_fab  : building fabric temperature (°C)

    Heat flows
    ----------
    Boiler → radiator:
      Q_in  = valve × ṁ_max × C_water × (T_flow − T_return)

    Radiator output split (BS EN 442 / ISO 11855):
      A panel radiator's convective fraction varies by type:
        Type 10 (single panel, no fins):  ~50% convective, ~50% radiative
        Type 11 (single panel + fins):    ~65% convective
        Type 21 (double panel + fins):    ~75% convective
        Type 22 (double panel, 2× fins):  ~80% convective  ← most common UK domestic
        Fan coil / convector:             ~90–95% convective
        Underfloor heating (water):       ~50% convective
      The convective portion heats the air node directly; the radiative portion
      is absorbed by fabric surfaces (walls, floor, ceiling).
      Controlled by radiator_convective_fraction (default 0.75 for type 21/22).

      Q_conv = Q_out × conv_frac      → air node
      Q_rad  = Q_out × (1−conv_frac)  → fabric node

      Total Q_out = K_rad × |T_rad − T_air|^n  (BS EN 442 power law)

    IMPORTANT — c_air definition:
      c_air must represent the air PLUS all room contents that heat up on the
      same timescale as the air: furniture, carpet, curtains, books, clothing.
      This is typically 300,000–600,000 J/°C for a furnished room, NOT the
      ~60,000 J/°C of the air alone. Using only the air mass will produce
      unrealistically fast temperature responses.

    Solar gain (shortwave) — split 90/10 fabric/air:
      Q_solar_total = irradiance × window_area × g-value
      Q_solar_fab   = 0.9 × Q_solar_total   (absorbed by floors/walls)
      Q_solar_air   = 0.1 × Q_solar_total   (minor direct air heating)

    Room heat loss:
      Air → outside via infiltration:   (T_air − T_ext) / R_inf
      Fabric → outside via conduction:  (T_fab − T_ext) / R_ext
      Air ↔ fabric exchange:            (T_air − T_fab) / R_fab

    ODEs
    ----
    C_rad · dT_rad/dt = Q_in − Q_out

    C_air · dT_air/dt = Q_conv             (convective portion of radiator output)
                        + Q_solar_air
                        + (T_fab − T_air) / R_fab
                        − (T_air − T_ext) / R_inf

    C_fab · dT_fab/dt = Q_rad              (radiative portion of radiator output)
                        + Q_solar_fab
                        + (T_air − T_fab) / R_fab   ← note: sign reversal vs dT_air
                        − (T_fab − T_ext) / R_ext

    Parameters
    ----------
    All radiator parameters are identical to WetRadiatorModel.
    All room parameters are identical to R2C2ThermalModel, except
    heater_power_watts is absent (the radiator IS the heater).
    """

    SOLAR_FABRIC_FRACTION = 0.9

    def __init__(
        self,
        # Radiator
        flow_temperature: float = 70.0,
        c_radiator: float = 8_000.0,
        k_radiator: float = 10.0,
        radiator_exponent: float = 1.3,
        radiator_convective_fraction: float = 0.75,
        flow_rate_max: float = 0.05,
        pipe_delay: float = 0.0,
        valve_characteristic: str = "linear",
        # Room — NOTE: c_air must include ALL room contents (furniture etc), not just air
        c_air: float = 350_000.0,
        c_fabric: float = 5_000_000.0,
        r_fabric: float = 0.005,
        r_ext: float = 0.020,
        r_inf: float = 0.067,
        # Solar
        window_area: float = 2.0,
        window_transmittance: float = 0.6,
        # Initial conditions
        initial_temp: float = 18.0,
        initial_external_temp: float = 5.0,
        initial_solar: float = 0.0,
        *,
        valve_curve: tuple[tuple[float, float], ...] | None = None,
    ):
        # Radiator parameters
        super().__init__(pipe_delay, initial_temp)
        self.flow_temperature = flow_temperature
        self.c_radiator = c_radiator
        self.k_radiator = k_radiator
        self.radiator_exponent = radiator_exponent
        self.radiator_convective_fraction = radiator_convective_fraction
        self.flow_rate_max = flow_rate_max
        self.valve_characteristic = valve_characteristic
        self.valve_curve = valve_curve

        # Room parameters
        self.c_air = c_air
        self.c_fabric = c_fabric
        self.r_fabric = r_fabric
        self.r_ext = r_ext
        self.r_inf = r_inf

        # Solar parameters
        self.window_area = window_area
        self.window_transmittance = window_transmittance

        # State variables
        self.t_air: float = initial_temp
        self.t_fabric: float = initial_temp
        self.external_temperature: float = initial_external_temp
        self.solar_irradiance: float = initial_solar

        # Disturbance inputs (F-05, F-06, F-14) — default to neutral values.
        self.internal_gain_watts: float = 0.0   # F-05: occupancy + cooking (W) → air node
        self.wind_factor: float = 1.0   # F-06: scales infiltration loss
        self.rain_factor: float = 1.0   # F-14: scales fabric loss

        # Diagnostics (updated each step)
        self.effective_heater_power: float = 0.0  # total Q_out W from radiator
        self.q_in_watts: float = 0.0              # W into radiator from boiler
        self.q_out_watts: float = 0.0             # W total from radiator
        self.q_conv_watts: float = 0.0            # W convective portion → air
        self.q_rad_watts: float = 0.0             # W radiative portion → fabric
        self.solar_gain_watts: float = 0.0        # total solar gain W
        self.fabric_heat_flux: float = 0.0        # W: fabric→air (positive = heating air)
        self.heating_rate: float = 0.0            # °C/s air node
        self.heat_loss_rate: float = 0.0          # °C/s air node
        self.net_heat_rate: float = 0.0           # °C/s air node

    # ------------------------------------------------------------------
    # Common interface
    # ------------------------------------------------------------------

    @property
    def temperature(self) -> float:
        """Primary output — room air temperature."""
        return self.t_air

    def set_external_temperature(self, temp: float) -> None:
        self.external_temperature = temp

    def set_solar_irradiance(self, irradiance: float) -> None:
        self.solar_irradiance = max(0.0, irradiance)

    def set_flow_temperature(self, temp: float) -> None:
        self.flow_temperature = temp

    def restore_room_temp(self, temp: float) -> None:
        self.t_air = temp

    def restore_fabric_temp(self, temp: float) -> None:
        self.t_fabric = temp

    def restore_radiator_temp(self, temp: float) -> None:
        self.t_rad = temp

    def to_state_dict(self) -> dict[str, Any]:
        return {
            "t_air": self.t_air,
            "t_fabric": self.t_fabric,
            "external_temperature": self.external_temperature,
            "solar_irradiance": self.solar_irradiance,
            "flow_temperature": self.flow_temperature,
            "valve_fraction": self.valve_fraction,
            "effective_heater_power": self.effective_heater_power,
            "q_in_watts": self.q_in_watts,
            "q_out_watts": self.q_out_watts,
            "q_conv_watts": self.q_conv_watts,
            "q_rad_watts": self.q_rad_watts,
            "solar_gain_watts": self.solar_gain_watts,
            "fabric_heat_flux": self.fabric_heat_flux,
            "internal_gain_watts": self.internal_gain_watts,
            "wind_factor": self.wind_factor,
            "rain_factor": self.rain_factor,
            **self._water_state(),
        }

    def from_state_dict(self, state: dict[str, Any]) -> None:
        if "t_air" in state:
            self.t_air = float(state["t_air"])
        if "t_fabric" in state:
            self.t_fabric = float(state["t_fabric"])
        if "external_temperature" in state:
            self.external_temperature = float(state["external_temperature"])
        if "solar_irradiance" in state:
            self.solar_irradiance = max(0.0, float(state["solar_irradiance"]))
        if "flow_temperature" in state:
            self.flow_temperature = float(state["flow_temperature"])
        if "valve_fraction" in state:
            self.valve_fraction = _clamp(float(state["valve_fraction"]), 0.0, 1.0)
        if "effective_heater_power" in state:
            self.effective_heater_power = float(state["effective_heater_power"])
        if "q_in_watts" in state:
            self.q_in_watts = float(state["q_in_watts"])
        if "q_out_watts" in state:
            self.q_out_watts = float(state["q_out_watts"])
        if "q_conv_watts" in state:
            self.q_conv_watts = float(state["q_conv_watts"])
        if "q_rad_watts" in state:
            self.q_rad_watts = float(state["q_rad_watts"])
        if "solar_gain_watts" in state:
            self.solar_gain_watts = float(state["solar_gain_watts"])
        if "fabric_heat_flux" in state:
            self.fabric_heat_flux = float(state["fabric_heat_flux"])
        if "internal_gain_watts" in state:
            self.internal_gain_watts = float(state["internal_gain_watts"])
        for factor in ("wind_factor", "rain_factor"):
            if factor in state:
                setattr(self, factor, max(0.0, float(state[factor])))
        self._restore_water_state(state)

    # ------------------------------------------------------------------
    # Integration
    # ------------------------------------------------------------------

    def step(self, dt: float) -> None:
        if dt <= 0:
            return
        emission = self._emission_conductance
        room = 1.0 / self.r_fabric + emission
        max_sub = _stable_substep(
            self._water_node,
            (room + self.wind_factor / self.r_inf, self.c_air),
            (room + self.rain_factor / self.r_ext, self.c_fabric),
        )
        self._pipe.integrate(dt, self._valve_flow_fraction, max_sub, self._euler)
        self._update_diagnostics()

    def _euler(self, dt: float) -> None:
        q_in, q_out = self._advance_water(dt)

        # --- Radiator heat output split (BS EN 442 / ISO 11855) ---
        # The convective fraction heats the air directly; the radiative fraction
        # is absorbed by fabric surfaces (walls, floor, ceiling).
        q_conv = q_out * self.radiator_convective_fraction        # → air node
        q_rad  = q_out * (1.0 - self.radiator_convective_fraction)  # → fabric node

        # --- Solar gain split ---
        q_solar_total = self.solar_irradiance * self.window_area * self.window_transmittance
        q_solar_fab = q_solar_total * self.SOLAR_FABRIC_FRACTION
        q_solar_air = q_solar_total * (1.0 - self.SOLAR_FABRIC_FRACTION)

        # --- Room heat exchange ---
        q_fab_to_air = (self.t_fabric - self.t_air) / self.r_fabric
        # F-06/F-14: wind drives air leakage, rain raises wall conductance
        q_inf        = (self.t_air    - self.external_temperature) * (self.wind_factor / self.r_inf)
        q_fab_to_ext = (self.t_fabric - self.external_temperature) * (self.rain_factor / self.r_ext)

        # --- ODEs ---

        dT_air = (
            q_conv                       # convective portion of radiator output → air
            + q_solar_air
            + q_fab_to_air               # fabric convects into air (or absorbs from air if cold)
            + self.internal_gain_watts   # F-05: occupancy + cooking gain → air node
            - q_inf                      # infiltration loss (weather-adjusted)
        ) / self.c_air

        dT_fab = (
            q_rad          # radiative portion of radiator output absorbed by fabric
            + q_solar_fab  # solar absorbed by fabric
            - q_fab_to_air # fabric loses heat to air (equal and opposite to dT_air term)
            - q_fab_to_ext # fabric loses heat to outside (weather-adjusted)
        ) / self.c_fabric

        # --- Integrate ---
        self.t_air     += dT_air * dt
        self.t_fabric  += dT_fab * dt

        # Store instantaneous flows for diagnostics
        self.q_in_watts             = q_in
        self.q_out_watts            = q_out
        self.q_conv_watts           = q_conv
        self.q_rad_watts            = q_rad
        self.effective_heater_power = q_out   # total output from radiator
        self.solar_gain_watts       = q_solar_total
        self.fabric_heat_flux       = q_fab_to_air

    def _update_diagnostics(self) -> None:
        q_inf = (self.t_air - self.external_temperature) * (self.wind_factor / self.r_inf)
        q_solar_air = self.solar_gain_watts * (1.0 - self.SOLAR_FABRIC_FRACTION)
        self.heating_rate, self.heat_loss_rate, self.net_heat_rate = _split_node_rates(
            self.c_air,
            self.q_conv_watts,
            self.internal_gain_watts,
            q_solar_air,
            self.fabric_heat_flux,
            -q_inf,
        )

    # ------------------------------------------------------------------
    # Computed properties
    # ------------------------------------------------------------------

    @property
    def nominal_output_at_dt50(self) -> float:
        return self.k_radiator * (50.0 ** self.radiator_exponent)

    @property
    def current_output_fraction(self) -> float:
        nom = self.nominal_output_at_dt50
        return self.q_out_watts / nom if nom > 0 else 0.0

    @property
    def total_heat_loss_watts(self) -> float:
        """Total heat loss through all external paths (W), including weather effects."""
        q_inf = (self.t_air    - self.external_temperature) * (self.wind_factor / self.r_inf)
        q_fab = (self.t_fabric - self.external_temperature) * (self.rain_factor / self.r_ext)
        return q_inf + q_fab

    @property
    def effective_u_value(self) -> float:
        delta = self.t_air - self.external_temperature
        if abs(delta) < 0.01:
            return 0.0
        return self.total_heat_loss_watts / delta

    @property
    def extra_state(self) -> dict:
        q_inf = (self.t_air - self.external_temperature) * (self.wind_factor / self.r_inf)
        q_fab = (self.t_fabric - self.external_temperature) * (self.rain_factor / self.r_ext)
        return {
            "radiator_temperature":      round(self.t_rad, 2),
            "fabric_temperature":        round(self.t_fabric, 2),
            "q_in_watts":                round(self.current_water_heat_input, 1),
            "q_out_watts":               round(self.q_out_watts, 1),
            "q_conv_watts":              round(self.q_conv_watts, 1),
            "q_rad_to_fabric_watts":     round(self.q_rad_watts, 1),
            "convective_fraction":       self.radiator_convective_fraction,
            "return_temperature":        round(self.return_temperature, 2),
            "internal_gain_w":           round(self.internal_gain_watts, 1),
            "wind_factor": round(self.wind_factor, 3),
            "rain_factor": round(self.rain_factor, 3),
            "solar_gain_w":              round(self.solar_gain_watts, 1),
            "fabric_to_air_flux_w":      round(self.fabric_heat_flux, 1),
            "infiltration_loss_w":       round(q_inf, 1),
            "fabric_loss_w":             round(q_fab, 1),
            "total_heat_loss_w":         round(self.total_heat_loss_watts, 1),
            "effective_u_value_W_per_C": round(self.effective_u_value, 2),
            "nominal_output_w_at_dt50":  round(self.nominal_output_at_dt50, 1),
            "output_fraction":           round(self.current_output_fraction, 3),
            "valve_position_pct":        round(self.valve_fraction * 100, 1),
        }
