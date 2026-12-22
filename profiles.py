"""Room profiles for common building and heating types.

Simulator settings are calculated from published figures, not typed in. Sources,
named in brackets where each figure is used:

  [RdSAP]    RdSAP 10 specification, BRE, June 2025
  [SAP]      SAP 10.2 specification, BRE, April 2023
  [HEM]      Home Energy Model HEM-TP-07 Thermal mass, DESNZ, 2025
  [ISO]      ISO 13790 simple hourly method
  [WALLS]    In-situ measurements of wall U-values in English housing, BRE, 2014, table 4
  [EN442]    Stelrad Compact with Style data sheet, tested to BS EN 442
  [UFH]      Timoleon Staple data sheet: tiles, 65 mm screed, pipes 150 mm apart
  [EN1264]   EN 1264 limits and surface coefficient, as given in Danfoss VGCTC202
  [FLEX]     Bacher and Madsen, Identifying suitable models for the heat dynamics of
             buildings, 2011, table 3, model TiTeTh: a two-node fit to a real building
  [CIBSE]    CIBSE Guide A design temperatures, as given by the MCS calculator

docs/room-profiles.md explains the method and what has been checked. This module
uses no Home Assistant code, so the simulation runner can use it as well.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

try:
    from . import const as c
except ImportError:  # used outside Home Assistant
    import const as c

# The room: a 4 x 5 m living room next to rooms at the same temperature.
FLOOR_AREA = 20.0  # m²
HEIGHT = 2.4  # m
DWELLING_VOLUME = 216.0  # m³, a 90 m² home

DESIGN_INDOOR = 21.0  # °C
DESIGN_OUTDOOR = -3.0  # °C, 99.6% values run from about -1.5 to -5 across England [CIBSE]
WINTER_WIND = 4.84  # m/s, UK average for November to March [SAP table U2]
# Spare output so the room can also warm up. These two are design choices. A heated
# floor is limited by its surface temperature and normally runs all day.
WARM_UP = 15.0  # W/m² of floor
UNDERFLOOR_MARGIN = 1.15

AIR_HEAT_CAPACITY = 0.33  # Wh/(m³·K) [SAP]
WATER = 4186.0  # J/(kg·K)
STEEL = 500.0  # J/(kg·K)
SCREED = 2000.0 * 1000.0  # J/(m³·K), density times specific heat

# What a room sensor follows: air, furniture and the inner skin of the walls. The
# fit gave 1.07 kWh/K for 120 m². Air and furniture alone are 10,000 [HEM], which
# makes rooms react faster than measured ones.
FAST_MASS = 32_000.0  # J/K per m² of floor [FLEX]
# These two in series give 9.2 W/K per m² of floor. The fit gave 9.7 [FLEX].
SURFACE_TO_AIR = 3.45 * 4.5  # W/K per m² of floor [ISO]
MASS_TO_SURFACE = 9.1 * 2.5  # W/K per m² of floor, medium construction [ISO]


@dataclass(frozen=True)
class Building:
    """The outside surfaces of the room, and how the building is made."""

    name: str
    description: str
    wall_u: float  # W/(m²·K)
    window_u: float
    window_g: float
    wall_length: float  # m of outside wall
    window_area: float  # m²
    mass: float  # J/K per m² of floor
    bridging: float  # W/(m²·K) over all exposed area
    ground_floor: str | None  # "timber", "solid" or None for a heated room below
    floor_insulation: float = 0.0  # m
    timber_frame: bool = False
    chimney: bool = False


@dataclass(frozen=True)
class Heating:
    name: str
    description: str
    kind: str  # "radiator", "underfloor" or "electric"
    flow: float = 0.0  # °C
    drop: float = 0.0  # °C between flow and return at design conditions


# Window, thermal mass and bridging figures, and newer walls: [RdSAP] tables 6, 21, 22
# and 24. Older walls are the means measured in 85 solid, 50 empty cavity and 109
# filled cavity walls [WALLS], because the tables overstate most of their losses.
BUILDINGS: dict[str, Building] = {
    "victorian_terrace": Building(
        "Victorian terrace",
        "Before 1930. Solid brick, timber ground floor, older double glazing.",
        wall_u=1.57, window_u=2.8, window_g=0.76, wall_length=4, window_area=2.5,
        mass=250_000, bridging=0.15, ground_floor="timber",
    ),
    "victorian_internal_insulation": Building(
        "Victorian, insulated inside",
        "Solid brick with 50 mm of insulation inside, which hides the thermal mass. Newer double glazing.",
        wall_u=0.55, window_u=2.0, window_g=0.72, wall_length=4, window_area=2.5,
        mass=100_000, bridging=0.15, ground_floor="timber",
    ),
    "cavity_semi": Building(
        "1930s-60s semi, empty cavity",
        "Front room with a bay. Unfilled cavity wall, solid floor, older double glazing.",
        wall_u=1.38, window_u=2.8, window_g=0.76, wall_length=5, window_area=3.5,
        mass=250_000, bridging=0.15, ground_floor="solid",
    ),
    "filled_cavity_semi": Building(
        "1930s-60s semi, filled cavity",
        "Front room with a bay. Insulated cavity wall, solid floor, newer double glazing.",
        wall_u=0.67, window_u=2.0, window_g=0.72, wall_length=5, window_area=3.5,
        mass=250_000, bridging=0.15, ground_floor="solid",
    ),
    "modern_masonry": Building(
        "New build, masonry",
        "2012 to 2022. Insulated cavity walls and floor, two outside walls.",
        wall_u=0.28, window_u=1.4, window_g=0.72, wall_length=9, window_area=3.5,
        mass=250_000, bridging=0.08, ground_floor="solid", floor_insulation=0.1,
    ),
    "modern_timber_frame": Building(
        "New build, timber frame",
        "2012 to 2022. As well insulated as masonry, with much less thermal mass. Two outside walls.",
        wall_u=0.28, window_u=1.4, window_g=0.72, wall_length=9, window_area=3.5,
        mass=100_000, bridging=0.08, ground_floor="solid", floor_insulation=0.1, timber_frame=True,
    ),
    "flat": Building(
        "Flat, middle floor",
        "Filled cavity walls, one outside wall, heated flats above and below.",
        wall_u=0.67, window_u=2.0, window_g=0.72, wall_length=5, window_area=3.0,
        mass=250_000, bridging=0.15, ground_floor=None,
    ),
}

HEATING: dict[str, Heating] = {
    "boiler_radiator": Heating(
        "Boiler and radiator", "70 °C flow, 50 °C return at full load.", "radiator", flow=70, drop=20
    ),
    "heat_pump_radiator": Heating(
        "Heat pump and radiator", "45 °C flow, 40 °C return at full load, with larger radiators.",
        "radiator", flow=45, drop=5,
    ),
    "underfloor": Heating(
        "Underfloor heating", "Water pipes in a 65 mm screed under tiles.", "underfloor", drop=5
    ),
    "electric": Heating("Electric panel heater", "Direct electric heat, switched on and off.", "electric"),
}

# 600 mm high radiators: W/m at 75/65/20 °C, exponent, kg/m, litres/m, share by convection.
# [EN442], except for the convective shares, which are the ones in docs/models.md.
_RADIATORS = (("single", 870, 1.28, 24.27, 3.23, 0.65), ("double", 1601, 1.31, 38.40, 6.20, 0.80))
_RADIATOR_LENGTHS = (0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0)  # m [EN442]
_ELECTRIC_SIZES = (500, 750, 1000, 1250, 1500, 2000, 2500, 3000)  # W, common retail sizes

UNDERFLOOR_OUTPUT = 4.7  # W/m² per °C of mean water above room: 69, 94, 118 W/m² at 15, 20, 25 °C [UFH]
FLOOR_SURFACE = 11.1  # W/m² per °C of floor above room [EN1264]
MAX_FLOOR_TEMP = 29.0  # °C [EN1264]
SCREED_DEPTH = 0.065  # m
UNDERFLOOR_CONVECTION = 0.5  # docs/models.md


class ProfileError(ValueError):
    """The building and heating types do not work together."""


def _floor_u(building: Building) -> float:
    """Return the ground floor U-value by ISO 13370, as in [RdSAP] section 5.12."""
    if building.ground_floor is None:
        return 0.0
    wall, soil = 0.3, 1.5
    size = 2 * FLOOR_AREA / building.wall_length
    insulation = building.floor_insulation / 0.035
    if building.ground_floor == "timber":
        depth = wall + soil * 0.21
        ground = 2 * soil * math.log(math.pi * size / depth + 1) / (math.pi * size + depth)
        space = 2 * 0.3 * 1.5 / size + 1450 * 0.003 * 5 * 0.05 / size
        return 1 / (2 * 0.17 + 0.2 + insulation + 1 / (ground + space))
    depth = wall + soil * (0.17 + insulation + 0.04)
    if depth < size:
        return 2 * soil * math.log(math.pi * size / depth + 1) / (math.pi * size + depth)
    return soil / (0.457 * size + depth)


def air_changes(building: Building) -> float:
    """Return winter air changes an hour, by worksheet lines 8 to 25 of [SAP]."""
    structure = 0.25 if building.timber_frame else 0.35
    floor = 0.2 if building.ground_floor == "timber" else 0.0
    windows = 0.25 - 0.2 * 1.0  # all draught-stripped
    fans = 2 * 10 / DWELLING_VOLUME
    infiltration = 0.1 + structure + floor + 0.05 + windows + fans
    rate = infiltration * (1 - 0.075 * 2) * WINTER_WIND / 4
    return rate if rate >= 1 else 0.5 + 0.5 * rate**2


@dataclass(frozen=True)
class HeatLoss:
    """Heat lost for each °C between indoors and outdoors, in W/K."""

    air: float  # ventilation
    fabric: float  # everything else, joined to the room surfaces as in [ISO]

    @property
    def total(self) -> float:
        return self.air + self.fabric

    @property
    def design_watts(self) -> float:
        return self.total * (DESIGN_INDOOR - DESIGN_OUTDOOR)


def heat_loss(building: Building) -> HeatLoss:
    wall = building.wall_length * HEIGHT - building.window_area
    floor = FLOOR_AREA if building.ground_floor else 0.0
    exposed = wall + building.window_area + floor
    # [SAP] adds 0.04 m²K/W for curtains.
    window_u = 1 / (1 / building.window_u + 0.04)
    ventilation = AIR_HEAT_CAPACITY * air_changes(building) * FLOOR_AREA * HEIGHT
    return HeatLoss(
        air=ventilation,
        fabric=window_u * building.window_area + wall * building.wall_u + floor * _floor_u(building) + building.bridging * exposed,
    )


def _room(building: Building, loss: HeatLoss, underfloor: bool) -> dict[str, Any]:
    coupling = 1 / (1 / SURFACE_TO_AIR + 1 / MASS_TO_SURFACE) * FLOOR_AREA
    mass = building.mass
    if underfloor:
        mass -= 75_000 if building.mass > 150_000 else 20_000  # the floor is modelled as the emitter [SAP table 1e]
    return {
        c.CONF_C_AIR: round(FAST_MASS * FLOOR_AREA),
        c.CONF_C_FABRIC: round(mass * FLOOR_AREA),
        c.CONF_R_FABRIC: round(1 / coupling, 5),
        # Heat crosses the air-to-mass resistance first, so only the rest belongs here.
        c.CONF_R_EXT: round(1 / loss.fabric - 1 / coupling, 5),
        c.CONF_R_INF: round(1 / loss.air, 5),
        c.CONF_WINDOW_AREA: building.window_area,
        # [SAP] section 6: angle 0.9, frame 0.7, average overshading 0.77.
        c.CONF_WINDOW_TRANSMITTANCE: round(building.window_g * 0.9 * 0.7 * 0.77, 3),
    }


def _radiator(heating: Heating, needed: float) -> dict[str, Any]:
    """Choose the smallest catalogue radiator, or pair of radiators, with enough output."""
    above_room = heating.flow - heating.drop / 2 - DESIGN_INDOOR
    options = []
    for _, rated, exponent, metal, water, convective in _RADIATORS:
        for count in (1, 2):
            for length in _RADIATOR_LENGTHS:
                size = count * length
                if rated * size * (above_room / 50) ** exponent >= needed:
                    options.append((count, size, rated, exponent, metal, water, convective))
    if not options:
        raise ProfileError(f"No radiator gives {needed:.0f} W at a {heating.flow:.0f} °C flow")
    _, size, rated, exponent, metal, water, convective = min(options)
    output = rated * size * (above_room / 50) ** exponent
    return {
        c.CONF_FLOW_TEMP: heating.flow,
        c.CONF_K_RAD: round(rated * size / 50**exponent, 3),
        c.CONF_RAD_EXPONENT: exponent,
        c.CONF_C_RAD: round(size * (metal * STEEL + water * WATER)),
        c.CONF_RAD_CONVECTIVE_FRACTION: convective,
        c.CONF_FLOW_RATE_MAX: round(output / (WATER * heating.drop), 4),
    }


def _underfloor(heating: Heating, needed: float) -> dict[str, Any]:
    """Size the water temperature of a heated floor."""
    output = needed / FLOOR_AREA
    if DESIGN_INDOOR + output / FLOOR_SURFACE > MAX_FLOOR_TEMP:
        raise ProfileError(f"The floor would have to be hotter than {MAX_FLOOR_TEMP:.0f} °C")
    # The model's emitter is at water temperature. The screed is cooler, so it
    # stores less: half way between the water and the floor surface on average.
    stored = (1 + UNDERFLOOR_OUTPUT / FLOOR_SURFACE) / 2
    return {
        c.CONF_FLOW_TEMP: math.ceil(DESIGN_INDOOR + output / UNDERFLOOR_OUTPUT + heating.drop / 2),
        c.CONF_K_RAD: round(UNDERFLOOR_OUTPUT * FLOOR_AREA, 1),
        c.CONF_RAD_EXPONENT: 1.0,
        c.CONF_C_RAD: round(SCREED * SCREED_DEPTH * FLOOR_AREA * stored),
        c.CONF_RAD_CONVECTIVE_FRACTION: UNDERFLOOR_CONVECTION,
        c.CONF_FLOW_RATE_MAX: round(needed / (WATER * heating.drop), 4),
    }


def room_config(building_key: str, heating_key: str) -> dict[str, Any]:
    """Return simulator settings for a building and heating type."""
    try:
        building, heating = BUILDINGS[building_key], HEATING[heating_key]
    except KeyError as err:
        raise ProfileError(f"There is no profile called {err}") from err
    loss = heat_loss(building)
    needed = loss.design_watts + WARM_UP * FLOOR_AREA
    config = _room(building, loss, heating.kind == "underfloor")
    if heating.kind == "electric":
        size = next((size for size in _ELECTRIC_SIZES if size >= needed), None)
        if size is None:
            raise ProfileError(f"No panel heater gives {needed:.0f} W")
        return {c.CONF_MODEL_TYPE: c.MODEL_R2C2, **config, c.CONF_HEATER_POWER_R2C2: size}
    if heating.kind == "radiator":
        emitter = _radiator(heating, needed)
    else:
        emitter = _underfloor(heating, loss.design_watts * UNDERFLOOR_MARGIN)
    return {c.CONF_MODEL_TYPE: c.MODEL_R2C2_RADIATOR, **config, **emitter}


def combinations() -> list[tuple[str, str]]:
    """Return the building and heating types that work together."""
    found = []
    for building in BUILDINGS:
        for heating in HEATING:
            try:
                room_config(building, heating)
            except ProfileError:
                continue
            found.append((building, heating))
    return found
