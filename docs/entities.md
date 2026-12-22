# Entity Reference

All entities use the integration name as a prefix (e.g. `sensor.heating_sim_room_temperature` if the entry is named "Heating Sim"). Home Assistant sets these IDs when it first adds an entity, so an older installation may differ.

---

## Sensor Entities

### All models

| Entity | Description | Unit |
|---|---|---|
| `sensor.*_room_temperature` | Primary room air temperature, after sensor imperfection pipeline | °C |
| `sensor.*_room_temperature_true` | Raw model temperature before any sensor imperfection pipeline stage | °C |
| `sensor.*_heating_rate` | Rate of heat input to the air node | °C/s |
| `sensor.*_heat_loss_rate` | Rate of heat loss from the air node | °C/s |
| `sensor.*_net_heating_rate` | Net rate of temperature change: positive = warming, negative = cooling | °C/s |
| `sensor.*_effective_heater_power` | Heat actually delivered to the air node (W) | W |
| `sensor.*_external_temperature` | External temperature currently used by the model | °C |

`sensor.*_room_temperature_true` is always available. Use it alongside `sensor.*_room_temperature` to observe the effect of any active sensor imperfections.

---

### Simple model (additional entities)

| Entity | Description | Unit |
|---|---|---|
| `sensor.*_steady_state_temperature` | Equilibrium temperature the room would reach at current power and T_ext | °C |

The `steady_state_temperature` entity includes the following attributes:

| Attribute | Description |
|---|---|
| `room_tau_s` | Room time constant C/K in seconds |
| `heater_inertia_tau_s` | Heater lag time constant τ in seconds |
| `internal_gain_w` | Current internal gain from occupancy/cooking (W) |
| `weather_k_multiplier` | Current weather multiplier on K |

---

### R2C2 model (additional entities)

| Entity | Description | Unit |
|---|---|---|
| `sensor.*_fabric_temperature` | Building fabric (walls/floor/ceiling) temperature | °C |
| `sensor.*_solar_gain` | Total solar heat gain through windows | W |
| `sensor.*_total_heat_loss` | Combined heat loss through all paths | W |

`sensor.*_total_heat_loss` includes per-path breakdown in attributes:

| Attribute | Description |
|---|---|
| `infiltration_loss_w` | Heat loss through infiltration path (W) |
| `fabric_loss_w` | Heat loss through fabric path (W) |
| `effective_u_value_W_per_C` | Overall heat loss coefficient at current state |
| `fabric_to_air_flux_w` | Heat flux from fabric to air (positive = warming air) |
| `wind_factor` | Current wind multiplier on infiltration loss |
| `rain_factor` | Current rain multiplier on fabric loss |

---

### Wet Radiator model (additional entities)

| Entity | Description | Unit |
|---|---|---|
| `sensor.*_radiator_temperature` | Radiator mean water/metal temperature | °C |
| `sensor.*_applied_flow_temperature` | Supply temperature applied to the radiator | °C |
| `sensor.*_radiator_heat_input` | Water-side heat input, negative when cooler supply water removes heat | W |
| `sensor.*_radiator_heat_output` | Q_out: heat emitted by the radiator to the room | W |
| `sensor.*_return_temperature` | Water temperature at the radiator outlet | °C |

`sensor.*_radiator_heat_output` includes additional attributes:

| Attribute | Description |
|---|---|
| `nominal_output_w_dt50` | Radiator nameplate output at standard ΔT50 (W) |
| `output_fraction` | Current output as a fraction of nominal ΔT50 output |

---

**Applied Flow Temperature** updates on the normal sensor publication interval.
Its `mode` attribute identifies the active compensation mode. Automatic modes
also report `base_temperature`, `load_adjustment`, `raw_temperature`, and
`limited`. The `room_error` attribute is the target minus simulated room
temperature in Load and Combined modes.

### R2C2 + Radiator model (additional entities)

All R2C2 additional entities and all Wet Radiator additional entities, combined. The `sensor.*_radiator_heat_output` entity exposes the same two attributes as in the plain Wet Radiator model.

---

## Number (Input) Entities

These entities allow you to drive the simulation and override parameters.

### All models

| Entity | Description | Range | Unit |
|---|---|---|---|
| `number.*_heater_power_input` | Heater power, for modulating controllers. Simple and R2C2 models. | 0–100 | % |
| `number.*_valve_position` | Valve position, for modulating controllers. Radiator models. | 0–100 | % |
| `number.*_external_temperature_override` | Live external temperature. A later update from a bound entity takes over. Unavailable while the daily temperature profile is enabled. | −30 to 50 | °C |

---

### With wind or rain sensitivity

Each appears only if its [sensitivity](configuration.md#wind-and-rain-effects-f-06-f-14) is above 0.

| Entity | Description | Range | Unit |
|---|---|---|---|
| `number.*_wind_speed` | Live wind speed | 0–50 | m/s |
| `number.*_rain_intensity` | Live rain intensity, from dry to heavy | 0–1 | — |

---

### R2C2 and R2C2 + Radiator models (additional)

| Entity | Description | Range | Unit |
|---|---|---|---|
| `number.*_solar_irradiance_override` | Solar irradiance override. Writes directly to the model; the configured entity or fixed value will resume control on its next state-change event. | 0–1 200 | W/m² |

---

### Wet Radiator and R2C2 + Radiator models (additional)

| Entity | Description | Range | Unit |
|---|---|---|---|
| `number.*_flow_temperature_override` | Manual supply temperature. Available when compensation is disabled. A subsequent update from a bound flow-temperature entity takes over. | 20–85 | °C |
| `number.*_compensation_room_target` | Live room target for Load and Combined modes. Defaults to 20 °C and is stored in the simulator snapshot. | 5–35 | °C |

---

## Switch Entities

### All models

| Entity | Description |
|---|---|
| `switch.*_heater_switch_pwm` | On/off heater control, for on/off and PWM thermostats. It sets the same input as the number entity to 100% or 0%, and the most recent command to either applies. |

---

## Simulated TRV

For rooms with a radiator or underfloor heating, when **Simulate a TRV** is on. It is for thermostats that control a TRV, such as a [Versatile Thermostat over climate](usage-examples.md#versatile-thermostat-over-climate-with-direct-valve-control).

| Entity | Description | Range | Unit |
|---|---|---|---|
| `climate.*_trv` | The TRV's own thermostat, heat or off | 4–35 | °C |
| `number.*_trv_opening_degree` | Valve position while the TRV calls for heat | 0–100 | % |
| `number.*_trv_closing_degree` | How far the valve closes otherwise. 100% is shut. | 0–100 | % |

The TRV then sets the valve, so `number.*_valve_position` and the heater switch only show its state and refuse commands. See [how it behaves](simrunner.md#simulated-trv).

---

## State Restoration

The simulator saves its full state every 30 seconds, and on shutdown or reload. On startup it restores temperatures, heater or valve position, pending pipe delay, and live input overrides. After a crash, at most about 30 seconds of simulation is lost.

- **Changed settings win.** If you change the outdoor temperature, solar, flow temperature, wind or rain settings in Configure, the new setting replaces the saved live value for that input. Other live values are kept.
- **Time of day** follows the wall clock after downtime. The room is not simulated while Home Assistant is stopped.

If no saved state exists, these entities restore their own last value instead:

| Model | Restored temperatures |
|---|---|
| Simple | `sensor.*_room_temperature_true` |
| R2C2 | `sensor.*_room_temperature_true`, `sensor.*_fabric_temperature` |
| Wet Radiator | `sensor.*_room_temperature_true`, `sensor.*_radiator_temperature` |
| R2C2 + Radiator | `sensor.*_room_temperature_true`, `sensor.*_fabric_temperature`, `sensor.*_radiator_temperature` |

The number entities restore their inputs, including the heater or valve position. The degraded room sensor and the switch are not used for restoration.
