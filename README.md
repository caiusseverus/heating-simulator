# Heating Simulator — Home Assistant Integration

A custom integration providing physics-based room thermal models for testing and tuning thermostat controllers, TRV automations, PID loops, and smart heating systems — without needing real hardware.

---

## Features

- **Four thermal models** of increasing physical fidelity — from a simple single-node model to a full wet radiator with two-node room and solar gain
- **Sensor imperfection pipeline** — simulate real-world sensor lag, bias, noise, quantisation, and rate-limiting
- **Disturbance inputs** — diurnal external temperature profile, stochastic occupancy and cooking heat gain, and wind/rain effects on heat loss
- **Behavioural calibration** — derive model parameters from observed room behaviour instead of physical measurements
- **Radiator controls** — [custom valve flow curves](docs/configuration.md#valve_curve) and optional [weather, load, or combined flow-temperature compensation](docs/configuration.md#flow-temperature-compensation)
- **Live overrides** — adjust solar irradiance, outdoor temperature, and manual flow temperature via number entities
- **Service calls** — `reset_model` to set known initial conditions, `set_weather` to update wind and rain live
- **State restoration** — the full simulator state is saved every 30 seconds and on shutdown, then restored on restart
- **Room profiles** — [seven building types and four kinds of heating](docs/room-profiles.md), calculated from published data
- **Copy of a real room** — [find a simulated room that responds like yours](docs/room-copy.md) from the history of an electric heater
- **Side-by-side comparisons** — a [sidebar page](docs/page.md) that runs thermostats faster than real time
- **Automated testing** — [Home Assistant actions](docs/agent-guide.md) that let an agent run comparisons and read scores and debug values, for example [through ha-mcp](#testing-with-an-agent)
- **Simulated TRV** — a climate entity with opening and closing degrees, like a Sonoff TRVZB, for [setting up a Versatile Thermostat over climate](docs/usage-examples.md#versatile-thermostat-over-climate-with-direct-valve-control) without the hardware
- **Two control inputs** — proportional (0–100% number entity) or PWM (on/off switch)

---

## Models

| Model | Key | State variables | Best for |
|---|---|---|---|
| Simple (R1C1) | `simple` | T_room | Quick tests, thermostat validation |
| R2C2 + Solar | `r2c2` | T_air, T_fab | Fabric lag, solar gain testing |
| Wet Radiator | `radiator` | T_rad, T_room | TRV/PID tuning, flow temperature effects |
| R2C2 + Radiator | `r2c2_radiator` | T_rad, T_air, T_fab | Full physical simulation |

---

## Installation

With [HACS](https://hacs.xyz), which also tells you about updates:

1. In HACS, open the menu at the top right and choose **Custom repositories**.
2. Add `https://github.com/caiusseverus/heating-simulator` with the type **Integration**.
3. Find **Heating Simulator** in HACS and download it.

Or by hand: copy this repository into `config/custom_components/heating_simulator`, including its subfolders.

Then:

1. Restart Home Assistant.
2. **Settings → Devices & Services → Add Integration → Heating Simulator**
3. Choose a building and heating type, or enter your own settings: first the name, model and temperatures, then the model's parameters, sensor imperfection and disturbances.

To reconfigure without removing the entry: **Settings → Devices & Services → Heating Simulator → Configure**.

---

## Comparing thermostats

Add a simulated room first. **Heating Simulator** then appears in the sidebar for administrators. The [page guide](docs/page.md) explains how to compare default thermostats, copies of your own, or different settings.

Comparisons never control your devices or change your thermostats.

### Testing with an agent

An agent connected to Home Assistant through [ha-mcp](https://github.com/homeassistant-ai/ha-mcp), or Home Assistant's own MCP server, can run the same comparisons. It needs an administrator account, and ha-mcp must not be in Read Only Mode. Ask it, for example:

> Call the Home Assistant action `heating_simulator.get_agent_guide` and follow it. Copy my living room thermostat, and test whether a SmartPI deadband of 0.1 is better than its current setting.

The [guide](docs/agent-guide.md) covers starting a test, reading scores, retrieving SmartPI's debug output and testing another version of the code.

---

## Quick Configuration

| Setting | What it does |
|---|---|
| `model_type` | Choose which thermal model to use |
| `initial_temperature` | Starting room temperature (°C) |
| `external_temperature_entity` | Live outdoor sensor (takes priority over fixed value) |
| `external_temperature_fixed` | Fixed fallback outdoor temperature (°C) |
| `update_interval_seconds` | Simulation tick rate — lower = smoother, more CPU |

For model-specific parameters, calibration, sensor imperfection, and disturbance settings, see the full configuration reference.

---

## Documentation

| Document | Contents |
|---|---|
| [docs/whats-new.md](docs/whats-new.md) | Summary of recent changes and new features |
| [docs/models.md](docs/models.md) | Mathematical models, equations, sizing guidance, behavioural calibration |
| [docs/configuration.md](docs/configuration.md) | All configuration parameters with descriptions and recommended values |
| [docs/entities.md](docs/entities.md) | Full entity reference (sensors, numbers, switches, simulated TRV) |
| [docs/room-profiles.md](docs/room-profiles.md) | Building and heating types, how they were checked, and their limits |
| [docs/room-copy.md](docs/room-copy.md) | Copying a real room from its history, how well it works, and its limits |
| [docs/page.md](docs/page.md) | Comparing thermostats from the sidebar |
| [docs/agent-guide.md](docs/agent-guide.md) | Running comparisons through Home Assistant actions, for agents and scripts |
| [docs/simrunner.md](docs/simrunner.md) | The same comparisons from the command line |
| [docs/usage-examples.md](docs/usage-examples.md) | Automation examples, dashboard YAML, testing workflows |

### Switch timing and sensor publication

The update interval controls scheduled sensor publication. PWM and linear power changes
advance the thermal model to the command receipt time using the previous power state,
then apply the new state. Fractional-second ON/OFF durations are retained, including
pulses entirely between publications. Switches and input controls update immediately;
sensors publish on the configured interval (and on an explicit model reset).

The existing thermal equations and radiator transport delays still determine physical
response and numerical accuracy; exact command timing does not imply identical final
temperatures for pulses at different times.
