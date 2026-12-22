# What's new

## Version 1.2.0-beta.1

- **Copy a real room.** Create a simulated room that warms and cools like yours, from the history of an electric heater, a thermometer and an outdoor sensor. It says how far to trust the result, and refuses history that does not add up. [Guide](room-copy.md)
- **Heater delay in the R2C2 model**, for heaters that are slow to warm up, and **constant extra heat** in every model. Both are off by default.

## Version 1.1.0

Compared with 1.0.0.

You can now test a thermostat over several simulated days in minutes, compare settings side by side, and see why an algorithm did what it did. No real heating hardware is needed.

### New features

- **Fast comparisons.** Run up to six thermostats in the same simulated room, with repeats and scores for accuracy, overshoot, energy and valve movements. Each run uses the real thermostat code in its own temporary Home Assistant. Four three-day SmartPI runs took under three minutes on a mini-PC.
- **Heating Simulator page.** Set up and read comparisons from the sidebar. Use default thermostats, or copy your own and change some settings. Your thermostats are never altered. [Guide](page.md)
- **Simulated TRV.** Rooms with a radiator or underfloor heating can have a TRV with opening and closing degrees, like a Sonoff TRVZB. You can set up a Versatile Thermostat over climate on it with direct valve control. [Setup steps](usage-examples.md#versatile-thermostat-over-climate-with-direct-valve-control)
- **SmartPI debug output.** Record everything a thermostat published and logged during a fast run, then download it or query it.
- **Testing code versions.** Compare a development version of an integration with the installed one, without restarting Home Assistant.
- **Actions for agents and scripts.** Run comparisons and read the results through ha-mcp or Home Assistant's own MCP server. [Agent guide](agent-guide.md)
- **Command-line runner.** Run the same comparisons without a Home Assistant server. [Guide](simrunner.md)
- **Room profiles.** Choose from seven building types and four kinds of heating, calculated from published data. [Details and limits](room-profiles.md)
- **Radiator controls.** Set a custom [valve flow curve](configuration.md#valve_curve), and adjust the flow temperature by [weather, load or both](configuration.md#flow-temperature-compensation).

### Fixes

- **Restarts:** the room's state is saved reliably, and settings changed under Configure are no longer overwritten by old values.
- **Radiators:** heat output now follows the water flow, and pipe delay and return temperature are modelled correctly.
- **Wind and rain:** in the R2C2 models, wind now affects air leakage and rain affects the walls.
- **Stability:** every setting the forms allow now stays stable, even with long update intervals.
- **Calibration:** the R2C2 models now match the cooling time you enter.
- **Sensors:** a simulated sensor that skips a report no longer looks freshly updated, so stale sensors can be tested.

### Before you update

- **Results will differ** from earlier versions for radiator rooms, and for R2C2 rooms that use wind or rain. Repeat old tests before comparing with them.
- Install or update [through HACS](../README.md#installation), or copy the whole `heating_simulator` folder, including its subfolders. Then restart Home Assistant.

### Known limits

- Results come from a model. Confirm important findings on a real radiator.
- Thermostats that control another thermostat can be compared only if they are Versatile Thermostats that set the valve directly.
- Copied thermostats start without what they had learned. Window, motion, power, presence and central boiler features are switched off.
- The simulated TRV responds at once. Battery-saving delays and lost Zigbee messages are not simulated.
