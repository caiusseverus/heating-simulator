# Heating Simulator page

The page compares thermostats in the same simulated room, much faster than real time. It appears in the sidebar for administrators once a simulated room has been added. An agent can run the same comparisons with [Home Assistant actions](agent-guide.md), and they appear here too.

1. Choose a building and heating type, or copy one of your simulated rooms. The outdoor temperature always comes from step 2, not from sensors linked to the copied room.
2. Set the outdoor temperature and the daily target schedule.
3. Add up to six thermostats: default settings, or a copy of one you already use. Add the same one twice to compare settings, and write the differences under **Change settings**.
4. Choose the length and press **Start comparison**. You can leave the page while it runs.

The first comparison may install the `time-machine` package, which needs an internet connection.

## Copying a thermostat

The page reads the thermostat's settings and swaps its entities for simulated ones. Open **Entities** to check or change what each one stands for. Your own thermostat is never changed, and what it has learned is not copied.

For Versatile Thermostat, the central configuration and plugins such as SmartPI are copied too. Window, motion, power, presence and central boiler features are switched off, because the simulation has nothing to drive them.

Only thermostats set up through the user interface can be copied. A Versatile Thermostat that controls a TRV (`over_climate`) can be copied if it sets the valve directly, with opening and closing degrees. It then gets a simulated TRV, described in [the runner's guide](simrunner.md#simulated-trv). You can also [set one up from scratch](usage-examples.md#versatile-thermostat-over-climate-with-direct-valve-control) on a simulated TRV and copy that. Others that control another thermostat cannot, because the other thermostat's own control is not known.

## Testing SmartPI settings

You do not need to set up a thermostat first. Add **Versatile Thermostat, SmartPI defaults** once unchanged, then again with your settings under **Change settings**:

```yaml
smart_pi_deadband: 0.1
smart_pi_use_ff3: false
cycle_min: 10
```

A setting is changed wherever it is stored. To change it only in SmartPI's own settings, indent it under `vtherm_smartpi:`.

## Reading the results

- Scores leave out the learning days. Energy and valve changes are totals for the remaining days.
- With repeats, the lowest and highest result are shown under each average. If two ranges overlap, the difference may be chance.
- The charts show the first repeat.

## Debug output

Tick **Record debug output** before starting, then use **Download debug output** in the result. The file contains every state the thermostats published, their debug logs, the samples and the scenario. SmartPI's debug option is turned on for you. The [runner guide](simrunner.md#debug-output) describes the files and how to load them.

The scenario includes the settings of any thermostat you copied. Check it before sharing the file.

## Load on your computer

Each run is a separate low-priority process using about 250 MB of memory. Start with one or two at once on a small computer. The last 30 results are kept in `.storage/heating_simulator_runs`.
