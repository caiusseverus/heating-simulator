# Heating Simulator page

The page compares thermostats in the same simulated room, much faster than real time. It appears in the sidebar for administrators once a simulated room has been added.

1. Choose a building and heating type, or copy one of your simulated rooms.
2. Set the outdoor temperature and the daily target schedule.
3. Add up to six thermostats: default settings, or a copy of one you already use. Add the same one twice to compare settings, and write the differences under **Change settings**.
4. Choose the length and press **Start comparison**. You can leave the page while it runs.

The first comparison may install the `time-machine` package, which needs an internet connection.

## Copying a thermostat

The page reads the thermostat's settings and swaps its entities for simulated ones. Open **Entities** to check or change what each one stands for. Your own thermostat is never changed, and what it has learned is not copied.

For Versatile Thermostat, the central configuration and plugins such as SmartPI are copied too. Window, motion, power, presence and central boiler features are switched off, because the simulation has nothing to drive them.

Only thermostats set up through the user interface can be copied. Thermostats that control another thermostat (`over_climate`) cannot.

To change a setting of a central configuration or plugin, indent it under the integration's name:

```yaml
vtherm_smartpi:
  some_setting: 1
```

## Reading the results

- Scores leave out the learning days.
- With repeats, the lowest and highest result are shown under each average. If two ranges overlap, the difference may be chance.
- The charts show the first repeat.

## Load on your computer

Each run is a separate low-priority process using about 250 MB of memory. Start with one or two at once on a small computer. The last 30 results are kept in `.storage/heating_simulator_runs`.
