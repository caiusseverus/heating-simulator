# Copying a real room

Creates a simulated room that warms and cools like yours, from its history in Home Assistant. It works for rooms with an electric heater. The result is similar, not exact: use it to compare thermostats, not to predict temperatures to a tenth of a degree.

## What you need

- A room temperature sensor and an outdoor temperature sensor.
- The heater, as one of these:

| Heater entity | Power (W) | Notes |
|---|---|---|
| Power sensor of a metering plug | Optional | Best, because it shows what the heater really used |
| Energy sensor | Needed | Good if a meter measures it. Some thermostats only calculate it. |
| Switch | Needed | Does not show when the heater's own thermostat turns it off |

- At least 36 hours of history, and preferably three to seven days, in which:
  - this heater was the only heating, on a fixed setting
  - it was sometimes on for a long time, and sometimes off for several hours
  - windows stayed closed and the sun did little.

Home Assistant keeps detailed history for 10 days by default. For older periods, hourly statistics are used, and the result is never better than rough. A switch has no statistics.

## How to use it

1. Open **Settings → Devices & Services → Add Integration → Heating Simulator**.
2. Choose **Copy a real room with an electric heater**.
3. Fill in the form. The fit takes some seconds.
4. Read the verdict and create the room.

The new room is an ordinary simulated room. You can change it under **Configure**, and choose it in [comparisons](page.md). Agents and scripts can use the action `heating_simulator.fit_room`, which creates nothing.

Your history is only read. Nothing is sent anywhere.

## The verdict

| Verdict | Meaning |
|---|---|
| Good | The room explains the history and there is no sign of a problem |
| Rough | Usable for comparing thermostats, but something is uncertain. The reasons are listed. |
| Not usable | No room is created. The reasons are listed. |

You may be offered a **lighter** or **heavier** room as well. It explains the history equally well but responds faster or slower. Test in each of them.

Four figures describe a room:

- **Rise in 1 h at full power**, from a steady temperature
- **Drop 3 h after switching off**, from 20 °C, at the average outdoor temperature of the period
- **Power to hold 20 °C** at that outdoor temperature
- **Heater delay**, the time constant of the heater warming up

## How it works

The room is the simulator's `r2c2` model, with a heater that may be slow to warm up. The fit finds the air and wall masses, the link between them, the heat losses, the heater delay and a constant amount of extra heat.

- The simulated temperature is read at the moments the real sensor reported, so a sensor that reports only changes does not make the room look slow.
- Errors that build up over more than about five hours are ignored. They come from sun, people and neighbouring rooms, not from the heater.
- Hours in which the room warms clearly with the heater off are left out.
- The room is checked on each half of the period using a fit to the other half.

## How well it works

Tested on synthetic rooms with neighbours, sun and people that the fit was not told about. The same thermostat then ran in the original and the copy, in different weather.

| Check, 64 rooms with six days of history | Middle 80% of rooms |
|---|---|
| Rise in 1 h, copy against original | 0.99 to 1.05 |
| Drop in 3 h | 0.98 to 1.10 |
| Heating energy, on/off thermostat | 0.93 to 1.14 |
| Warm-up time, on/off thermostat | 0.92 to 1.07 |
| Warm-up time, simple proportional thermostat | 0.90 to 1.46 |

The last row is wide because that thermostat stops just short of its target, so a small difference changes when it arrives.

Versatile Thermostat 13.0.0 with SmartPI 1.2.0 was also run for three days in one original room and its copy, in colder weather than the recording:

| Thermostat | Room | Mean error (°C) | In band | Overshoot (°C) | Energy (kWh) | Switch changes |
|---|---|---|---|---|---|---|
| SmartPI | Original | 0.224 | 90.8% | 0.084 | 25.8 | 1007 |
| SmartPI | Copy | 0.215 | 91.2% | 0.083 | 26.2 | 1009 |
| TPI | Original | 0.415 | 74.2% | 0.000 | 25.2 | 1062 |
| TPI | Copy | 0.416 | 72.5% | 0.000 | 25.6 | 1063 |

Records with something wrong, 12 rooms each:

| Problem | Not usable | Rough | Good |
|---|---|---|---|
| Heater never really on | 12 | 0 | 0 |
| Plug offline for 2 of 7 days | 12 | 0 | 0 |
| Heater on a 40% setting for 3 of 7 days | 12 | 0 | 0 |
| Heater's own thermostat off half the time | 7 | 5 | 0 |
| Hidden 1 kW radiator every morning | 3 | 8 | 1 |
| Hidden 1 kW radiator on 3 afternoons | 0 | 11 | 1 |
| Heater power entered 3 times too high | 0 | 2 | 10 |
| Heater power entered 3 times too low | 0 | 1 | 11 |

`tests/test_room_fit.py` repeats a selection of these checks.

## Limits

- **A wrong heater power cannot be detected**, unless the result is a very unusual room. The copy still warms and cools correctly with that power, but its watts and heat loss are wrong by the same factor.
- **Heat loss is less certain than warm-up and cooling.** A room that loses more heat but has a warm neighbour looks the same.
- **Hidden heating is usually noticed, but not always.** With another heater in the room, the copy typically warmed about 12% too slowly, and sometimes much more.
- Sun, people and neighbouring rooms become one constant amount of extra heat. Add variation under **Configure**.
- Radiators are not supported yet.
