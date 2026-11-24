# gnss-sim: simulated GNSS receiver

Generates UBX-NAV-PVT messages (25 Hz) from scripted driving scenarios, so the
tracker can be tested and demonstrated without a GNSS signal. The motion is
integrated with a 0.1 ms step, so the true results (0-100 km/h, 1/4 mile,
road grade) are known and can be compared with what the system reports.

Two modes:

| Mode | What runs | Use |
|---|---|---|
| `sil` | The unchanged `src/main.cpp`, compiled for the PC with simulated Arduino, BLE and FreeRTOS. The harness plays the phone: connects, sends commands and records every BLE notification. | Automated tests, exact numbers, fault injection |
| `bench` | The real tracker. The PC streams the scenario into GPIO44 instead of the GNSS module; the phone app shows the run as usual. | Indoor demos, hardware check |

## Requirements

- Python 3.10 or newer.
- `sil`: a C++17 compiler for the PC. On Windows:
  `winget install BrechtSanders.WinLibs.POSIX.UCRT` (MinGW-w64 GCC), then open a
  new terminal. Another compiler can be chosen with the `CXX` environment variable.
- `bench`: `python -m pip install pyserial` and a 3.3 V USB-UART adapter
  (an ESP8266 board works, see below).

## Scenarios

```
python gnss_sim.py list
```

Each scenario has an expected outcome: `goal`, `stop`, `timeout` (run saved
with that end reason), `cancelled` (run started and was discarded) or `no-run`
(the device never started timing). They cover normal runs (speed and distance
goals, 1 ft rollout, noise, road grade, slow creep before launch), operator
actions (STOP, RESET, ARM while moving, goal change while armed, malformed
commands) and receiver faults (1 s and 2.5 s gaps, fix loss, bad checksum,
bad payload length, duplicate epochs, a speed spike, GPS week rollover).

### Adding a scenario

Add one entry to `SCENARIOS` in `scenarios.py`, then run it with
`python gnss_sim.py sil <name>`. The NAV-PVT messages are generated from the
steps; nothing is written by hand.

```python
Scenario("0-60", "Launch to 60 km/h.", _launch(), expect="goal", goal="speed:60"),
Scenario("uphill-gap", "Uphill road with a 1 s receiver gap.",
         [Hold(2), Command("ARM"), Hold(1.5), Accelerate(60), Gap(1.0),
          Accelerate(120), Brake(0), Hold(2)],
         expect="goal", grade_percent=2.0),
```

Scenario fields:

| Field | Meaning |
|---|---|
| `name`, `description` | Name used on the command line and output files; one-line description. |
| `steps` | What happens, in order (see below). `_launch()` is the usual run: stand 2 s, ARM, stand 1.5 s, accelerate to 130 km/h (`end_kmh=`), brake, stand. |
| `expect` | What the device must do: `goal`, `stop`, `timeout` (run saved with that end reason), `cancelled` (run started and was discarded) or `no-run` (timing never started). |
| `goal` | `speed:<km/h>` or `distance:<m>`, e.g. `speed:100`, `distance:402.336`. Sent as the app's goal command before the scenario starts. The vehicle must actually reach it: for 200 km/h use `_launch(end_kmh=220)`, otherwise the run ends by timeout. |
| `rollout` | `True` turns on the 1 ft rollout. |
| `grade_percent` | Road grade; positive is uphill. Sets the reported down velocity. |
| `speed_noise_ms` | Standard deviation of the noise added to the reported speed, m/s. |
| `start_itow_ms` | GPS time of week at the start; set near 604 800 000 to test the week rollover. |
| `expect_goal` | Goal the device must report at the end, e.g. `speed:60`; checked when set. |

Steps:

| Step | Effect |
|---|---|
| `Hold(s)` | Keep the current speed for `s` seconds (stand still when stopped). |
| `Accelerate(km_h, accel=None)` | Accelerate to `km_h`; without `accel` a car-like profile (0-100 km/h in about 5 s), otherwise a constant m/s². |
| `Brake(km_h=0, decel=7)` | Slow down to `km_h` at `decel` m/s². |
| `Command(text)` | A command written by the app, e.g. `ARM`, `STOP`, `RESET`, `GOAL:SPEED:60`. In bench mode the operator is asked to do it in the app. |
| `Gap(s)` | The receiver sends nothing for `s` seconds. |
| `FixLoss(s)` | The receiver reports no fix for `s` seconds. |
| `BadChecksum(n)` | The next `n` frames have a wrong checksum. |
| `BadLength()` | The next frame has an 84-byte payload. |
| `Duplicate()` | The next epoch is sent twice with the same iTOW. |
| `Spike(km_h)` | The next epoch reports `km_h` more than the true speed. |

The fault steps take no time; they change the frames sent during the
following motion steps.

## Software in the loop

```
python gnss_sim.py sil                 # all scenarios
python gnss_sim.py sil 0-100 gap-2.5s  # selected ones
```

The firmware is rebuilt automatically when `src/main.cpp` changes. For each
scenario the report shows the state changes, firmware log lines, the run
summary, the true results and PASS/FAIL against the expected outcome. Files in
`out/` (or `--out <dir>`):

- `<name>.ble.jsonl` - every notification the phone would receive, with time;
- `<name>.truth.json` - scenario settings and the true results, named like the
  app's `RunMetrics`;
- `<name>.log` - firmware `Serial` output;
- `<name>.timeline.txt` - the harness input (receiver bytes and commands).

The app tests can replay `.ble.jsonl` through the app's analysis and compare
the results with `.truth.json`.

Not simulated: the BLE radio and pairing (the harness reports a successful
authenticated connection), UART byte timing and the ESP32 clock drift.
`loop()` runs once per simulated millisecond.

## Bench test with a real tracker

Wiring (the GNSS module must be disconnected from GPIO44):

| PC side | Tracker (ESP32-S3) |
|---|---|
| Adapter TX | GPIO44 (RX) |
| GND | GND |

Using an ESP8266 board (NodeMCU, Wemos D1 mini) as the adapter: connect its
`RST` pin to `GND`. The ESP8266 stays in reset, its pins float, and the board's
USB-UART chip passes the PC data straight to the pin labelled `RX`. Connect
that `RX` pin to the tracker's GPIO44 and the grounds together (RX to RX is
correct here, not a crossover). Both boards can be powered from their own USB
ports. If the app keeps showing 0 satellites, no frame is arriving: check this
wiring first.

```
python gnss_sim.py ports
python gnss_sim.py bench 0-100 --port COM5
```

The tool streams a standstill with a 3D fix, then asks the operator to connect
the app, set the goal and tap ARM; each step continues after Enter. When the
scenario ends it prints the true results to compare with the app, and Enter
replays the scenario. Commands the app cannot send (malformed ones) are
skipped in this mode.
