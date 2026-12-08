# ME 696 — Arduino Experimental Controller

## Firmware verified against uploaded source

- **Sketch:** `ME696_Experiment_Controller_v2/ME696_Experiment_Controller_v2.ino`
- **Target:** Arduino Uno R3 (ATmega328P, 16 MHz)
- **Serial Monitor:** **115200 baud**, **Newline** line ending
- **Signal pins:** D9 = X, D10 = Y, D11 = INJORA rotor
- **Source of truth:** `ME696_Experiment_Controller_v2(2).ino`, uploaded Dec. 6, 2026. This README describes the code; it is not evidence of independent hardware testing.

The controller drives a two-axis printed positioning stage and a continuous-rotation servo carrying a guarded N52 magnet underneath a stationary transparent sample surface. It uses Timer2 for approximately 50 Hz positional-servo pulses (X/Y), and Timer1 for approximately 330 Hz rotor control; it does not use `Servo.h`.

## Quick start

1. Verify proper external motor power, shared Arduino/supply ground, secured magnet holder and guard, and an accessible **physical motor-power disconnect**.
2. Open `ME696_Experiment_Controller_v2.ino` in Arduino IDE and select Arduino Uno and its port.
3. Upload, open Serial Monitor at **115200 baud / Newline**.
4. Send **one command per line**. Typical test:

```text
STATUS
ARM
CALIBRATE
```

**Do not paste a long multi-command script expecting delays.** The uploaded v2 firmware reads commands directly and returns `BUSY` during a running procedure; it has **no command queue** and **no `DELAY` command**.

## Command reference

| Command | Requires `ARM`? | Actual behavior in uploaded v2 sketch |
|---|---|---|
| `HELP` | No | Prints command help and limit warnings. |
| `STATUS` | No | Reports armed state, active mode, commanded X/Y/rotor pulses. The values are not sensor measurements. |
| `ARM` | No | Enables experiment commands when idle. |
| `STOP` | No | Cancels the active program, sets rotor to neutral 1500 µs, disarms; X/Y keep their last commanded position. **Not** a physical power cutoff. |
| `ABORT` | No | Alias for `STOP`. |
| `RESET` | No | Cancels program, sets rotor neutral, disarms, and ramps X/Y to 1500/1500 µs over approximately 1.8 s. Prints manual **N-up (0°)** orientation instructions; does not orient rotor automatically. |
| `X 1500` | Yes | Ramps X to requested pulse (allowed 1300–1800 µs) over about 1.8 s. |
| `Y 1500` | Yes | Ramps Y to requested pulse (allowed 1300–1800 µs) over about 1.8 s. |
| `SPIN 1700` | Yes | Sets continuous rotor command (allowed 1300–1700 µs) until changed or stopped. |
| `SPIN 1500` | No | Sets rotor neutral without disarming. |
| `SINE` | Yes | **Trial** X/Y preset 1475/1500 µs, printed *manual* N-pole target 90°. |
| `COSINE` | Yes | **Trial** X/Y preset 1525/1500 µs, manual N-pole target 0°. |
| `C` | Yes | **Trial** X/Y preset 1450/1500 µs, manual N-pole target 180°. |
| `V` | Yes | **Trial** X/Y preset 1550/1500 µs, manual N-pole target 270°. |
| `ROLL` | Yes | Holds X/Y at their current positions and runs rotor 1700 µs for 5 s, immediately changes to 1300 µs for 5 s, then stops at 1500 µs. Return travel is **not guaranteed**. |
| `CALIBRATE` | Yes | Tests X/Y center and endpoints, then rotor forward 5 s, neutral 0.5 s, reverse 5 s. See below. |
| `CALLIBRATE` | Yes | Supported misspelling alias for `CALIBRATE`. |
| `SCAN` | Yes | 3×3 X/Y grid at 1300, 1500, 1800 µs, stopping for a 3 s observation interval after the approximately 1.8 s ramp at each site; rotor neutral. Returns to center. |
| `EXPERIMENTC` | Yes | Alias for `SCAN`. |

**Not implemented in this source:** `DELAY`, `RUN20`, `WIND20`, automatic N-pole angular homing, physical position feedback, and an emergency power disconnect.

## Current numeric configuration (actual source constants)

| Parameter | Source value |
|---|---|
| X/Y center | 1500 µs each |
| X/Y manual and calibration bounds | 1300–1800 µs |
| INJORA neutral | 1500 µs |
| **INJORA forward (`ROT_FWD`)** | **1700 µs** |
| **INJORA reverse (`ROT_REV`)** | **1300 µs** |
| INJORA allowed range | 1300–1700 µs |
| X/Y ramp time | 1800 ms |
| Calibration settle time per X/Y step | 1200 ms |
| Calibration rotor interval | 5000 ms each direction |
| Calibration reverse neutral pause | 500 ms |
| ROLL duration | 5 s + 5 s, **no intermediate neutral pause** |
| SCAN observation interval | 3000 ms/site |

### `CALIBRATE` sequence

The servo travel commands are **software pulse limits**, not mechanically validated safe end stops. Watch for interference and have the physical cutoff ready.

1. X=1500, Y=1500 µs.
2. X=1300, Y=1500 µs.
3. X=1800, Y=1500 µs.
4. X=1500, Y=1500 µs.
5. X=1500, Y=1300 µs.
6. X=1500, Y=1800 µs.
7. X=1500, Y=1500 µs.
8. Rotor **1700 µs**, 5 seconds.
9. Rotor **1500 µs**, 0.5 seconds.
10. Rotor **1300 µs**, 5 seconds.
11. Rotor **1500 µs**, ends program.

### `SCAN` experiment (Experiment C)

The nine sites are visited row by row:

| Site | X command (µs) | Y command (µs) |
|---:|---:|---:|
| 1 | 1300 | 1300 |
| 2 | 1500 | 1300 |
| 3 | 1800 | 1300 |
| 4 | 1300 | 1500 |
| 5 | 1500 | 1500 |
| 6 | 1800 | 1500 |
| 7 | 1300 | 1800 |
| 8 | 1500 | 1800 |
| 9 | 1800 | 1800 |

The sketch prints the site number and commanded pulse values. Record **measured** strip shape, translation, sample-to-magnet gap, video timestamp, and trial conditions separately. The servo commands alone are **not** X/Y distances in millimeters.

### Manual magnet orientation convention

From one consistent side view in the magnet's rotation plane:

- **0°:** N up / S down (`RESET`, `COSINE` trial)
- **90°:** N right / S left (`SINE` trial)
- **180°:** N down / S up (`C` trial)
- **270°:** N left / S right (`V` trial)

Because INJORA is continuous-rotation with no angle sensor, these are **manual reference directions**, not achieved servo angles. **Disconnect motor power before physically positioning the magnet.** Shape presets are unvalidated starting trials, not guaranteed reproduction of the reference paper's shapes.

## Demonstration procedures

- **Calibration:** `ARM`, then `CALIBRATE`. Monitor movement and clearance.
- **Curling trials:** `RESET`, disconnect motor power to adjust the N/S marker safely, restore power, `ARM`, then `SINE`, `COSINE`, `C`, or `V`. Document actual response rather than inferring shape from command name. Note that a shape preset moves XY; it does not physically reorient the rotor.
- **Rolling:** Position XY as intended, then `ARM` / `ROLL`. Record net displacement and whether full rotations versus sliding/rocking occur.
- **Position scan:** `ARM` / `SCAN`. Use a stationary camera and reference ruler for reproducible observations.

## Evidence and limitations

- Example videos: `../03_Demonstration_Videos/01_System_Calibration.mp4`, `02_Magnetic_Strip_Curling.MOV`, `03_Magnetic_Strip_Rolling.MOV` (check filenames against actual contents).
- X/Y actual travel was approximately reported as ±12.7 mm from center; the controller does not measure or enforce that distance.
- Magnetic working distance and enclosed magnet face offset should be measured/recorded separately.
- Commands and serial output do not validate correct motor movement, magnet orientation, strip geometry, or actual field strength.
- The original software sets rotor neutral even while motor power remains available. Maintain the physical cutoff and magnet guard.

See [`PINOUT.md`](PINOUT.md) for the electrical wiring and power precautions.
