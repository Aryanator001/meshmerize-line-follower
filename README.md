# meshmerize-line-follower

Firmware, wiring diagrams and track tests for our Meshmerize line-following robot, built around a Raspberry Pi Pico and TECHGEEKS ARC16 sensor array.

## Line sensor

The ARC16 measures infrared reflectance across 16 channels. The channels share one analog output, so the controller reads them one at a time.

[Official TECHGEEKS ARC16 Arduino library and documentation](https://github.com/Techgeeks-store/ARC16-Sensor-Library)

# Meshmerize Bot

A fast line-maze solver built for the **Meshmerize** event (IIT Bombay TechFest). It runs MicroPython on a Raspberry Pi Pico, reads a custom 16-sensor IR array, and uses encoder feedback to hold speed. The aim is to get as much speed as this hardware allows while still solving the maze reliably.

> **Status (7 December 2026):** hardware is built and the encoder-based speed control is working. Straight-line tuning is paused until replacement wheels arrive. Line following at speed, distance-based moves and the OLED display are still to do. See [Roadmap](#roadmap).

---

## How it works

The bot has two phases, chosen automatically at boot.

| Phase | Trigger | What happens |
| --- | --- | --- |
| **Dry run** | No `path.json` on the Pico | Explores the maze with the hand rule, removes dead-end detours, and saves the shortest path to `path.json`. |
| **Actual run** | `path.json` exists | Replays the saved path at higher speed. If the maze doesn't match the path, it falls back to the hand rule. |

**Boot flow (single power switch):**

1. Power on. The LED blinks fast for `BOOT_WINDOW_MS`.
2. If BOOTSEL is pressed during the blink, the bot enters **calibration mode**. It deletes the old path, sweeps left and right over the line, saves `cal.json` and stops. Power-cycle afterwards to start the dry run.
3. Otherwise it loads `cal.json` and starts a dry run or an actual run.
4. When the END box is sensed, the red LED lights (a rulebook requirement), the bot drives a short distance in and stops for good.

**Path simplification** uses the standard turn-sum trick. A dead-end detour `X B Y` is replaced by one equivalent turn, for example `LBR → B`, `LBS → R`, `SBL → R`.

---

## Hardware

| Part | Detail |
| --- | --- |
| Controller | Raspberry Pi Pico (standard, RP2040) |
| Battery | 11 V LiPo (3S) |
| Motors | 12 V, 600 RPM N20 gear motors with magnetic encoders (Robokits GA12-N20) |
| Motor driver | TB6612FNG |
| Line sensor | Custom ARC-16 IR array (wing shape), read through a 16:1 analog mux |
| Regulator | MP1584 buck converter, set to 5 V |
| Wheels | 30 mm diameter, tyre included |
| Chassis | Custom PVC chassis, ball caster centred on the drive axle |
| Display | 0.96" I2C OLED (in progress) |
| IDE | Thonny |

### Power

```
LiPo (+) ── switch ──┬── TB6612 VM
                     └── MP1584 IN+
MP1584 OUT+ (5 V) ───┬── Pico VSYS
                     └── ARC-16 +5V
Pico 3V3(OUT) ───────┬── TB6612 VCC
                     └── both encoders (VCC)
All grounds ── common star point
```

> **Important:** the encoders must run from **3V3, not 5 V**. Pico GPIOs are not 5 V tolerant.

### Pin map

| Function | Pico GPIO |
| --- | --- |
| ARC-16 S0, S1, S2, S3 | GP11, GP12, GP13, GP14 |
| ARC-16 E (active low) | GP15 |
| ARC-16 SIG (via 10k/20k divider) | GP28 (ADC2) |
| Red LED (via 330 Ω) | GP20 |
| TB6612 STBY | GP22 |
| Right motor (channel A): AIN1, AIN2, PWMA | GP18, GP19, GP21 |
| Left motor (channel B): BIN1, BIN2, PWMB | GP17, GP16, GP26 |
| Left encoder C1, C2 | GP2, GP3 |
| Right encoder C1, C2 | GP4, GP5 |
| OLED (I2C) | GP8, GP9 |

Free: GP0, GP1, GP6, GP7, GP10, GP27 (ADC1).

**Motor pigtail (6-pin, both motors):** `M1, GND, C1, C2, VCC, M2`. M1 and M2 go to the TB6612 outputs, VCC to 3V3, GND to common ground, C1 and C2 to the encoder pins above.

### Sensor array

- ARC-16 index **0 = rightmost, 15 = leftmost**.
- `FOLLOW_FIRST..FOLLOW_LAST` (sensors 4 to 11) form the front arc used for the PID position.
- `LINE_IS_HIGH` depends on the track surface. Check it with `test_sensors.py` whenever the track changes.
- The mux select lines are read in **Gray-code order**, so only one select pin changes per channel. That is 16 pin writes per scan instead of 64.

---

## Software

| File | Purpose |
| --- | --- |
| `main.py` | Boot flow, calibration, line following, junction scan, turns, maze logic |
| `config.py` | Every pin and every tunable number. Frozen before the competition run |
| `arc16.py` | Fast ARC-16 reader: Gray-code mux scan, calibration, normalised 0–1000 values, line position error |
| `motors.py` | TB6612FNG driver, plus encoder-based per-wheel speed control |
| `encoders.py` | Encoder counting |
| `test_*.py` | Bench and floor test scripts (below) |

### Control

- **Line following:** PID on the weighted line position (`KP`, `KD`) over the front arc.
- **Speed control:** each wheel gets its command plus a PI correction on the error between target and measured counts per second. It updates every 10 ms (faster than that and the encoder counts are too coarse) and the integral is clamped to 200 duty units. It is used inside `follow()` only. Pivots, scans and turns stay open loop. `USE_SPEED_CTL = False` restores fully open-loop behaviour.
- **Units:** speeds stay on the 0–1000 command scale. In closed-loop mode 1 unit = 0.75 mm/s, so `DRY_SPEED = 400` targets 300 mm/s and `RUN_SPEED = 600` targets 450 mm/s.
- **Junctions:** the bot creeps over each junction and records which of left, straight and right exist. A count of white sensors at or above `END_COUNT`, sustained for `END_CONFIRM` reads, means the END box.

### Test scripts

| Script | Purpose |
| --- | --- |
| `test_sensors.py` | Raw ARC-16 readings, leftmost first |
| `test_motors.py` | Each wheel must spin forward (wheels in the air) |
| `test_encoders.py` | Hand-turn counts for sign checks and the 10-turn calibration |
| `test_enc_drive.py` | Motors drive and counts must rise (wheels in the air, battery on) |
| `test_maxspeed.py` | Duty ramp with RPM and mm/s per wheel (wheels in the air) |
| `test_floor.py` | Four speeds on the floor, about 2 m of path |
| `test_speedctl.py` | Open loop vs closed loop on the floor, about 2 m of path |

---

## Measurements

### Encoders

- **391 counts per wheel revolution**, measured by turning the right wheel by hand 10 times (final count 3911). It is not taken from the datasheet.
- Encoder direction: `ENC_INVERT_L = True`, `ENC_INVERT_R = False`.
- If you switch to a full quadrature decoder, counts per revolution rise about 4×. Re-measure before using the 391 figure.

### Open-loop speed, wheels in the air

| Duty | Left (mm/s) | Right (mm/s) |
| --- | --- | --- |
| 200 | 150 | 152 |
| 400 | 323 | 324 |
| 600 | 494 | 493 |
| 800 | 659 | 634 |
| 1000 | 805 | 766 |

Roughly 0.8 mm/s per duty unit. Left and right match up to about duty 600, then the right wheel falls behind. At duty 1000 the left wheel does 512 RPM and the right 487 RPM.

### Open-loop speed, on the floor

| Duty | Left (mm/s) | Right (mm/s) |
| --- | --- | --- |
| 400 | 301 | 288 |
| 600 | 473 | 459 |
| 800 | 635 | 607 |
| 1000 | 734 | 762 |

Floor peak is about 750 mm/s. Total distance over the run was L 1231 mm and R 1238 mm, so the bot drove nearly straight. The left/right mismatch changes sign between duty 800 and 1000, which is why a fixed per-wheel offset does not work and closed-loop control is used instead.

### Closed-loop speed control

Tuned values: `SPEED_KP = 0.05`, `SPEED_KI = 1.5`. Untethered results, with no USB cable pulling on the bot:

| Target | Result |
| --- | --- |
| 375 mm/s (command 500) | Settles in about 0.7 s, about 10% overshoot |
| 600 mm/s (command 800) | Reaches target, about 12% overshoot, wheel drift at most 6 mm |

Duty peaks near 940 with no saturation (steady duty about 804 left and 820 right), so there is still headroom. Targets stay under about 650 mm/s so the controller can compensate for a draining battery and the weaker right motor.

---

## Design decisions

| Topic | Decision | Reason |
| --- | --- | --- |
| Encoder supply | Pico 3V3 | GPIOs are not 5 V tolerant |
| Closed-loop scope | `follow()` only | Keeps pivot and turn behaviour unchanged |
| Wheel mismatch | PI per wheel | The mismatch changes with speed, load and battery |
| Top-end duty | Stay under about 85% | Leaves room for the controller |
| Speed units | Keep 0–1000 command scale | No need to retune the rest of the code |
| Motor mounting | A channel inverted in software (`INVERT_RIGHT = True`) | The motors are mounted mirrored |
| Chassis | Keep the PVC chassis and notch it for the encoder boards | No time for new brackets |

---

## Rules and constraints

- A **red LED** is required and lights as soon as the END box is sensed.
- **Code is frozen** before the bot is deposited. All tunables live in `config.py`.
- A **one-minute calibration slot** is available before the run.
- After the END box is reached in the dry run, the bot must stop for good. It cannot go back to scan unvisited nodes.
- **USB cannot power the motors.** They need the LiPo and the power switch on.
- `main.py` runs on boot. Press **Ctrl+C in Thonny** before running test scripts on battery power.
- Never leave a config value blank (for example `COUNTS_PER_REV =`). That is a syntax error and the bot won't boot. Use `0` as a placeholder.
- Keep encoder wires away from motor wires, or twist them, to cut noise.

---

## Lessons learned

- **Never connect the 5 V ARC-16 SIG output straight to a Pico ADC pin.** Doing so damaged all three ADC pins (GP26, GP27, GP28) on the first Pico and it had to be replaced. Always use the 10k/20k divider.
- Test sensors with the bot on the actual track surface. `LINE_IS_HIGH` flips between surfaces.
- Measure counts per revolution yourself instead of trusting a datasheet.
- Test speed control untethered. A USB cable pulls the bot to one side and ruins the straight-line data.

---

## Roadmap

**Done**

- [x] Hardware built and soldered, custom PVC chassis
- [x] ARC-16 reading, calibration and PID line following
- [x] Dry run with hand rule, path simplification and replay
- [x] Encoders fitted, direction and counts per revolution measured
- [x] Open-loop speed characterised in the air and on the floor
- [x] Encoder PI speed control tuned and logged untethered

**In progress**

- [ ] Straight-line veer: one wheel wobbles and the tyre diameters are unmeasured. Spare wheels are due next, then re-test
- [ ] 0.96" I2C OLED for the bot name and key readings (GP8, GP9)

**Next**

- [ ] Follow a line with `FOLLOW_ONLY = True` at `DRY_SPEED`, then retune `KP` and `KD` (they were tuned with open-loop motors)
- [ ] Replace timed moves with encoder distance moves: `AXLE_MS`, `END_PUSH_MS`, `BLIND_90_MS`, `BLIND_180_MS`
- [ ] Raise `RUN_SPEED` in steps (600, 700, 800) on a practice track
- [ ] Battery voltage reading on GP27 through a divider, with an LED low-battery warning (idea, not decided)
- [ ] Freeze the code and check battery voltage before the competition run

---

## Getting started

1. Flash MicroPython onto the Pico.
2. Copy the `.py` files to the Pico with Thonny.
3. Bench-test with the wheels in the air, in this order: `test_sensors.py`, `test_motors.py`, `test_encoders.py`, `test_enc_drive.py`.
4. Place the bot on the track. Press **BOOTSEL** during the boot blink to calibrate, then power-cycle.
5. Run once for the dry run. Run again for the actual run.
6. To retune the line follower, set `FOLLOW_ONLY = True` in `config.py`. To explore a new maze, delete `path.json`.

---

## Author

Aryan, third-year Electronics and Communication Engineering student.
