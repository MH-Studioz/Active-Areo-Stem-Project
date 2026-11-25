# AGENTS.md — HIL Active Aerodynamics Rig (1:18 Honda Civic Type R)

Instructions for any coding agent working in this repository. **These are
physical-safety and experimental-validity constraints, not style preferences.**
Do not change the numbers below without an explicit request from the user, and
if a requested change would contradict them, say so before editing.

## 1. What this project is

A self-contained Hardware-in-the-Loop suite for a 1:18 scale Honda Civic Type R
in a small wind tunnel. An NVIDIA Jetson Nano commands an SG90 micro servo
(wing angle) through a PCA9685 PWM driver, reads aerodynamic drag from a 1 kg
load cell through an HX711 amplifier, and logs a 10 Hz CSV of the closed loop.
A vehicle-dynamics simulator supplies the speed trace (“telemetry”) so the loop
reacts to a realistic drive cycle instead of a constant fan speed.

```
config.json ──┬─> hardware_interface.py ──> PCA9685 / HX711  (real)
              │        └── mock physics-coupled backend (--mock)
              ├─> telemetry_sim.py ──> city / highway / combined speed trace
              └─> hil_controller.py ──> 10 Hz loop, dashboard, data/*.csv
                                            │
calibrate_hx711.py ── writes calibration_factor back to config.json
                                            │
analyze_results.py ──> plots/*.png (300 DPI) + t-tests
```

### Files

| File | Responsibility |
| --- | --- |
| `config.json` | Single source of truth: pinout, PWM bounds, calibration, aero constants |
| `hardware_interface.py` | PCA9685 + HX711 drivers, median filter, slew limiter, `AirspeedSource` (sim/const/csv/serial), `--mock` backend |
| `telemetry_sim.py` | Longitudinal dynamics, drive cycles, `AeroReference` |
| `hil_controller.py` | 10 Hz control loop, 5 modes, rich/plain dashboard, CSV logger |
| `calibrate_hx711.py` | Interactive tare + known-weight calibration |
| `analyze_results.py` | Cd statistics, Student's t-test, 3 poster plots |
| `data/` | Runtime CSVs (git-ignored, `.gitkeep` keeps the directory) |
| `plots/` | Generated PNGs (git-ignored, `.gitkeep` keeps the directory) |

## 2. Hardware pinout (Jetson Nano, 40-pin header)

| Signal | Jetson board pin | BCM / bus | Notes |
| --- | --- | --- | --- |
| I2C SDA | 3 | I2C bus 1 | PCA9685 SDA, 3.3 V logic |
| I2C SCL | 5 | I2C bus 1 | PCA9685 SCL |
| PCA9685 VCC | 1 (3.3 V) | — | Logic supply only |
| PCA9685 V+ | 2 or 4 (5 V) | — | Servo rail; keep the current loop short |
| PCA9685 GND | 6 / 9 / 14 / 20 | — | Must be common with Jetson GND |
| Servo signal | PCA9685 channel 0 | I2C `0x40` | SG90, 50 Hz |
| HX711 DT (data) | 29 | BCM 5 | Input |
| HX711 SCK (clock) | 31 | BCM 6 | Output |
| HX711 VCC | 1 (3.3 V) | — | 3.3 V excitation on this rig |
| HX711 GND | 30 | — | Common ground with Jetson |

* I2C address **0x40** (default, all address jumpers open).
* PWM frequency **50 Hz**, pulse width **500 µs … 2400 µs**.
* Wing mapping: **wing 0.0° → servo 90.0° (~1450 µs)**,
  **wing 30.0° → servo 135.0° (~1925 µs)**.
* Load cell: 1 kg straight-bar, HX711 gain 128, default
  `calibration_factor` **420.5 counts/g**.

## 3. Safety rules (do not weaken)

1. **Servo travel is clamped to wing 0.0°–30.0°.** Never command outside that
   envelope; the mechanical linkage binds and strips SG90 gears.
2. **Slew rate is capped at 180.0 °/s**, applied *in* `WingServo.step_toward()`
   (hardware layer), not in the control law. Do not remove or bypass it, and do
   not raise the cap without the user asking. All modes must obey it.
3. **Always park the wing at 0.0° on exit** — normal end, `Ctrl+C`, or an
   exception. `HardwareInterface.close()` does this; keep it in `finally`.
4. **Release GPIO on exit** (`GPIO.cleanup()`), which the driver wrapper does.
   Never call `GPIO.setmode()` with a different numbering scheme:
   the rig uses **BCM** with `GPIO.setwarnings(False)`.
5. **Do not run the tunnel fan with the wing unpowered or uncalibrated.** The
   load cell must be tared with the model in place and no airflow.
6. **The 10 Hz loop must never block on I/O.** Dashboard rendering, CSV flush and
   sensor reads all happen inside the 100 ms tick; keep them short. If you add
   work, measure the loop rate (`loop_hz` column) and keep it at 10.0 ± 0.5 Hz.
7. **Tunnel blockage is 8.78%** (model frontal area 0.0068 m² in a 0.0774 m²
   chamber). Do not “correct” the measured Cd by scaling area or density — the
   comparison between static and active configs is what matters, and both are
   measured in the same tunnel.
8. **Low-speed Cd is invalid.** Below 0.5 m/s the controller reports Cd = 0.0 to
   avoid dividing by ~zero. Do not remove that guard or “fill in” a value.
9. **Never hard-code credentials or absolute paths.** `config.json` is loaded
   relative to the repository root by every entry point.
10. **`--mock` must stay first-class.** Any change to the real drivers must have
    an equivalent mock path so CI and laptops without a Jetson still run.
    Mock force is derived from *actual* (slew-limited) wing angle and current
    airspeed with ±1.5 % Gaussian noise.
11. **Airspeed is the speed that matters for Cd.** With `--airspeed` other than
    `sim`, every aerodynamic quantity (Cd, baseline, power, energy) uses the
    measured tunnel airspeed, while the control law keeps following the
    simulated drive cycle. A source that stops producing samples holds its last
    value; never silently substitute the simulated trace mid-run.

## 4. Aerodynamic and vehicle constants (`config.json`)

| Key | Value | Meaning |
| --- | --- | --- |
| `scale_ratio` | 18 | 1:18 scale model |
| `vehicle_length_m` | 0.253 | 253 mm |
| `vehicle_width_m` | 0.105 | 105 mm |
| `vehicle_height_m` | 0.078 | 78 mm |
| `frontal_area_m2` | 0.0068 | Reference area used in all Cd math |
| `tunnel_cross_section_m2` | 0.0774 | 12 in × 10 in test chamber |
| `tunnel_blockage_ratio` | 0.0878 | 8.78 % blockage |
| `air_density_kg_m3` | 1.225 | Sea-level ISA |
| `gravity_m_s2` | 9.81 | g used for grams → newtons |
| `cd_wing_flat` | 0.292 | Cd with the wing flat (0°) |
| `baseline_cd_30_low` | 0.350 | Static 30° Cd at 10 m/s |
| `baseline_cd_30_high` | 0.358 | Static 30° Cd at 30 m/s |

Reference laws (in `telemetry_sim.AeroReference`):

`v` below is the tunnel airspeed: the measured value when `--airspeed` is
configured, otherwise the simulated trace. The control law always uses the
simulated vehicle speed.

```
F_d = (filtered_grams / 1000) * 9.81                     [N]
Cd  = 2 * F_d / (rho * v^2 * A)                          (0.0 if v < 0.5 m/s)
Cd30(v) = 0.350 + (v - 10)/(30 - 10) * (0.358 - 0.350)   clamped to [10, 30] m/s
P_aero  = 0.5 * rho * v^3 * A * Cd                       [W]
E_saved = Σ (P_baseline30 - P_measured) * dt             [J]
drag_reduction_pct = (F_d,baseline30 - F_d,measured)/F_d,baseline30 * 100
```

## 5. Control laws (must stay exactly as specified)

| Mode | Wing command |
| --- | --- |
| `static_0` | 0.0° always (baseline low drag) |
| `static_30` | 30.0° always (baseline high downforce) |
| `hil_city` | 30.0° if `accel < -0.4 m/s²` **or** `speed < 15.0 m/s`, else 0.0° |
| `hil_highway` | 30.0° if `accel < -1.5 m/s²`; else linear 15.0° at 15 m/s → 0.0° at 28+ m/s |
| `hil_combined` | city law during the CITY phase, highway law during the HIGHWAY phase |

Drive cycles: city 60 s (0→14 m/s, −3.2/−4.0 m/s² braking, 5 s idle stops);
highway 60 s (15→31 m/s on-ramp, 29–32 m/s cruise, bursts to 34);
combined 120 s (city then highway). Static modes replay the combined trace so
all three configurations cover the same speed range.

## 6. Logging contract

Path: `data/run_<mode>_<YYYYMMDD_HHMMSS>.csv`, one row per tick, exact header:

```
timestamp_s,mode,drive_state,speed_mps,speed_mph,accel_mps2,target_angle_deg,
actual_angle_deg,raw_grams,filtered_grams,drag_force_n,measured_cd,
baseline_cd_30,drag_reduction_pct,aero_power_w,energy_saved_j,loop_hz,
airspeed_mps,airspeed_source
```

`speed_mps` is the simulated vehicle speed (drive cycle); `airspeed_mps` is the
value used for Cd (`airspeed_source` says `sim`, `const:…`, `csv:…` or
`serial:…`).

`analyze_results.py` depends on these names. Add columns at the end; never rename
or reorder existing ones.

## 7. Working commands

```bash
python3 hil_controller.py --mode hil_city --mock          # no hardware
python3 hil_controller.py --mode static_30               # real rig
python3 hil_controller.py --mode static_30 --airspeed const:22.5
python3 hil_controller.py --mode hil_city --airspeed serial:/dev/ttyUSB0@115200
python3 hil_controller.py --mode hil_combined --mock --duration 5
python3 telemetry_sim.py --mode hil_highway --duration 10
python3 calibrate_hx711.py --mock --yes
python3 analyze_results.py --static "data/run_static_0_*.csv" \
                          --static "data/run_static_30_*.csv" \
                          --hil "data/run_hil_combined_*.csv"
```

Minimum check after any change: `python3 hil_controller.py --mode hil_combined
--mock --duration 5` must exit 0 and write a CSV with 50 data rows.

## 8. Environment

Jetson Nano Developer Kit, JetPack 4.6 (Ubuntu 18.04), Python 3.6+.
Code must stay 3.6-compatible: no `dataclasses`, no walrus operator, no
`from __future__ import annotations`, no f-string `=` specifier. Pinned
dependencies live in `requirements.txt` (`numpy` 1.19.5, `pandas` 1.1.5,
`scipy` 1.5.4, `matplotlib` 3.3.4, `rich` 10.16.2). `rich` is optional at
runtime — the plain-text dashboard is the fallback.
