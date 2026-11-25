# HIL Active Aerodynamics — 1:18 Honda Civic Type R

Hardware-in-the-loop active-aero test bench for an NVIDIA Jetson Nano. A 10 Hz
controller drives a wing on an SG90 servo (PCA9685) and measures drag on a 1 kg
load cell (HX711) inside a 12 in × 10 in wind-tunnel test section. A vehicle
dynamics simulator supplies city / highway drive cycles, and the whole suite
runs on any laptop with `--mock` — no Jetson, no sensors.

```
speed trace ──> control law ──> slew-limited servo ──> wing angle
      ▲                                                     │
      └──── CSV (10 Hz) ◄── Cd / power / energy ◄── HX711 ◄──┘
```

## Hardware

| Item | Detail |
| --- | --- |
| Jetson Nano Developer Kit | JetPack 4.6, Ubuntu 18.04, Python 3.6 |
| PCA9685 16-ch PWM driver | I2C bus 1, address `0x40`, 50 Hz |
| Tower Pro SG90 | PCA9685 channel 0, 500–2400 µs |
| HX711 + 1 kg load cell | DT = BCM 5 (pin 29), SCK = BCM 6 (pin 31) |
| Model | 1:18 Civic Type R, 0.253 × 0.105 × 0.078 m, A = 0.0068 m² |
| Test section | 0.0774 m² (12 in × 10 in), 8.78 % blockage |

Full pinout, constants and safety rules: **[AGENTS.md](AGENTS.md)**.

## 1. Jetson Nano setup (JetPack 4.6)

```bash
# 1) System packages used by GPIO / I2C and matplotlib
sudo apt-get update
sudo apt-get install -y python3-dev python3-pip python3-setuptools \
                        python3-numpy python3-smbus i2c-tools libopenblas-dev

# 2) I2C + GPIO permissions (log out / back in afterwards)
sudo usermod -aG i2c $USER
sudo usermod -aG gpio $USER

# 3) Make sure I2C bus 1 is enabled (JetPack 4.6 usually enables it already)
sudo /opt/nvidia/jetson-io/jetson-io.py      # Optional: enable I2C on pins 3/5
ls -l /dev/i2c-1                             # must exist
sudo i2cdetect -y -r 1                       # PCA9685 responds at 0x40

# 4) Python dependencies (3.6-compatible pins)
cd ~/hil-active-aero
python3 -m venv venv --system-site-packages
source venv/bin/activate
pip install --upgrade "pip<22" "setuptools<60" wheel
pip install -r requirements.txt
# If Jetson.GPIO fails to build from pip:
sudo apt-get install -y python3-jetson-gpio
```

`--system-site-packages` lets the venv see the apt-installed `Jetson.GPIO`
and `smbus`. Verify:

```bash
python3 -c "import Jetson.GPIO as G; print(G.VERSION)"   # 2.x
python3 -c "import smbus2; print('smbus2 ok')"
```

### Wiring summary

```
Jetson pin 3  (SDA) ── PCA9685 SDA        Jetson pin 29 ── HX711 DT
Jetson pin 5  (SCL) ── PCA9685 SCL        Jetson pin 31 ── HX711 SCK
Jetson pin 1  (3V3) ── PCA9685 VCC        Jetson pin 1  ── HX711 VCC
Jetson pin 6  (GND) ── PCA9685 GND        Jetson pin 30 ── HX711 GND
Jetson pin 2  (5V)  ── PCA9685 V+  ── SG90 +
PCA9685 ch0 signal  ── SG90 signal        all grounds common
```

Power the servo rail from the 5 V pins (or a separate 5 V supply with a common
ground). Do **not** power the SG90 from the 3.3 V rail.

## 2. Calibrate the load cell

Remove the model, then:

```bash
python3 calibrate_hx711.py
```

1. Press Enter to tare (25 samples, unloaded).
2. Put a known mass (default 100 g) on the cell.
3. The tool computes `factor = (mean_raw − tare) / grams`, verifies the reading
   and writes `calibration_factor` + `tare_offset` to `config.json`
   (previous file kept as `config.json.bak`).

Dry run without hardware: `python3 calibrate_hx711.py --mock --yes`.
Manual override: `python3 calibrate_hx711.py --factor 420.5`.

## 3. Run the controller

```bash
# Mock (any PC / CI, no sensors)
python3 hil_controller.py --mode hil_city --mock
python3 hil_controller.py --mode hil_highway --mock
python3 hil_controller.py --mode hil_combined --mock
python3 hil_controller.py --mode static_0 --mock
python3 hil_controller.py --mode static_30 --mock

# Real rig
python3 hil_controller.py --mode static_0
python3 hil_controller.py --mode static_30
python3 hil_controller.py --mode hil_city
python3 hil_controller.py --mode hil_highway
python3 hil_controller.py --mode hil_combined

# Short automated check / custom paths
python3 hil_controller.py --mode hil_combined --mock --duration 5
python3 hil_controller.py --mode hil_city --mock --duration 20 --no-dashboard
python3 hil_controller.py --mode hil_city --config ./config.json --data-dir ./data
```

| Mode | Duration | Wing behaviour |
| --- | --- | --- |
| `static_0` | continuous | locked 0° — low-drag baseline |
| `static_30` | continuous | locked 30° — high-downforce baseline |
| `hil_city` | 60 s cycle | 30° when braking (< −0.4 m/s²) or below 15 m/s |
| `hil_highway` | 60 s cycle | 15° at 15 m/s → 0° at 28+ m/s; 30° on hard braking |
| `hil_combined` | 120 s cycle | city law, then highway law after the on-ramp |

The dashboard shows mode, elapsed time, measured loop rate, speed (m/s and mph),
drive state, target vs actual wing angle, filtered force (g and N), live Cd and
cumulative energy saved. It uses `rich.live`; without `rich` (or without a TTY)
it prints plain-text status lines once per simulated second.

Every tick is written to `data/run_<mode>_<YYYYMMDD_HHMMSS>.csv` with columns:

```
timestamp_s,mode,drive_state,speed_mps,speed_mph,accel_mps2,target_angle_deg,
actual_angle_deg,raw_grams,filtered_grams,drag_force_n,measured_cd,
baseline_cd_30,drag_reduction_pct,aero_power_w,energy_saved_j,loop_hz,
airspeed_mps,airspeed_source
```

`speed_mps` is the simulated vehicle speed that drives the control law;
`airspeed_mps` is the speed used for Cd (`airspeed_source` is `sim` unless you
pass `--airspeed`).

`Ctrl+C` is handled gracefully: the wing slews back to 0°, GPIO is released, the
CSV is closed and a summary (mean Cd, mean drag reduction vs static 30°, total
energy saved) is printed. A hardware fault mid-run does the same and exits 1.

### Measured tunnel airspeed (optional)

By default Cd is computed from the *simulated* speed trace. For real tunnel
work, feed it the actual airspeed — the control law still follows the drive
cycle, but every aerodynamic number uses the measured value:

```bash
# steady fan setting (quickest sanity check)
python3 hil_controller.py --mode static_30 --airspeed const:22.5

# replay a timestamped log (timestamp_s + speed_mps or airspeed_mps)
python3 hil_controller.py --mode hil_city --airspeed csv:airspeed.csv

# live pitot on a microcontroller: one ASCII float per line, e.g. "22.47"
python3 hil_controller.py --mode hil_city --airspeed serial:/dev/ttyUSB0@115200
```

The mock backend uses the same airspeed, so `--mock --airspeed const:25` gives a
physically consistent force at 25 m/s while the car sits still. Serial mode needs
`pyserial` (`pip install pyserial==3.5`) and reads non-blocking, holding the last
sample if the link stalls.

## 4. Test the simulator alone

```bash
python3 telemetry_sim.py --mode hil_city --duration 10
python3 telemetry_sim.py --mode hil_highway --duration 10
python3 telemetry_sim.py --mode hil_combined --duration 10
```

## 5. Analyse the results

Collect baseline runs first (same tunnel setup, same fan setting):

```bash
python3 hil_controller.py --mode static_0  --duration 60
python3 hil_controller.py --mode static_30 --duration 60
python3 hil_controller.py --mode hil_combined --mock --duration 60

python3 analyze_results.py \
  --static data/run_static_0_20261117_120000.csv \
  --static data/run_static_30_20261117_120200.csv \
  --hil    data/run_hil_combined_20261117_120400.csv \
  --bin-width 4 --min-bin-samples 5
```

The script prints mean/σ for Cd and drag force per condition, a two-sample
Student's t-test of static 30° vs dynamic HIL (t and p, for Cd and Fd), and
writes three 300 DPI plots to `plots/`:

| File | Content |
| --- | --- |
| `cd_vs_speed.png` | Cd vs speed with error bars (static 0°, static 30°, HIL) |
| `hil_telemetry_timeline.png` | dual-axis speed and target/actual wing angle |
| `energy_savings.png` | cumulative aerodynamic energy, static 30° vs HIL |

### Repeat protocol (read before quoting a p-value)

The t-test unit is **one mean per run per speed bin**, never a raw 10 Hz tick.
Consecutive ticks are strongly autocorrelated, so counting them as independent
samples inflates n and drives p-values to ~0 whatever the physics. The analyser
builds the cells itself (`--bin-width`, `--min-bin-samples`) and compares only
speed bins present in both conditions, but you must produce real repeats:

1. Fix and record the tunnel setting (fan RPM/voltage, ambient temperature).
2. Tare with the model in place and the fan **off**; note the tare time.
3. Run **≥3 repeats per configuration** (`static_0`, `static_30`, `hil_*`) in
   randomized order, same duration and drive cycle. Re-seat the model between
   repeats so mounting error lands in the variance.
4. Feed every run to the analyser (several files per flag, or repeat the flag):
   ```bash
   python3 analyze_results.py \
     --static data/run_static_0_*.csv data/run_static_30_*.csv \
     --hil    data/run_hil_*.csv
   ```
5. Report per-run means and SD next to the test. With fewer than 3 runs per
   condition the tool prints a *preliminary* note — do not publish those
   p-values.
6. `p < 0.05` on shared 4 m/s bins means the wing changed Cd beyond run-to-run
   scatter. If the two conditions cover different speeds, the shared-bin filter
   quietly drops the unpaired range — widen `--bin-width` or add runs at the
   missing speeds rather than comparing across speeds.

## 6. Physics reference

```
F_d      = (filtered_grams / 1000) · 9.81                          [N]
Cd       = 2·F_d / (ρ·v²·A)           → 0.0 when v < 0.5 m/s
Cd30(v)  = 0.350 + (v − 10)/20 · 0.008, clamped to [10, 30] m/s
P_aero   = ½·ρ·v³·A·Cd                                             [W]
E_saved  = Σ (P_baseline30 − P_measured)·Δt                        [J]
```

ρ = 1.225 kg/m³, A = 0.0068 m², g = 9.81 m/s².

## 7. Troubleshooting

| Symptom | Cause / fix |
| --- | --- |
| `ModuleNotFoundError: Jetson.GPIO` | Install `python3-jetson-gpio` (apt) and use a venv with `--system-site-packages`. Still use `--mock` to develop. |
| `PermissionError: /dev/i2c-1` | `sudo usermod -aG i2c $USER`, then log out and back in. Check `ls -l /dev/i2c-1`. |
| `i2cdetect` shows nothing at `0x40` | SDA/SCL swapped (pins 3/5), no common ground, or PCA9685 not powered. |
| Servo buzzes / jumps at start-up | Wrong pulse range or 60 Hz preset. Confirm 50 Hz and 500–2400 µs; the driver writes prescale 121. |
| Wing twitches violently | Slew limiter bypassed. All commands must go through `HardwareInterface.command_wing_angle()`. |
| HX711 never ready | DT on BCM 5 (pin 29) and SCK on BCM 6 (pin 31)? 3.3 V excitation present? Add `--mock` to isolate software problems. |
| Force readings bounce ±10 g | Box fan vibration. The 3-sample median filter reduces it; verify the model is not touching the tunnel walls. |
| Cd = 0.000 in the log | Speed below 0.5 m/s (intentional guard), or the cell is not tared/calibrated. |
| `Ctrl+C` leaves the wing deployed | Should not happen — `close()` parks it. If power was cut, re-run `--mode static_0` briefly or power-cycle the servo rail. |
| Loop rate below 9.5 Hz | Dashboard redraw or disk flush is too slow. Close other apps, use `--no-dashboard`, or move logs to faster storage. |
| `rich` missing | Not required — the plain-text dashboard is used automatically. `pip install rich==10.16.2`. |
| `--airspeed serial:` fails | Install `pyserial==3.5`; check the port (`/dev/ttyUSB0`, `COM3`) and that the MCU prints one float per line. Fall back to `const:<m/s>` or `csv:<file>`. |
| Cd looks wrong with `--airspeed` | Confirm the source in the dashboard / `airspeed_source` column, and that its units are m/s. A source with no samples holds its last value (0 at start). |
| t-test skipped or p-values unstable | Fewer than 3 runs per condition, or no shared speed bins. Add repeats, widen `--bin-width`, or match the drive cycles. |
| `ttest_ind` p-value seems odd | Static and HIL runs must cover comparable speeds; use `--mode static_30` against `--mode hil_combined` (same combined trace). |
| `analyze_results.py` finds no plots | CSVs must contain a `mode` column with `static_0`, `static_30` or `hil_*`; globs need quoting in bash. |

## 8. Repository layout

```
AGENTS.md                architecture, pinout, constants, safety rules
config.json              pinout, PWM bounds, calibration, aero constants
hardware_interface.py    PCA9685 + HX711 drivers, mock backend, slew limiter
telemetry_sim.py         vehicle dynamics, drive cycles, aero reference model
hil_controller.py        10 Hz loop, 5 modes, dashboard, CSV logging
calibrate_hx711.py       tare + known-weight calibration
analyze_results.py       Cd stats, t-test, 300 DPI plots
requirements.txt         Python 3.6 / JetPack 4.6 pins
data/                    runtime CSVs (git-ignored)
plots/                   generated figures (git-ignored)
```
