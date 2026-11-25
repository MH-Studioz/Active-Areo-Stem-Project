"""Hardware abstraction layer for the 1:18 active-aero HIL rig.

Two backends are provided behind one API:

* **Real**   - PCA9685 over I2C (servo) + a pure-Python bit-banged HX711 driver
               on Jetson.GPIO (1 kg straight-bar load cell).
* **--mock** - physics-coupled simulator: the load cell synthesises grams from
               the current simulated airspeed and *actual* wing angle using the
               same aerodynamic model as the controller, with +/-1.5% Gaussian
               noise. The servo model keeps the 180 deg/s slew limiter so mock
               runs exercise exactly the same code path as the rig.

Both backends expose identical methods, so hil_controller.py, calibrate_hx711.py
and any future test harness can run on a laptop with no sensors attached.

Safety invariants (see AGENTS.md):
  * Servo angle is always clamped to the wing travel envelope (0..30 deg wing).
  * Slew rate is capped at 180 deg/s in firmware, never in the control law.
  * The load cell uses a 3-sample moving median to reject box-fan vibration.
"""

from __future__ import print_function

import bisect
import csv
import json
import math
import os
import random
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG_PATH = os.path.join(SCRIPT_DIR, "config.json")


# ---------------------------------------------------------------------------
# Config helpers
# ---------------------------------------------------------------------------
def load_config(path=None):
    """Load config.json, resolving relative paths against this file."""
    path = path or DEFAULT_CONFIG_PATH
    if not os.path.isabs(path):
        path = os.path.join(SCRIPT_DIR, path)
    with open(path, "r") as handle:
        return json.load(handle), path


def save_config(config, path=None):
    """Write config.json back to disk (used by calibrate_hx711.py)."""
    path = path or DEFAULT_CONFIG_PATH
    if not os.path.isabs(path):
        path = os.path.join(SCRIPT_DIR, path)
    tmp_path = path + ".tmp"
    with open(tmp_path, "w") as handle:
        json.dump(config, handle, indent=2, sort_keys=False)
        handle.write("\n")
    os.replace(tmp_path, path)
    return path


def i2c_address(config):
    """Parse the I2C address, accepting either 0x40 or 64."""
    raw = config.get("i2c", {}).get("address", "0x40")
    if isinstance(raw, int):
        return raw
    return int(str(raw), 0)


def clamp(value, low, high):
    if value < low:
        return low
    if value > high:
        return high
    return value


# ---------------------------------------------------------------------------
# Signal conditioning
# ---------------------------------------------------------------------------
class MedianFilter(object):
    """Fixed-size moving median (default 3 samples) for box-fan vibration."""

    def __init__(self, size=3):
        self.size = max(1, int(size))
        self._values = []

    def add(self, value):
        self._values.append(float(value))
        if len(self._values) > self.size:
            self._values.pop(0)
        return self.value()

    def value(self):
        if not self._values:
            return 0.0
        ordered = sorted(self._values)
        mid = len(ordered) // 2
        if len(ordered) % 2:
            return ordered[mid]
        return 0.5 * (ordered[mid - 1] + ordered[mid])

    def reset(self):
        self._values = []


# ---------------------------------------------------------------------------
# PCA9685 (16-channel PWM driver) - register level, smbus2 only
# ---------------------------------------------------------------------------
class PCA9685Driver(object):
    MODE1 = 0x00
    MODE2 = 0x01
    PRESCALE = 0xFE
    LED0_ON_L = 0x06

    def __init__(self, bus_number, address, frequency_hz=50.0):
        try:
            import smbus2 as smbus
            self._bus = smbus.SMBus(bus_number)
        except ImportError:
            import smbus  # legacy python-smbus
            self._bus = smbus.SMBus(bus_number)
        self._address = int(address)
        self._frequency_hz = float(frequency_hz)
        self._initialize()

    # -- low level --------------------------------------------------------
    def _read(self, register):
        return self._bus.read_byte_data(self._address, register)

    def _write(self, register, value):
        self._bus.write_byte_data(self._address, register, int(value) & 0xFF)

    def _initialize(self):
        self._write(self.MODE1, 0x00)       # normal mode, internal clock
        self.set_pwm_frequency(self._frequency_hz)
        self._write(self.MODE2, 0x04)       # totem-pole output

    def set_pwm_frequency(self, frequency_hz):
        """Set the PWM prescaler (oscillator 25 MHz, 12-bit counter)."""
        prescale = int(round(25000000.0 / (4096.0 * float(frequency_hz)) - 1.0))
        prescale = int(clamp(prescale, 3, 255))
        old_mode = self._read(self.MODE1)
        sleep_mode = (old_mode & 0x7F) | 0x10
        self._write(self.MODE1, sleep_mode)
        self._write(self.PRESCALE, prescale)
        self._write(self.MODE1, old_mode)
        time.sleep(0.005)
        self._write(self.MODE1, old_mode | 0x80)   # RESTART
        self._frequency_hz = float(frequency_hz)

    def set_pulse(self, channel, on_count, off_count):
        base = self.LED0_ON_L + 4 * int(channel)
        self._write(base + 0, on_count & 0xFF)
        self._write(base + 1, (on_count >> 8) & 0x0F)
        self._write(base + 2, off_count & 0xFF)
        self._write(base + 3, (off_count >> 8) & 0x0F)

    def set_pulse_us(self, channel, pulse_us):
        """Convert a pulse width in microseconds to 12-bit PWM counts."""
        period_us = 1e6 / self._frequency_hz
        counts = int(round(float(pulse_us) / period_us * 4096.0))
        counts = int(clamp(counts, 0, 4095))
        self.set_pulse(channel, 0, counts)
        return counts

    def close(self):
        try:
            self._bus.close()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Servo / wing actuator
# ---------------------------------------------------------------------------
class WingServo(object):
    """SG90 on PCA9685 channel 0, with wing-angle mapping and slew limiting.

    Wing 0 deg  -> servo  90 deg -> ~1450 us  (flat / low-drag / DRS)
    Wing 30 deg -> servo 135 deg -> ~1925 us  (steep downforce / air brake)
    """

    def __init__(self, config, driver=None):
        servo = config["servo"]
        self.channel = int(servo.get("channel", 0))
        self.pulse_min_us = float(servo.get("pulse_min_us", 500.0))
        self.pulse_max_us = float(servo.get("pulse_max_us", 2400.0))
        self.servo_min_deg = float(servo.get("servo_min_deg", 0.0))
        self.servo_max_deg = float(servo.get("servo_max_deg", 180.0))
        self.wing_min_deg = float(servo.get("wing_min_deg", 0.0))
        self.wing_max_deg = float(servo.get("wing_max_deg", 30.0))
        self.servo_at_wing_min = float(servo.get("servo_at_wing_min_deg", 90.0))
        self.servo_at_wing_max = float(servo.get("servo_at_wing_max_deg", 135.0))
        self.slew_rate_deg_s = float(servo.get("slew_rate_deg_per_s", 180.0))
        self._driver = driver
        self._actual_wing_deg = self.wing_min_deg
        self._pulse_us = self.wing_to_pulse(self.wing_min_deg)

    # -- mapping ----------------------------------------------------------
    def wing_to_servo(self, wing_deg):
        wing = clamp(wing_deg, self.wing_min_deg, self.wing_max_deg)
        span = self.wing_max_deg - self.wing_min_deg
        frac = 0.0 if span <= 0 else (wing - self.wing_min_deg) / span
        return self.servo_at_wing_min + frac * (self.servo_at_wing_max -
                                                self.servo_at_wing_min)

    def servo_to_pulse(self, servo_deg):
        servo = clamp(servo_deg, self.servo_min_deg, self.servo_max_deg)
        span = self.servo_max_deg - self.servo_min_deg
        frac = 0.0 if span <= 0 else (servo - self.servo_min_deg) / span
        return self.pulse_min_us + frac * (self.pulse_max_us - self.pulse_min_us)

    def wing_to_pulse(self, wing_deg):
        return self.servo_to_pulse(self.wing_to_servo(wing_deg))

    # -- actuation --------------------------------------------------------
    def write_wing_angle(self, wing_deg):
        """Drive the servo to *wing_deg* immediately (already slew limited)."""
        wing = clamp(wing_deg, self.wing_min_deg, self.wing_max_deg)
        pulse = self.wing_to_pulse(wing)
        self._pulse_us = pulse
        self._actual_wing_deg = wing
        if self._driver is not None:
            self._driver.set_pulse_us(self.channel, pulse)
        return wing

    def step_toward(self, target_wing_deg, dt):
        """Slew-limited move toward target, clamped to 180 deg/s."""
        target = clamp(target_wing_deg, self.wing_min_deg, self.wing_max_deg)
        max_step = self.slew_rate_deg_s * max(0.0, float(dt))
        delta = target - self._actual_wing_deg
        if abs(delta) <= max_step:
            new_angle = target
        else:
            new_angle = self._actual_wing_deg + math.copysign(max_step, delta)
        return self.write_wing_angle(new_angle)

    @property
    def wing_angle(self):
        return self._actual_wing_deg

    @property
    def pulse_us(self):
        return self._pulse_us

    def park(self, slice_s=0.02, max_time_s=0.6):
        """Slew (never snap) the wing to 0 deg - part of safe shutdown."""
        deadline = time.time() + max_time_s
        while (self._actual_wing_deg > self.wing_min_deg and
               time.time() < deadline):
            self.step_toward(self.wing_min_deg, slice_s)
            time.sleep(slice_s)
        return self.write_wing_angle(self.wing_min_deg)

    def close(self):
        if self._driver is not None:
            self._driver.close()


# ---------------------------------------------------------------------------
# HX711 load-cell amplifier - pure Python bit-banging over Jetson.GPIO
# ---------------------------------------------------------------------------
class HX711(object):
    """Minimal 24-bit HX711 reader. No external C extension required."""

    def __init__(self, dt_bcm, sck_bcm, gain=128):
        import Jetson.GPIO as GPIO  # imported lazily so mock runs never need it
        self._gpio = GPIO
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BCM)
        self._dt_pin = int(dt_bcm)
        self._sck_pin = int(sck_bcm)
        GPIO.setup(self._sck_pin, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self._dt_pin, GPIO.IN)
        self._gain = int(gain)
        self._gain_pulses = {128: 1, 64: 3, 32: 2}.get(self._gain, 1)

    def is_ready(self):
        """HX711 pulls DT low when a conversion is ready."""
        return self._gpio.input(self._dt_pin) == 0

    def wait_ready(self, timeout_s=1.0):
        deadline = time.time() + timeout_s
        while not self.is_ready():
            if time.time() > deadline:
                raise RuntimeError("HX711 not ready after %.2fs - check wiring "
                                   "(DT=BCM5/pin29, SCK=BCM6/pin31) and power"
                                   % timeout_s)
            time.sleep(0.001)

    def read_raw(self):
        """Clock out one 24-bit two's-complement sample."""
        gpio = self._gpio
        self.wait_ready()
        value = 0
        for _ in range(24):
            gpio.output(self._sck_pin, gpio.HIGH)
            value <<= 1
            if gpio.input(self._dt_pin):
                value += 1
            gpio.output(self._sck_pin, gpio.LOW)
        for _ in range(self._gain_pulses):
            gpio.output(self._sck_pin, gpio.HIGH)
            gpio.output(self._sck_pin, gpio.LOW)
        if value & 0x800000:
            value -= 0x1000000
        return value

    def close(self):
        try:
            self._gpio.cleanup((self._dt_pin, self._sck_pin))
        except Exception:
            pass


class MockHX711(object):
    """Physics-coupled load-cell simulator.

    Force is generated from the live airspeed and the servo's *actual* wing
    angle, so a slew-limited wing produces a realistic force ramp rather than
    an instantaneous step. A known calibration weight can be injected
    (``weight_g``) so calibrate_hx711.py --mock is meaningful.
    """

    def __init__(self, config, speed_provider, aero, wing_angle_provider=None):
        self._speed_provider = speed_provider
        self._wing_provider = wing_angle_provider
        self._aero = aero
        self.gravity = float(config["gravity_m_s2"])
        self.factor = float(config["hx711"].get("calibration_factor", 420.5))
        self.noise_fraction = float(
            config["hx711"].get("mock_noise_fraction", 0.015))
        self.weight_g = 0.0
        self._random = random.Random()

    def _true_grams(self):
        speed = float(self._speed_provider())
        if self._wing_provider is not None:
            wing = float(self._wing_provider())
        else:
            wing = 0.0
        force_n = self._aero.drag_force_n(speed, wing)
        grams = force_n / self.gravity * 1000.0
        return grams + self.weight_g

    def read_raw(self):
        grams = self._true_grams()
        grams *= 1.0 + self._random.gauss(0.0, self.noise_fraction)
        # ±2 counts of amplifier quantization noise
        return int(round(grams * self.factor + self._random.gauss(0.0, 2.0)))

    def close(self):
        pass


# ---------------------------------------------------------------------------
# Load cell wrapper: median filter + tare + calibration
# ---------------------------------------------------------------------------
class LoadCell(object):
    """Converts raw counts to grams using the stored calibration factor."""

    def __init__(self, sensor, calibration_factor, tare_offset=0.0,
                 filter_size=3, gravity=9.81):
        self.sensor = sensor
        self.calibration_factor = float(calibration_factor)
        self.tare_offset = float(tare_offset)
        self.filter = MedianFilter(filter_size)
        self.gravity = float(gravity)

    def read(self):
        """Return (raw_counts, filtered_grams, filtered_force_n)."""
        raw = self.sensor.read_raw()
        filtered_raw = self.filter.add(raw)
        grams = (filtered_raw - self.tare_offset) / self.calibration_factor
        newtons = grams / 1000.0 * self.gravity
        return raw, grams, newtons

    def reset_filter(self):
        self.filter.reset()


# ---------------------------------------------------------------------------
# Facade used by the controller
# ---------------------------------------------------------------------------
class AirspeedSource(object):
    """Optional tunnel-airspeed reference used for the Cd calculation.

    spec:
      sim                    simulated vehicle speed (default, no sensor)
      const:22.5             fixed airspeed in m/s (steady fan setting)
      csv:path.csv           replay timestamp_s + speed_mps/airspeed_mps
      serial:COM3@115200     one ASCII float per line from a pitot MCU

    The controller keeps using the simulated speed for the drive-cycle control
    law; only the aerodynamic math switches to measured airspeed.
    """

    def __init__(self, spec="sim", simulated_provider=None):
        self.kind = "sim"
        self._sim = simulated_provider or (lambda: 0.0)
        self._const = 0.0
        self._times = None
        self._values = None
        self._serial = None
        self._buffer = ""
        self._last = 0.0
        self._port = ""
        self._label = "sim"

        spec = (spec or "sim").strip()
        kind, _, arg = spec.partition(":")
        kind = kind.strip().lower()

        if kind == "sim":
            self.kind = "sim"
        elif kind == "const":
            self._const = max(0.0, float(arg))
            self.kind = "const"
            self._label = "const:%.2f" % self._const
        elif kind == "csv":
            self._load_csv(arg.strip())
            self.kind = "csv"
            self._label = "csv:%s" % os.path.basename(arg.strip())
        elif kind == "serial":
            port, _, baud = arg.partition("@")
            try:
                import serial  # pyserial, optional
            except ImportError:
                raise RuntimeError(
                    "pyserial is required for --airspeed serial:... "
                    "(pip install pyserial==3.5)")
            self._serial = serial.Serial(port.strip(), int(baud or 115200),
                                         timeout=0)
            try:
                self._serial.reset_input_buffer()
            except Exception:
                pass
            self.kind = "serial"
            self._port = port.strip()
            self._label = "serial:%s" % self._port
        else:
            raise ValueError(
                "unknown --airspeed source '%s' (use sim, const:<m/s>, "
                "csv:<file>, serial:<port>[@baud])" % spec)

    # -- loading ----------------------------------------------------------
    def _load_csv(self, path):
        if not path:
            raise ValueError("--airspeed csv: needs a file path")
        if not os.path.isabs(path):
            path = os.path.join(SCRIPT_DIR, path)
        times, values = [], []
        with open(path, "r") as handle:
            reader = csv.DictReader(handle)
            fields = reader.fieldnames or []
            if len(fields) < 2:
                raise ValueError("%s needs at least two columns" % path)
            t_col = "timestamp_s" if "timestamp_s" in fields else fields[0]
            if "airspeed_mps" in fields:
                v_col = "airspeed_mps"
            elif "speed_mps" in fields:
                v_col = "speed_mps"
            else:
                v_col = fields[1]
            for row in reader:
                try:
                    times.append(float(row[t_col]))
                    values.append(float(row[v_col]))
                except (KeyError, TypeError, ValueError):
                    continue
        if not times:
            raise ValueError("no numeric airspeed rows in %s" % path)
        order = sorted(range(len(times)), key=times.__getitem__)
        self._times = [times[i] for i in order]
        self._values = [values[i] for i in order]

    # -- sampling ----------------------------------------------------------
    def speed(self, elapsed_s=0.0):
        """Current airspeed in m/s (0.0 until the first valid sample)."""
        if self.kind == "sim":
            value = float(self._sim())
        elif self.kind == "const":
            value = self._const
        elif self.kind == "csv":
            value = self._interpolate(elapsed_s)
        else:
            value = self._read_serial()
        if value is None or value != value:          # None or NaN
            value = self._last
        value = max(0.0, float(value))
        self._last = value
        return value

    def _interpolate(self, t):
        index = bisect.bisect_left(self._times, t)
        if index <= 0:
            return self._values[0]
        if index >= len(self._times):
            return self._values[-1]
        t0, t1 = self._times[index - 1], self._times[index]
        v0, v1 = self._values[index - 1], self._values[index]
        if t1 == t0:
            return v1
        return v0 + (v1 - v0) * (t - t0) / (t1 - t0)

    def _read_serial(self):
        """Non-blocking read; keeps the newest complete line, never stalls."""
        waiting = getattr(self._serial, "in_waiting", 0)
        if not waiting:
            return self._last
        chunk = self._serial.read(waiting)
        try:
            self._buffer += chunk.decode("ascii", "ignore")
        except Exception:
            return self._last
        if "\n" not in self._buffer:
            return self._last
        complete, _, rest = self._buffer.rpartition("\n")
        self._buffer = rest
        for line in reversed(complete.splitlines()):
            try:
                return float(line.strip())
            except ValueError:
                continue
        return self._last

    # -- reporting ---------------------------------------------------------
    @property
    def label(self):
        return self._label

    def describe(self):
        if self.kind == "sim":
            return "simulated vehicle speed"
        if self.kind == "const":
            return "fixed %.2f m/s" % self._const
        if self.kind == "csv":
            return "CSV replay, %d samples" % len(self._times)
        return "serial %s" % self._port

    def close(self):
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None


class HardwareInterface(object):
    """One object that owns the servo, the load cell and the mock/real switch."""

    def __init__(self, config=None, mock=False, speed_provider=None,
                 config_path=None):
        if config is None:
            config, config_path = load_config(config_path)
        self.config = config
        self.mock = bool(mock)
        self.config_path = config_path
        servo_cfg = config["servo"]
        hx_cfg = config["hx711"]

        self._pca = None
        self._hx711 = None

        if self.mock:
            from telemetry_sim import AeroReference
            self._aero = AeroReference(config)
            if speed_provider is None:
                speed_provider = lambda: 0.0
            self.servo = WingServo(config, driver=None)
            self.sensor = MockHX711(
                config,
                speed_provider=speed_provider,
                aero=self._aero,
                wing_angle_provider=lambda: self.servo.wing_angle,
            )
        else:
            self._pca = PCA9685Driver(
                bus_number=int(config["i2c"].get("bus", 1)),
                address=i2c_address(config),
                frequency_hz=float(servo_cfg.get("pwm_frequency_hz", 50.0)),
            )
            self.servo = WingServo(config, driver=self._pca)
            self._hx711 = HX711(
                dt_bcm=int(hx_cfg.get("dt_bcm", 5)),
                sck_bcm=int(hx_cfg.get("sck_bcm", 6)),
                gain=int(hx_cfg.get("gain", 128)),
            )
            self.sensor = self._hx711

        self.load_cell = LoadCell(
            self.sensor,
            calibration_factor=float(hx_cfg.get("calibration_factor", 420.5)),
            tare_offset=float(hx_cfg.get("tare_offset", 0.0)),
            filter_size=int(hx_cfg.get("median_filter_samples", 3)),
            gravity=float(config["gravity_m_s2"]),
        )
        # Park the wing in a known state at start-up.
        self.servo.write_wing_angle(0.0)

    # -- actuator ---------------------------------------------------------
    def command_wing_angle(self, target_deg, dt):
        """Slew-limited command; returns the angle actually reached."""
        return self.servo.step_toward(target_deg, dt)

    @property
    def wing_angle(self):
        return self.servo.wing_angle

    @property
    def servo_pulse_us(self):
        return self.servo.pulse_us

    # -- sensor -----------------------------------------------------------
    def read_load_cell(self):
        """Return dict with raw grams filter output, grams and newtons."""
        raw, grams, newtons = self.load_cell.read()
        return {
            "raw_counts": raw,
            "raw_grams": raw / self.load_cell.calibration_factor,
            "grams": grams,
            "newtons": newtons,
        }

    # -- calibration helpers ---------------------------------------------
    def _mean_raw(self, samples=20, delay_s=0.02):
        count = max(1, int(samples))
        total = 0.0
        for _ in range(count):
            total += self.sensor.read_raw()
            time.sleep(delay_s)
        return total / count

    def tare(self, samples=20, delay_s=0.02):
        """Measure the unloaded offset; returns mean raw counts."""
        mean_raw = self._mean_raw(samples, delay_s)
        self.load_cell.tare_offset = mean_raw
        self.load_cell.reset_filter()
        return mean_raw

    def measure_mean_raw(self, samples=20, delay_s=0.02):
        """Mean raw counts with the current load applied."""
        return self._mean_raw(samples, delay_s)

    def set_calibration(self, factor, tare_offset=None):
        self.load_cell.calibration_factor = float(factor)
        if tare_offset is not None:
            self.load_cell.tare_offset = float(tare_offset)
        self.load_cell.reset_filter()

    # -- shutdown ---------------------------------------------------------
    def close(self, park=True):
        """Slew the wing to 0 deg, then release I2C / GPIO resources."""
        if park:
            try:
                self.servo.park()
            except Exception:
                pass
        try:
            self.servo.close()
        finally:
            # HX711.close() releases its own GPIO pins; nothing else is bound.
            if self._hx711 is not None:
                try:
                    self._hx711.close()
                except Exception:
                    pass


if __name__ == "__main__":
    # Tiny smoke test: slew from 0 to 30 deg and print the mock reading.
    cfg, _ = load_config()
    hw = HardwareInterface(cfg, mock=True, speed_provider=lambda: 25.0)
    print("Mock hardware self-test (25 m/s airspeed)")
    for step in range(6):
        angle = hw.command_wing_angle(30.0, 0.1)
        reading = hw.read_load_cell()
        print("  t=%.1fs wing=%5.2f deg pulse=%6.1f us  F=%6.2f g / %5.3f N"
              % ((step + 1) * 0.1, angle, hw.servo_pulse_us,
                 reading["grams"], reading["newtons"]))
    hw.close()
