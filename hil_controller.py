"""Main 10 Hz HIL controller + live dashboard + CSV logger.

Modes
-----
static_0      : wing locked at 0 deg  (low-drag baseline)
static_30     : wing locked at 30 deg (high-downforce baseline)
hil_city      : stop-and-go city cycle, 30 deg whenever braking or < 15 m/s
hil_highway   : on-ramp + cruise, 15 deg at 15 m/s -> 0 deg at 28+ m/s,
                instantaneous 30 deg on hard braking (< -1.5 m/s^2)
hil_combined  : 120 s city -> highway transition

Every tick is logged to data/run_<mode>_<YYYYMMDD_HHMMSS>.csv.

Usage
-----
    python3 hil_controller.py --mode hil_city --mock
    python3 hil_controller.py --mode static_30
    python3 hil_controller.py --mode hil_combined --mock --duration 5
"""

from __future__ import print_function

import argparse
import csv
import os
import signal
import sys
import time
from datetime import datetime

from hardware_interface import (SCRIPT_DIR, AirspeedSource, HardwareInterface,
                               clamp, load_config)
from telemetry_sim import AeroReference, DriveCycleSimulator

try:  # rich is optional - the controller falls back to plain text
    from rich.console import Console
    from rich.live import Live
    from rich.table import Table
    RICH_AVAILABLE = True
except Exception:  # pragma: no cover - exercised on minimal installs
    RICH_AVAILABLE = False

MODES = ["static_0", "static_30", "hil_city", "hil_highway", "hil_combined"]

CSV_COLUMNS = [
    "timestamp_s", "mode", "drive_state", "speed_mps", "speed_mph",
    "accel_mps2", "target_angle_deg", "actual_angle_deg", "raw_grams",
    "filtered_grams", "drag_force_n", "measured_cd", "baseline_cd_30",
    "drag_reduction_pct", "aero_power_w", "energy_saved_j", "loop_hz",
    "airspeed_mps", "airspeed_source",
]


class ControlLaw(object):
    """Wing-angle command generation, one method per active mode."""

    def __init__(self, config):
        control = config.get("control", {})
        self.wing_max = float(config["servo"].get("wing_max_deg", 30.0))
        self.city_angle = float(control.get("city_deploy_angle_deg", 30.0))
        self.city_accel = float(control.get("city_deploy_accel_mps2", -0.4))
        self.city_speed = float(control.get("city_deploy_speed_mps", 15.0))
        self.hw_min_angle = float(control.get("highway_min_angle_deg", 0.0))
        self.hw_max_angle = float(control.get("highway_max_angle_deg", 15.0))
        self.hw_ramp_start = float(control.get("highway_ramp_start_mps", 15.0))
        self.hw_ramp_end = float(control.get("highway_ramp_end_mps", 28.0))
        self.hw_brake_accel = float(
            control.get("highway_hard_brake_accel_mps2", -1.5))
        self.hw_brake_angle = float(
            control.get("highway_hard_brake_angle_deg", 30.0))

    def city_angle_for(self, speed_mps, accel_mps2):
        if accel_mps2 < self.city_accel or speed_mps < self.city_speed:
            return self.city_angle
        return 0.0

    def highway_angle_for(self, speed_mps, accel_mps2):
        if accel_mps2 < self.hw_brake_accel:
            return self.hw_brake_angle
        span = self.hw_ramp_end - self.hw_ramp_start
        if span <= 0:
            return self.hw_min_angle
        frac = clamp((speed_mps - self.hw_ramp_start) / span, 0.0, 1.0)
        angle = self.hw_max_angle + frac * (self.hw_min_angle - self.hw_max_angle)
        return clamp(angle, self.hw_min_angle, self.hw_max_angle)

    def command(self, mode, speed_mps, accel_mps2, phase):
        if mode == "static_0":
            return 0.0
        if mode == "static_30":
            return self.wing_max
        if mode == "hil_city":
            return self.city_angle_for(speed_mps, accel_mps2)
        if mode == "hil_highway":
            return self.highway_angle_for(speed_mps, accel_mps2)
        if mode == "hil_combined":
            if phase == "CITY":
                return self.city_angle_for(speed_mps, accel_mps2)
            return self.highway_angle_for(speed_mps, accel_mps2)
        raise ValueError("unknown mode: %s" % mode)


class RunLogger(object):
    """Timestamped CSV writer for one run."""

    def __init__(self, mode, data_dir, columns=None):
        self.columns = columns or CSV_COLUMNS
        if not os.path.isdir(data_dir):
            os.makedirs(data_dir)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = os.path.join(data_dir, "run_%s_%s.csv" % (mode, stamp))
        self._handle = open(self.path, "w", newline="")
        self._writer = csv.DictWriter(self._handle, fieldnames=self.columns,
                                      extrasaction="ignore")
        self._writer.writeheader()
        self._handle.flush()

    def write(self, row):
        self._writer.writerow(row)
        self._handle.flush()

    def close(self):
        if self._handle is not None:
            try:
                self._handle.close()
            except Exception:
                pass
            self._handle = None


class Dashboard(object):
    """Flicker-free live view; rich.live when available, plain text otherwise."""

    def __init__(self, use_rich=None, stream=None):
        self.stream = stream or sys.stdout
        self._tty = bool(getattr(self.stream, "isatty", lambda: False)())
        # rich.live needs a real terminal; redirected logs get plain lines.
        self.use_rich = (RICH_AVAILABLE and self._tty and
                         (use_rich is None or use_rich))
        self._live = None
        self._console = None
        self._plain_started = False

    def start(self):
        if self.use_rich:
            self._console = Console(file=self.stream)
            self._live = Live(self._render_rich(None), console=self._console,
                              refresh_per_second=10, auto_refresh=True)
            self._live.start(refresh=False)
        elif self._tty:
            self.stream.write("\x1b[2J\x1b[H")
            self.stream.flush()
            self._plain_started = True

    def update(self, snapshot):
        if self.use_rich and self._live is not None:
            self._live.update(self._render_rich(snapshot))
            return
        if snapshot is None:
            return
        if self._tty and self._plain_started:
            lines = self._render_plain(snapshot)
            self.stream.write("\x1b[H" + "\n".join(lines) + "\n")
            self.stream.flush()
        elif int(snapshot["tick"]) % 10 == 0:
            # Non-interactive log: one status line per simulated second.
            self.stream.write(
                "t=%5.1fs %-7s v=%5.2f m/s (%5.1f mph) wing %5.1f->%5.1f deg "
                "F=%6.1f g Cd=%.3f saved=%.1f J %5.2f Hz\n" % (
                    snapshot["elapsed_s"], snapshot["drive_state"],
                    snapshot["speed_mps"], snapshot["speed_mph"],
                    snapshot["target_angle"], snapshot["actual_angle"],
                    snapshot["grams"], snapshot["cd"],
                    snapshot["energy_saved_j"], snapshot["loop_hz"]))
            self.stream.flush()

    def stop(self):
        if self._live is not None:
            try:
                self._live.stop()
            except Exception:
                pass
            self._live = None

    # -- renderers --------------------------------------------------------
    @staticmethod
    def _render_plain(snap):
        return [
            "MODE: %-12s  ELAPSED: %6.1f s   LOOP: %5.2f Hz" % (
                snap["mode"], snap["elapsed_s"], snap["loop_hz"]),
            "SPEED: %6.2f m/s  (%5.1f mph)   STATE: %-6s  PHASE: %s" % (
                snap["speed_mps"], snap["speed_mph"], snap["drive_state"],
                snap["phase"]),
            "WING : target %5.1f deg   actual %5.1f deg   (%6.1f us)" % (
                snap["target_angle"], snap["actual_angle"], snap["pulse_us"]),
            "FORCE: %7.1f g  =  %6.3f N   RAW: %9.1f counts" % (
                snap["grams"], snap["newtons"], snap["raw_counts"]),
            "Cd   : %6.3f   baseline(30 deg) %6.3f   reduction %+6.1f %%" % (
                snap["cd"], snap["baseline_cd"], snap["reduction_pct"]),
            "POWER: %7.1f W   ENERGY SAVED: %8.1f J" % (
                snap["power_w"], snap["energy_saved_j"]),
            "TUNNEL: %6.2f m/s (%s)  - Cd/power use this airspeed" % (
                snap["airspeed_mps"], snap["airspeed_label"]),
        ]

    def _render_rich(self, snap):
        table = Table(title="Active Aero HIL - 1:18 Civic Type R",
                      title_justify="left", expand=False)
        table.add_column("Metric", style="cyan", no_wrap=True)
        table.add_column("Value", justify="right", style="bold white")
        table.add_column("Metric", style="cyan", no_wrap=True)
        table.add_column("Value", justify="right", style="bold white")
        if snap is None:
            table.add_row("Status", "starting...", "", "")
            return table

        rows = [
            ("Mode", snap["mode"], "Elapsed", "%.1f s" % snap["elapsed_s"]),
            ("Loop rate", "%.2f Hz" % snap["loop_hz"], "Drive state",
             snap["drive_state"]),
            ("Speed", "%.2f m/s" % snap["speed_mps"], "Speed",
             "%.1f mph" % snap["speed_mph"]),
            ("Airspeed", "%.2f m/s" % snap["airspeed_mps"], "Airspeed src",
             snap["airspeed_label"]),
            ("Target wing", "%.1f deg" % snap["target_angle"], "Actual wing",
             "%.1f deg" % snap["actual_angle"]),
            ("Force", "%.1f g" % snap["grams"], "Force",
             "%.3f N" % snap["newtons"]),
            ("Live Cd", "%.3f" % snap["cd"], "Baseline Cd (30 deg)",
             "%.3f" % snap["baseline_cd"]),
            ("Drag reduction", "%+.1f %%" % snap["reduction_pct"],
             "Aero power", "%.1f W" % snap["power_w"]),
            ("Energy saved", "%.1f J" % snap["energy_saved_j"], "Phase",
             snap["phase"]),
        ]
        for left_metric, left_value, right_metric, right_value in rows:
            table.add_row(left_metric, left_value, right_metric, right_value)
        return table


class HILController(object):
    """10 Hz closed-loop controller: telemetry -> control law -> servo -> log."""

    def __init__(self, mode, config, mock=False, duration_s=None,
                 config_path=None, data_dir=None, show_dashboard=True,
                 airspeed_spec="sim", stream=None):
        if mode not in MODES:
            raise ValueError("mode must be one of %s" % ", ".join(MODES))
        self.mode = mode
        self.config = config
        self.mock = bool(mock)
        self.duration_s = duration_s
        self.stream = stream or sys.stdout
        self.show_dashboard = show_dashboard

        control = config.get("control", {})
        self.loop_hz_target = float(control.get("loop_hz", 10.0))
        self.period_s = 1.0 / self.loop_hz_target
        self.min_valid_speed = float(
            control.get("min_valid_speed_mps", 0.5))
        self.rho = float(config["air_density_kg_m3"])
        self.frontal_area = float(config["frontal_area_m2"])
        self.gravity = float(config["gravity_m_s2"])
        self.aero = AeroReference(config)
        self.law = ControlLaw(config)

        self.sim = DriveCycleSimulator(mode, config, dt=self.period_s)
        self.airspeed = AirspeedSource(
            airspeed_spec, simulated_provider=lambda: self.sim.speed_mps)
        self._airspeed_mps = self.airspeed.speed(0.0)
        # The mock load cell sees tunnel airspeed, not the vehicle speed.
        self.hardware = HardwareInterface(
            config, mock=self.mock,
            speed_provider=lambda: self._airspeed_mps,
            config_path=config_path)

        self.data_dir = data_dir or os.path.join(SCRIPT_DIR, "data")
        self.logger = RunLogger(mode, self.data_dir)

        self.dashboard = Dashboard(stream=self.stream) if show_dashboard else None
        self._running = True
        self._error = None
        self._tick = 0
        self._loop_hz = 0.0
        self._loop_started = 0.0
        self._energy_saved_j = 0.0
        self._cd_sum = 0.0
        self._cd_count = 0
        self._reduction_sum = 0.0
        self._reduction_count = 0
        self._force_sum = 0.0
        self._force_count = 0

    # -- control loop -----------------------------------------------------
    def request_stop(self, signum=None, frame=None):
        self._running = False

    @property
    def error(self):
        """Exception that aborted the run, if any (None on clean exit)."""
        return self._error

    def _snapshot(self, state, reading, target, actual, cd, baseline_cd,
                  reduction, power, elapsed):
        return {
            "mode": self.mode,
            "elapsed_s": elapsed,
            "loop_hz": self._loop_hz,
            "speed_mps": state["speed_mps"],
            "speed_mph": state["speed_mph"],
            "drive_state": state["drive_state"],
            "phase": state["phase"],
            "accel_mps2": state["accel_mps2"],
            "target_angle": target,
            "actual_angle": actual,
            "pulse_us": self.hardware.servo_pulse_us,
            "grams": reading["grams"],
            "newtons": reading["newtons"],
            "raw_counts": reading["raw_counts"],
            "raw_grams": reading["raw_grams"],
            "cd": cd,
            "baseline_cd": baseline_cd,
            "reduction_pct": reduction,
            "power_w": power,
            "energy_saved_j": self._energy_saved_j,
            "airspeed_mps": self._airspeed_mps,
            "airspeed_label": self.airspeed.label,
            "tick": self._tick,
        }

    def run(self):
        previous_handler = None
        try:
            previous_handler = signal.signal(signal.SIGINT,
                                             self.request_stop)
        except (ValueError, AttributeError):
            previous_handler = None

        if self.dashboard is not None:
            self.dashboard.start()

        next_tick = time.perf_counter()
        self._loop_started = next_tick
        last_tick = next_tick
        self.stream.write("Logging to %s\n" % self.logger.path)
        self.stream.flush()

        try:
            while self._running:
                tick_start = time.perf_counter()
                dt_real = tick_start - last_tick
                last_tick = tick_start
                # Ignore stalls (GC pause, laptop sleep) when integrating energy.
                dt_used = dt_real if 0.0 < dt_real < 0.5 else self.period_s

                # 1) advance the vehicle dynamics by exactly one nominal tick
                state = self.sim.step(self.period_s)
                airspeed = self.airspeed.speed(state["elapsed_s"])
                self._airspeed_mps = airspeed

                # 2) closed-loop control law -> slew-limited servo command
                target = self.law.command(self.mode, state["speed_mps"],
                                          state["accel_mps2"], state["phase"])
                actual = self.hardware.command_wing_angle(target, dt_used)

                # 3) measure drag
                reading = self.hardware.read_load_cell()
                drag_force_n = reading["grams"] / 1000.0 * self.gravity
                speed = state["speed_mps"]        # simulated vehicle speed

                # Aero math uses tunnel airspeed: measured when a source is
                # configured, otherwise the simulated trace (kind="sim").
                if airspeed >= self.min_valid_speed:
                    cd = (2.0 * drag_force_n /
                          (self.rho * airspeed * airspeed * self.frontal_area))
                else:
                    cd = 0.0
                if cd < 0.0:
                    cd = 0.0

                baseline_cd = self.aero.baseline_cd_30(airspeed)
                baseline_force = self.aero.drag_force_from_cd(airspeed,
                                                              baseline_cd)
                if airspeed >= self.min_valid_speed and baseline_force > 1e-9:
                    reduction = (baseline_force - drag_force_n) / baseline_force * 100.0
                else:
                    reduction = 0.0

                power_w = (0.5 * self.rho * airspeed ** 3 *
                           self.frontal_area * cd)
                baseline_power = (0.5 * self.rho * airspeed ** 3 *
                                  self.frontal_area * baseline_cd)
                energy_delta = (baseline_power - power_w) * dt_used
                self._energy_saved_j += energy_delta

                # 4) bookkeeping / measured loop rate
                # Average rate to date: immune to first-tick and GC spikes.
                runtime = tick_start - self._loop_started
                if runtime > 1e-6:
                    self._loop_hz = (self._tick + 1) / runtime

                if airspeed >= self.min_valid_speed:
                    self._cd_sum += cd
                    self._cd_count += 1
                    self._reduction_sum += reduction
                    self._reduction_count += 1
                self._force_sum += drag_force_n
                self._force_count += 1

                elapsed = state["elapsed_s"]
                self._tick += 1

                row = {
                    "timestamp_s": "%.3f" % elapsed,
                    "mode": self.mode,
                    "drive_state": state["drive_state"],
                    "speed_mps": "%.4f" % speed,
                    "speed_mph": "%.4f" % state["speed_mph"],
                    "accel_mps2": "%.4f" % state["accel_mps2"],
                    "target_angle_deg": "%.3f" % target,
                    "actual_angle_deg": "%.3f" % actual,
                    "raw_grams": "%.3f" % reading["raw_grams"],
                    "filtered_grams": "%.3f" % reading["grams"],
                    "drag_force_n": "%.5f" % drag_force_n,
                    "measured_cd": "%.5f" % cd,
                    "baseline_cd_30": "%.5f" % baseline_cd,
                    "drag_reduction_pct": "%.3f" % reduction,
                    "aero_power_w": "%.4f" % power_w,
                    "energy_saved_j": "%.4f" % self._energy_saved_j,
                    "loop_hz": "%.3f" % self._loop_hz,
                    "airspeed_mps": "%.4f" % airspeed,
                    "airspeed_source": self.airspeed.label,
                }
                self.logger.write(row)

                if self.dashboard is not None:
                    self.dashboard.update(self._snapshot(
                        state, reading, target, actual, cd, baseline_cd,
                        reduction, power_w, elapsed))

                if (self.duration_s is not None and
                        elapsed + 1e-9 >= self.duration_s):
                    break

                # 5) drift-compensated 10 Hz pacing
                next_tick += self.period_s
                sleep_s = next_tick - time.perf_counter()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                else:
                    exceeded = time.perf_counter() - next_tick
                    if exceeded > self.period_s * 5:
                        next_tick = time.perf_counter()
        except KeyboardInterrupt:
            self._running = False
        except Exception as exc:
            # Hardware faults (I2C error, HX711 not ready) still park and close.
            self._error = exc
            self.stream.write("\n! Run aborted: %s\n" % exc)
            self.stream.flush()
        finally:
            if previous_handler is not None:
                try:
                    signal.signal(signal.SIGINT, previous_handler)
                except (ValueError, AttributeError):
                    pass
            self.shutdown()

        self.print_summary()
        return self.logger.path

    def shutdown(self):
        """Safe stop: wing to 0 deg, GPIO cleanup, close CSV."""
        self._running = False
        try:
            if self.dashboard is not None:
                self.dashboard.stop()
        except Exception:
            pass
        try:
            self.hardware.close(park=True)
        except Exception:
            pass
        try:
            self.airspeed.close()
        except Exception:
            pass
        self.logger.close()

    # -- reporting --------------------------------------------------------
    def summary_values(self):
        mean_cd = self._cd_sum / self._cd_count if self._cd_count else 0.0
        mean_reduction = (self._reduction_sum / self._reduction_count
                          if self._reduction_count else 0.0)
        mean_force = (self._force_sum / self._force_count
                      if self._force_count else 0.0)
        return {
            "mode": self.mode,
            "ticks": self._tick,
            "duration_s": (self.sim.elapsed_s if self._tick else 0.0),
            "mean_cd": mean_cd,
            "mean_reduction_pct": mean_reduction,
            "mean_force_n": mean_force,
            "energy_saved_j": self._energy_saved_j,
            "loop_hz": self._loop_hz,
            "csv_path": self.logger.path,
        }

    def print_summary(self):
        values = self.summary_values()
        lines = [
            "",
            "=" * 68,
            " RUN SUMMARY - %s" % self.mode,
            "=" * 68,
            " Ticks logged         : %d" % values["ticks"],
            " Duration             : %.1f s" % values["duration_s"],
            " Mean loop rate       : %.2f Hz" % values["loop_hz"],
            " Mean drag force      : %.3f N" % values["mean_force_n"],
            " Airspeed source      : %s" % self.airspeed.describe(),
            " Mean Cd (v >= 0.5)   : %.3f" % values["mean_cd"],
            " Mean drag reduction  : %+.2f %% vs static 30 deg"
            % values["mean_reduction_pct"],
            " Energy saved         : %.2f J" % values["energy_saved_j"],
            " CSV                  : %s" % values["csv_path"],
            "=" * 68,
        ]
        self.stream.write("\n".join(lines) + "\n")
        self.stream.flush()


def build_parser():
    parser = argparse.ArgumentParser(
        description="10 Hz HIL active aerodynamics controller (1:18 Civic Type R)")
    parser.add_argument("--mode", default="hil_combined", choices=MODES,
                        help="Operating mode (default: hil_combined).")
    parser.add_argument("--mock", action="store_true",
                        help="Use the physics-coupled simulator - no hardware.")
    parser.add_argument("--duration", type=float, default=None,
                        help="Stop after N seconds (for automated tests).")
    parser.add_argument("--config", default=os.path.join(SCRIPT_DIR, "config.json"))
    parser.add_argument("--data-dir", default=None,
                        help="Directory for CSV logs (default: data/).")
    parser.add_argument("--no-dashboard", action="store_true",
                        help="Disable the live dashboard (plain logging only).")
    parser.add_argument("--airspeed", default="sim", metavar="SOURCE",
                        help="Tunnel airspeed for Cd: sim (default), "
                             "const:<m/s>, csv:<file>, serial:<port>[@baud].")
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    config, config_path = load_config(args.config)
    controller = HILController(
        mode=args.mode,
        config=config,
        mock=args.mock,
        duration_s=args.duration,
        config_path=config_path,
        data_dir=args.data_dir,
        show_dashboard=not args.no_dashboard,
        airspeed_spec=args.airspeed,
    )
    controller.run()
    return 1 if controller.error else 0


if __name__ == "__main__":
    sys.exit(main())
