"""Longitudinal vehicle dynamics engine for the 1:18 active-aero HIL rig.

The simulator produces the *reference* speed trace that the controller follows
in --mock mode.  It is deliberately deterministic: for a given drive cycle the
same tick index always yields the same speed, so logged runs are comparable.

Drive cycles
------------
city    : 60 s stop-and-go city street cycle (0 -> 14 m/s, braking, idle stops)
highway : 60 s highway cycle (on-ramp 15 -> 31 m/s, cruise 29-32, bursts to 34)
combined: 120 s city segment followed by the highway on-ramp + cruise

Usage
-----
    python3 telemetry_sim.py --mode hil_city --duration 10
"""

from __future__ import print_function

import argparse
import math

# ---------------------------------------------------------------------------
# Drive cycle segment tables
#
# Each segment is (duration_s, target_speed_mps, accel_limit_mps2, label).
# The engine ramps the current speed toward target at up to accel_limit, which
# reproduces realistic trapezoidal accel / cruise / brake profiles.
# ---------------------------------------------------------------------------

CITY_SEGMENTS = [
    (7.0, 14.0, 2.4, "city pull-away"),
    (10.5, 14.0, 0.0, "steady city cruise"),
    (4.5, 0.0, -3.2, "traffic light braking"),
    (5.0, 0.0, 0.0, "idle stop"),
    (7.0, 14.0, 2.6, "city pull-away"),
    (9.0, 13.0, -0.2, "steady city cruise"),
    (3.5, 0.0, -4.0, "hard traffic light braking"),
    (5.0, 0.0, 0.0, "idle stop"),
    (8.5, 12.5, 2.2, "city pull-away"),
]

HIGHWAY_SEGMENTS = [
    (8.0, 31.0, 2.2, "highway on-ramp"),
    (10.0, 30.0, -0.12, "highway cruise"),
    (5.0, 34.0, 1.2, "passing burst"),
    (8.0, 32.0, -0.1, "highway cruise"),
    (7.0, 29.5, -0.8, "gentle deceleration"),
    (10.0, 29.5, 0.0, "highway cruise"),
    (5.0, 33.0, 1.0, "passing burst"),
    (7.0, 31.0, -0.25, "highway cruise"),
]

COMBINED_SEGMENTS = [
    (10.0, 31.0, 2.2, "highway on-ramp"),
    (10.0, 30.0, -0.12, "highway cruise"),
    (5.0, 34.0, 1.2, "passing burst"),
    (8.0, 32.0, -0.1, "highway cruise"),
    (7.0, 29.5, -0.8, "gentle deceleration"),
    (10.0, 29.5, 0.0, "highway cruise"),
    (5.0, 33.0, 1.0, "passing burst"),
    (5.0, 31.0, -0.25, "highway cruise"),
]

# Segment tables keyed by the *simulation* profile name.
PROFILES = {
    "hil_city": {"segments": CITY_SEGMENTS, "phase": "CITY", "start_speed": 0.0},
    "hil_highway": {"segments": HIGHWAY_SEGMENTS, "phase": "HIGHWAY",
                    "start_speed": 15.0},
    "hil_combined": {"segments": COMBINED_SEGMENTS, "phase": "HIGHWAY",
                     "start_speed": 0.0, "lead_segments": CITY_SEGMENTS,
                     "lead_phase": "CITY"},
}

MPS_TO_MPH = 2.2369362920544


def clamp(value, low, high):
    """Clamp *value* into [low, high]."""
    if value < low:
        return low
    if value > high:
        return high
    return value


def interpolate(x, x0, y0, x1, y1):
    """Linear interpolation with clamping outside [x0, x1]."""
    if x1 == x0:
        return y0
    frac = (x - x0) / float(x1 - x0)
    frac = clamp(frac, 0.0, 1.0)
    return y0 + frac * (y1 - y0)


class AeroReference(object):
    """Aerodynamic reference model shared by the mock sensor and controller.

    ``baseline_cd_30`` is the static 30 degree reference drag coefficient,
    linearly scaled from 0.350 @ 10 m/s to 0.358 @ 30 m/s so that the energy
    savings computed against the baseline stay valid across city and highway
    speeds.
    """

    def __init__(self, config):
        self.rho = float(config["air_density_kg_m3"])
        self.frontal_area_m2 = float(config["frontal_area_m2"])
        self.gravity = float(config["gravity_m_s2"])
        self.cd_flat = float(config.get("cd_wing_flat", 0.292))
        self.cd_30_low = float(config.get("baseline_cd_30_low", 0.350))
        self.cd_30_high = float(config.get("baseline_cd_30_high", 0.358))
        self.cd_30_low_v = float(config.get("baseline_cd_30_low_mps", 10.0))
        self.cd_30_high_v = float(config.get("baseline_cd_30_high_mps", 30.0))
        servo = config.get("servo", {})
        self.wing_max_deg = float(servo.get("wing_max_deg", 30.0))

    # -- drag coefficient references -------------------------------------
    def baseline_cd_30(self, speed_mps):
        """Velocity-scaled static 30 degree reference Cd."""
        return interpolate(
            speed_mps,
            self.cd_30_low_v, self.cd_30_low,
            self.cd_30_high_v, self.cd_30_high,
        )

    def cd_for_wing_angle(self, speed_mps, wing_angle_deg):
        """Cd for an arbitrary wing angle (linear between flat and 30 deg)."""
        frac = clamp(wing_angle_deg / self.wing_max_deg, 0.0, 1.0)
        return self.cd_flat + (self.baseline_cd_30(speed_mps) - self.cd_flat) * frac

    # -- forces and power -------------------------------------------------
    def dynamic_pressure(self, speed_mps):
        return 0.5 * self.rho * speed_mps * speed_mps

    def drag_force_n(self, speed_mps, wing_angle_deg):
        cd = self.cd_for_wing_angle(speed_mps, wing_angle_deg)
        return self.dynamic_pressure(speed_mps) * self.frontal_area_m2 * cd

    def drag_force_from_cd(self, speed_mps, cd):
        return self.dynamic_pressure(speed_mps) * self.frontal_area_m2 * cd

    def aero_power_w(self, speed_mps, cd):
        """P = 0.5 * rho * v^3 * A * Cd [W]."""
        return 0.5 * self.rho * speed_mps ** 3 * self.frontal_area_m2 * cd


class DriveCycleSimulator(object):
    """Deterministic longitudinal speed-trace generator."""

    def __init__(self, mode, config, dt=0.1):
        # Static modes still need a speed trace for the tunnel test run.
        profile = mode if mode in PROFILES else "hil_combined"
        self.profile = profile
        self.mode = mode
        self.config = config
        self.dt = float(dt)
        self.aero = AeroReference(config)
        self._segments = self._build_segments(profile)
        self.cycle_length = sum(seg["duration"] for seg in self._segments)
        self.reset()

    def _build_segments(self, profile):
        spec = PROFILES[profile]
        segments = []
        lead = spec.get("lead_segments")
        if lead:
            for duration, target, rate, label in lead:
                segments.append({
                    "duration": duration, "target": target, "rate": rate,
                    "label": label, "phase": spec.get("lead_phase", "CITY"),
                })
        for duration, target, rate, label in spec["segments"]:
            segments.append({
                "duration": duration, "target": target, "rate": rate,
                "label": label, "phase": spec["phase"],
            })
        return segments

    def reset(self):
        self.elapsed_s = 0.0
        self.cycle_t = 0.0
        self.speed_mps = float(PROFILES[self.profile]["start_speed"])
        self.accel_mps2 = 0.0
        self.drive_state = "IDLE" if self.speed_mps < 0.5 else "CRUISE"
        self.phase = self._segments[0]["phase"]
        self.segment_label = self._segments[0]["label"]

    # -- internals --------------------------------------------------------
    def _segment_at(self, cycle_t):
        t = 0.0
        for seg in self._segments:
            t += seg["duration"]
            if cycle_t < t:
                return seg
        return self._segments[-1]

    @staticmethod
    def _classify(accel, speed):
        if speed < 0.25 and accel <= 0.05:
            return "IDLE"
        if accel > 0.15:
            return "ACCEL"
        if accel < -0.15:
            return "BRAKE"
        return "CRUISE"

    # -- public API -------------------------------------------------------
    def step(self, dt=None):
        """Advance the drive cycle by *dt* seconds and return the new state."""
        if dt is None:
            dt = self.dt
        dt = float(dt)

        seg = self._segment_at(self.cycle_t)
        prev_speed = self.speed_mps
        delta = seg["target"] - prev_speed
        max_step = abs(seg["rate"]) * dt

        if abs(delta) <= max_step or max_step <= 0.0:
            new_speed = seg["target"] if abs(delta) <= max_step else prev_speed
        else:
            new_speed = prev_speed + math.copysign(max_step, delta)

        if new_speed < 0.0:
            new_speed = 0.0

        self.accel_mps2 = (new_speed - prev_speed) / dt if dt > 0 else 0.0
        self.speed_mps = new_speed
        self.drive_state = self._classify(self.accel_mps2, self.speed_mps)

        self.elapsed_s += dt
        self.cycle_t += dt
        if self.cycle_t >= self.cycle_length:
            self.cycle_t -= self.cycle_length
            self.speed_mps = float(PROFILES[self.profile]["start_speed"])
            self.accel_mps2 = 0.0

        seg = self._segment_at(self.cycle_t)
        self.phase = seg["phase"]
        self.segment_label = seg["label"]

        return self.state()

    def state(self):
        return {
            "elapsed_s": self.elapsed_s,
            "cycle_t": self.cycle_t,
            "speed_mps": self.speed_mps,
            "speed_mph": self.speed_mps * MPS_TO_MPH,
            "accel_mps2": self.accel_mps2,
            "drive_state": self.drive_state,
            "phase": self.phase,
            "segment": self.segment_label,
            "profile": self.profile,
        }


def main():
    parser = argparse.ArgumentParser(
        description="Longitudinal vehicle dynamics engine (no hardware needed).")
    parser.add_argument("--mode", default="hil_combined",
                        choices=["hil_city", "hil_highway", "hil_combined",
                                 "static_0", "static_30"])
    parser.add_argument("--duration", type=float, default=10.0,
                        help="Seconds of simulated telemetry to print.")
    parser.add_argument("--config", default="config.json")
    args = parser.parse_args()

    import json
    import os
    config_path = args.config
    if not os.path.isabs(config_path):
        config_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                   config_path)
    with open(config_path, "r") as handle:
        config = json.load(handle)

    sim = DriveCycleSimulator(args.mode, config)
    ticks = max(1, int(round(args.duration / sim.dt)))
    print("{:>8} {:>10} {:>8} {:>10} {:>10}  {}".format(
        "t[s]", "v[m/s]", "v[mph]", "a[m/s2]", "state", "segment"))
    for _ in range(ticks):
        state = sim.step()
        print("{:8.2f} {:10.3f} {:8.2f} {:10.3f} {:>10}  {}".format(
            state["elapsed_s"], state["speed_mps"], state["speed_mph"],
            state["accel_mps2"], state["drive_state"], state["segment"]))


if __name__ == "__main__":
    main()
