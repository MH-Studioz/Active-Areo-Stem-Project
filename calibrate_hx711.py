"""Interactive HX711 load-cell calibration for the active-aero HIL rig.

Procedure
---------
1. Remove the model from the load cell, then tare (average raw counts).
2. Place a known mass (default 100 g) on the cell.
3. The tool computes   factor = (mean_raw - tare_offset) / known_grams
   and writes it back to config.json (a .bak copy is kept).

Usage
-----
    python3 calibrate_hx711.py                 # real hardware
    python3 calibrate_hx711.py --mock          # dry run on any PC
    python3 calibrate_hx711.py --known-weight 100 --samples 30
    python3 calibrate_hx711.py --factor 420.5  # manual override
"""

from __future__ import print_function

import argparse
import os
import shutil
import sys

from hardware_interface import HardwareInterface, load_config, save_config, SCRIPT_DIR


def prompt_float(message, default):
    try:
        text = input("%s [%s]: " % (message, default)).strip()
    except (EOFError, KeyboardInterrupt):
        print("")
        return default
    if not text:
        return default
    try:
        return float(text)
    except ValueError:
        print("  ! '%s' is not a number, using %s" % (text, default))
        return default


def prompt_enter(message):
    try:
        input(message)
    except (EOFError, KeyboardInterrupt):
        print("")


def save_factor(config, config_path, factor, tare_offset):
    hx = config.setdefault("hx711", {})
    hx["calibration_factor"] = round(float(factor), 4)
    hx["tare_offset"] = round(float(tare_offset), 2)
    if os.path.exists(config_path):
        shutil.copyfile(config_path, config_path + ".bak")
    save_config(config, config_path)
    print("\nSaved calibration to %s" % config_path)
    print("  calibration_factor = %.4f" % hx["calibration_factor"])
    print("  tare_offset        = %.2f counts" % hx["tare_offset"])


def main():
    parser = argparse.ArgumentParser(
        description="Tare + calibrate the HX711 1 kg load cell.")
    parser.add_argument("--config", default=os.path.join(SCRIPT_DIR, "config.json"))
    parser.add_argument("--mock", action="store_true",
                        help="Use the simulated load cell (no hardware).")
    parser.add_argument("--known-weight", type=float, default=100.0,
                        help="Calibration mass in grams (default 100 g).")
    parser.add_argument("--samples", type=int, default=25,
                        help="Samples averaged per measurement (default 25).")
    parser.add_argument("--factor", type=float, default=None,
                        help="Skip measurement and store this factor directly.")
    parser.add_argument("--yes", action="store_true",
                        help="Non-interactive: tare, load known weight, save.")
    args = parser.parse_args()

    config, config_path = load_config(args.config)
    print("HX711 calibration - 1:18 Civic Type R active aero HIL")
    print("  config : %s" % config_path)
    print("  DT     : BCM%d (board pin 29)   SCK: BCM%d (board pin 31)"
          % (config["hx711"].get("dt_bcm", 5), config["hx711"].get("sck_bcm", 6)))

    if args.factor is not None:
        save_factor(config, config_path, args.factor,
                    float(config["hx711"].get("tare_offset", 0.0)))
        return 0

    hardware = HardwareInterface(config, mock=args.mock, config_path=config_path)
    if args.mock:
        print("  mode   : MOCK (simulated 1 kg cell)")

    try:
        if not args.yes:
            print("\nStep 1 - TARE")
            print("Remove the model and any load from the cell.")
            prompt_enter("Press ENTER to tare...")
        tare_raw = hardware.tare(samples=args.samples)
        print("  tare offset = %.2f counts (%d samples)" % (tare_raw, args.samples))

        if args.mock:
            # Inject the calibration mass into the simulated cell.
            hardware.sensor.weight_g = float(args.known_weight)

        if not args.yes:
            print("\nStep 2 - CALIBRATE")
            weight = prompt_float("Place the known mass. Mass in grams",
                                  args.known_weight)
            prompt_enter("Press ENTER when the mass is resting on the cell...")
        else:
            weight = args.known_weight

        if weight <= 0:
            print("! Known weight must be positive.")
            return 2

        loaded_raw = hardware.measure_mean_raw(samples=args.samples)
        delta = loaded_raw - tare_raw
        if abs(delta) < 1.0:
            print("! No change in raw counts (%.1f). Check the load cell wiring,"
                  " excitation voltage and that a mass is on the platform."
                  % delta)
            return 2

        factor = delta / weight
        print("  loaded mean = %.1f counts" % loaded_raw)
        print("  delta       = %.1f counts for %.1f g" % (delta, weight))
        print("  factor      = %.4f counts/g" % factor)

        hardware.set_calibration(factor, tare_raw)
        hardware.load_cell.reset_filter()
        check = hardware.read_load_cell()
        print("\nVerification reading: %.2f g (expected ~%.2f g)"
              % (check["grams"], weight))

        save_factor(config, config_path, factor, tare_raw)
        print("\nNext: python3 hil_controller.py --mode hil_city --mock")
        return 0
    except KeyboardInterrupt:
        print("\nCalibration cancelled - config.json unchanged.")
        return 130
    except Exception as exc:
        print("\n! Calibration failed: %s" % exc)
        print("  Troubleshooting: i2c/GPIO permissions, 3.3 V excitation, "
              "DT->pin29, SCK->pin31, common ground.")
        return 1
    finally:
        hardware.close()


if __name__ == "__main__":
    sys.exit(main())
