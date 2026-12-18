#!/usr/bin/env python3
"""
Auto-calibrate encoder ticks_per_rev (and detect Lidar mounting yaw) using Lidar LDS-006.

Usage (stop bringup.launch first so serial ports are free; place robot on the floor
facing perpendicular to a flat wall ~0.8m - 2.0m away):

  python3 calibrate_ticks_lidar.py --speed 350 --duration 1.5 --apply
"""

import argparse
import math
import os
import re
import statistics
import time
import serial


def read_lidar_sectors(ser_lidar, duration_s=1.2):
    """Collect valid 360-deg Lidar readings for duration_s and return angle->list(dist_m)."""
    ser_lidar.reset_input_buffer()
    buf = bytearray()
    t0 = time.time()
    while time.time() - t0 < duration_s:
        chunk = ser_lidar.read(512)
        if chunk:
            buf.extend(chunk)

    readings = {}
    for i in range(len(buf) - 22):
        if buf[i] == 0xFA and 0xA0 <= buf[i + 1] <= 0xF9:
            chk = sum(buf[i : i + 20]) & 0xFFFF
            c1 = buf[i + 20] | (buf[i + 21] << 8)
            if chk != c1:
                continue
            ang0 = (buf[i + 1] - 0xA0) * 4
            for k in range(4):
                d_mm = buf[i + 4 + k * 4] | (buf[i + 5 + k * 4] << 8)
                refl = buf[i + 6 + k * 4] | (buf[i + 7 + k * 4] << 8)
                if refl > 5 and 150 <= d_mm <= 6000:
                    a = (ang0 + k) % 360
                    readings.setdefault(a, []).append(d_mm / 1000.0)
    return readings


def sector_distance(readings, center_deg, half_width=6):
    """Compute robust median distance (m) across center_deg +/- half_width."""
    pts = []
    for da in range(-half_width, half_width + 1):
        a = (center_deg + da) % 360
        if a in readings:
            pts.extend(readings[a])
    if len(pts) < 5:
        return None
    return statistics.median(pts)


def read_nano_enc(ser_nano):
    ser_nano.reset_input_buffer()
    ser_nano.write(b"?\n")
    ser_nano.flush()
    t0 = time.time()
    while time.time() - t0 < 0.6:
        line = ser_nano.readline().decode("utf-8", errors="replace").strip()
        if line.startswith("T,"):
            p = line.split(",")
            if len(p) == 13:
                return int(p[2]), int(p[3]), float(p[4])
    raise RuntimeError("No telemetry from Arduino Nano")


def drive_straight(ser_nano, tps, duration_s, ser_lidar=None, wall_deg=None, min_clearance=0.35):
    """Drive both wheels at equal ticks/s with PID for duration_s, with optional wall safety stop."""
    t0 = time.time()
    cmd = ("V %.1f %.1f\n" % (tps, tps)).encode("ascii")
    while time.time() - t0 < duration_s:
        ser_nano.write(cmd)
        ser_nano.flush()
        time.sleep(0.08)
        if ser_lidar is not None and wall_deg is not None and tps > 0:
            # Quick safety sniff
            buf = ser_lidar.read(ser_lidar.in_waiting or 128)
            for i in range(len(buf) - 22):
                if buf[i] == 0xFA and 0xA0 <= buf[i + 1] <= 0xF9:
                    ang0 = (buf[i + 1] - 0xA0) * 4
                    if abs(((ang0 - wall_deg + 180) % 360) - 180) <= 8:
                        d_mm = buf[i + 4] | (buf[i + 5] << 8)
                        refl = buf[i + 6] | (buf[i + 7] << 8)
                        if refl > 5 and 150 <= d_mm < int(min_clearance * 1000):
                            print("  [SAFETY] Wall closer than %.2fm (%.2fm) -> stopping early!" % (
                                min_clearance, d_mm / 1000.0
                            ))
                            ser_nano.write(b"S\n")
                            ser_nano.flush()
                            time.sleep(0.5)
                            return
    ser_nano.write(b"S\n")
    ser_nano.flush()
    time.sleep(0.6)


def update_yaml_ticks(yaml_path, new_ticks):
    with open(yaml_path, "r", encoding="utf-8") as f:
        text = f.read()
    updated, n = re.subn(
        r"^(ticks_per_rev:\s*)[0-9.]+",
        r"\g<1>%.2f" % new_ticks,
        text,
        flags=re.MULTILINE,
    )
    if n != 1:
        raise RuntimeError("Could not locate single ticks_per_rev line in %s" % yaml_path)
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(updated)
    print("Updated %s -> ticks_per_rev: %.2f" % (yaml_path, new_ticks))


def main():
    ap = argparse.ArgumentParser(description="Auto-calibrate ticks_per_rev via Lidar LDS-006")
    ap.add_argument("--nano-port", default="/dev/ttyUSB0")
    ap.add_argument("--lidar-port", default="/dev/ttyAMA0")
    ap.add_argument("--wheel-diameter", type=float, default=0.065, help="Wheel diameter in meters (default 0.065)")
    ap.add_argument("--speed", type=float, default=350.0, help="Calibration wheel speed in ticks/s (default 350)")
    ap.add_argument("--duration", type=float, default=1.5, help="Drive duration per leg in seconds (default 1.5)")
    ap.add_argument("--wall-angle", type=int, default=None, help="Known Lidar angle (deg) facing wall; auto if omitted")
    ap.add_argument("--apply", action="store_true", help="Write calibrated ticks_per_rev into robot_params.yaml")
    ap.add_argument(
        "--yaml",
        default=os.path.expanduser("~/robot_ws/src/agv_diff/config/robot_params.yaml"),
        help="Path to robot_params.yaml",
    )
    args = ap.parse_args()

    wheel_circ = math.pi * args.wheel_diameter
    ser_nano = serial.Serial(args.nano_port, 115200, timeout=0.1)
    ser_lidar = serial.Serial(args.lidar_port, 115200, timeout=0.1)

    try:
        print("1. Initializing Arduino Nano & spinning up Lidar LDS-006...")
        time.sleep(2.2)
        ser_nano.write(b"S\nZ\n")
        ser_nano.flush()

        ser_lidar.reset_input_buffer()
        ser_lidar.write(b"$"); ser_lidar.flush()
        time.sleep(0.1)
        ser_lidar.write(b"startlds$"); ser_lidar.flush()
        time.sleep(2.0)

        r0 = read_lidar_sectors(ser_lidar, 1.5)
        cardinals = [0, 90, 180, 270]
        d0_map = {a: sector_distance(r0, a) for a in cardinals}
        print("   Initial Lidar distances (m): " + ", ".join(
            "%ddeg=%s" % (a, ("%.3f" % d if d is not None else "N/A")) for a, d in d0_map.items()
        ))

        encL0, encR0, v0 = read_nano_enc(ser_nano)
        print("   Initial Encoders: L=%d, R=%d, V=%.2fV" % (encL0, encR0, v0))

        print("2. Driving FORWARD (%.0f ticks/s for %.2fs)..." % (args.speed, args.duration))
        drive_straight(ser_nano, args.speed, args.duration, ser_lidar, args.wall_angle)

        r1 = read_lidar_sectors(ser_lidar, 1.5)
        d1_map = {a: sector_distance(r1, a) for a in cardinals}
        encL1, encR1, v1 = read_nano_enc(ser_nano)
        print("   After FWD distances (m):     " + ", ".join(
            "%ddeg=%s" % (a, ("%.3f" % d if d is not None else "N/A")) for a, d in d1_map.items()
        ))
        print("   After FWD Encoders: L=%d (d=%+d), R=%d (d=%+d)" % (
            encL1, encL1 - encL0, encR1, encR1 - encR0
        ))

        # Auto-pick wall axis if not specified: choose cardinal with largest |d1 - d0|
        if args.wall_angle is not None:
            wall_deg = args.wall_angle
            d0 = sector_distance(r0, wall_deg)
            d1 = sector_distance(r1, wall_deg)
        else:
            best = None
            for a in cardinals:
                if d0_map[a] is not None and d1_map[a] is not None:
                    delta = d0_map[a] - d1_map[a]  # >0 if approached wall, <0 if moved away
                    if best is None or abs(delta) > abs(best[1]):
                        best = (a, delta)
            if best is None or abs(best[1]) < 0.05:
                raise RuntimeError("Lidar did not detect >= 5cm wall distance change! Place robot facing a flat wall.")
            wall_deg = best[0]
            d0, d1 = d0_map[wall_deg], d1_map[wall_deg]
            direction_note = "FRONT (approached)" if best[1] > 0 else "BACK (receded)"
            inferred_yaw_deg = (-wall_deg) % 360 if best[1] > 0 else (180 - wall_deg) % 360
            print("   Auto-selected wall at Lidar %ddeg [%s] -> estimated laser_yaw=%.3f rad (%ddeg)" % (
                wall_deg, direction_note, math.radians(inferred_yaw_deg), inferred_yaw_deg
            ))

        print("3. Driving BACKWARD (%.0f ticks/s for %.2fs)..." % (-args.speed, args.duration))
        drive_straight(ser_nano, -args.speed, args.duration)

        r2 = read_lidar_sectors(ser_lidar, 1.5)
        d2_map = {a: sector_distance(r2, a) for a in cardinals}
        d2 = sector_distance(r2, wall_deg)
        encL2, encR2, _ = read_nano_enc(ser_nano)
        print("   After REV distances (m):     " + ", ".join(
            "%ddeg=%s" % (a, ("%.3f" % d if d is not None else "N/A")) for a, d in d2_map.items()
        ))
        print("   After REV Encoders: L=%d (d=%+d), R=%d (d=%+d)" % (
            encL2, encL2 - encL1, encR2, encR2 - encR1
        ))

        opp_deg = (wall_deg + 180) % 360
        opp0, opp1, opp2 = sector_distance(r0, opp_deg), sector_distance(r1, opp_deg), sector_distance(r2, opp_deg)

        dist_fwd_front = abs(d0 - d1)
        dist_fwd_back = abs(opp1 - opp0) if (opp0 is not None and opp1 is not None) else None
        dist_fwd = 0.5 * (dist_fwd_front + dist_fwd_back) if dist_fwd_back is not None else dist_fwd_front
        ticks_fwd = 0.5 * (abs(encL1 - encL0) + abs(encR1 - encR0))
        tpr_fwd = ticks_fwd / (dist_fwd / wheel_circ)

        dist_rev_front = abs(d2 - d1) if d2 is not None else 0.0
        dist_rev_back = abs(opp2 - opp1) if (opp1 is not None and opp2 is not None) else None
        dist_rev = 0.5 * (dist_rev_front + dist_rev_back) if (dist_rev_back is not None and dist_rev_front > 0.05) else dist_rev_front
        ticks_rev = 0.5 * (abs(encL2 - encL1) + abs(encR2 - encR1))
        tpr_rev = ticks_rev / (dist_rev / wheel_circ) if dist_rev > 0.05 else None

        print("\n=== CALIBRATION RESULT ===")
        print("  FWD leg: front=%.4fm, back=%s, avg_d=%.4fm, avg_ticks=%.1f -> ticks_per_rev = %.2f" % (
            dist_fwd_front, ("%.4fm" % dist_fwd_back if dist_fwd_back else "N/A"),
            dist_fwd, ticks_fwd, tpr_fwd
        ))
        if tpr_rev is not None:
            print("  REV leg: front=%.4fm, back=%s, avg_d=%.4fm, avg_ticks=%.1f -> ticks_per_rev = %.2f" % (
                dist_rev_front, ("%.4fm" % dist_rev_back if dist_rev_back else "N/A"),
                dist_rev, ticks_rev, tpr_rev
            ))
            tpr_final = 0.5 * (tpr_fwd + tpr_rev)
            diff_pct = abs(tpr_fwd - tpr_rev) / tpr_final * 100.0
            print("  AVERAGE: ticks_per_rev = %.2f (FWD/REV diff = %.1f%%)" % (tpr_final, diff_pct))
        else:
            tpr_final = tpr_fwd
            print("  FINAL  : ticks_per_rev = %.2f (FWD leg only)" % tpr_final)

        if args.apply:
            update_yaml_ticks(args.yaml, tpr_final)
        else:
            print("  (Re-run with --apply to save into %s)" % args.yaml)

    finally:
        try:
            ser_nano.write(b"S\n"); ser_nano.flush()
            ser_nano.close()
        except Exception:
            pass
        try:
            ser_lidar.write(b"$"); ser_lidar.flush()
            time.sleep(0.05)
            ser_lidar.write(b"stoplds$"); ser_lidar.flush()
            time.sleep(0.1)
            ser_lidar.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
