#!/usr/bin/env python3
import serial, time, re

ser = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.15)
STAT_RE = re.compile(
    r"encL=(-?\d+)\s+rawL=(\d+).*encR=(-?\d+)\s+rawR=(\d+).*V=([\d.]+)V.*I=(-?[\d.]+)mA"
)

def drain(sec=0.15):
    lines = []
    t0 = time.time()
    while time.time() - t0 < sec:
        l = ser.readline().decode("utf-8", errors="replace").strip()
        if l:
            lines.append(l)
    return lines

def query_stat():
    ser.reset_input_buffer()
    ser.write(b"?\n")
    ser.flush()
    t0 = time.time()
    while time.time() - t0 < 0.6:
        l = ser.readline().decode("utf-8", errors="replace").strip()
        m = STAT_RE.search(l)
        if m:
            return {
                "encL": int(m.group(1)),
                "rawL": int(m.group(2)),
                "encR": int(m.group(3)),
                "rawR": int(m.group(4)),
                "V": float(m.group(5)),
                "I": float(m.group(6)),
            }
    return None

def cmd_nowait(c):
    ser.write((c + "\n").encode())
    ser.flush()

try:
    drain(2.2)
    cmd_nowait("t")  # stop periodic stream
    drain(0.2)

    print("=== 1. 4-DIRECTION MOTION & ENCODER INTEGRITY (PWM 140, 0.8s) ===", flush=True)
    dirs = [
        ("FWD  (+140,+140)", 140, 140),
        ("REV  (-140,-140)", -140, -140),
        ("CCW  (-140,+140)", -140, 140),
        ("CW   (+140,-140)", 140, -140),
    ]
    for name, pl, pr in dirs:
        cmd_nowait("z")
        drain(0.1)
        cmd_nowait("m %d %d 800" % (pl, pr))
        time.sleep(0.45)
        mid = query_stat()
        time.sleep(0.65)
        end = query_stat()
        okL = abs(end["encL"]) == end["rawL"]
        okR = abs(end["encR"]) == end["rawR"]
        print("%s: encL=%+5d (raw=%4d, ok=%s) | encR=%+5d (raw=%4d, ok=%s) | midV=%.2fV midI=%.1fmA" % (
            name, end["encL"], end["rawL"], okL, end["encR"], end["rawR"], okR, mid["V"], mid["I"]
        ), flush=True)
        time.sleep(0.25)

    print("\n=== 2. DEADZONE PWM SWEEP (30..100, step 10, 0.45s each) ===", flush=True)
    for side in ("LEFT", "RIGHT"):
        min_start = None
        row = []
        for pwm in range(30, 105, 10):
            cmd_nowait("z")
            drain(0.08)
            if side == "LEFT":
                cmd_nowait("m %d 0 450" % pwm)
            else:
                cmd_nowait("m 0 %d 450" % pwm)
            time.sleep(0.65)
            st = query_stat()
            ticks = st["encL"] if side == "LEFT" else st["encR"]
            row.append("%d:%d" % (pwm, ticks))
            if min_start is None and ticks >= 5:
                min_start = pwm
        print("%-5s -> min_start_pwm=%s | %s" % (side, str(min_start), ", ".join(row)), flush=True)

    print("\n=== 3. STEADY-STATE SPEED CURVE (PWM 80..255, 1.0s each) ===", flush=True)
    for side in ("LEFT", "RIGHT"):
        print("--- %s ---" % side, flush=True)
        for pwm in (80, 120, 160, 200, 240, 255):
            cmd_nowait("z")
            drain(0.08)
            if side == "LEFT":
                cmd_nowait("m %d 0 1000" % pwm)
            else:
                cmd_nowait("m 0 %d 1000" % pwm)
            time.sleep(0.40)
            t1 = time.time()
            s1 = query_stat()
            time.sleep(0.45)
            t2 = time.time()
            s2 = query_stat()
            dt = t2 - t1
            d_ticks = (s2["encL"] - s1["encL"]) if side == "LEFT" else (s2["encR"] - s1["encR"])
            tps = d_ticks / dt
            time.sleep(0.40)
            print("  PWM=%3d -> speed=%7.1f ticks/s | V=%.2fV | I=%6.1fmA" % (pwm, tps, s2["V"], s2["I"]), flush=True)

    print("\n=== 4. DUAL-MOTOR HIGH LOAD TEST (PWM +200/+200, 1.2s) ===", flush=True)
    cmd_nowait("z")
    drain(0.1)
    s0 = query_stat()
    cmd_nowait("m 200 200 1200")
    time.sleep(0.35)
    t1 = time.time(); s1 = query_stat()
    time.sleep(0.55)
    t2 = time.time(); s2 = query_stat()
    time.sleep(0.55)
    s3 = query_stat()
    dt = t2 - t1
    print("  IDLE: V=%.2fV I=%.1fmA" % (s0["V"], s0["I"]), flush=True)
    print("  LOAD: L=%.1f ticks/s, R=%.1f ticks/s | V1=%.2fV V2=%.2fV (drop=%.2fV)" % (
        (s2["encL"]-s1["encL"])/dt, (s2["encR"]-s1["encR"])/dt,
        s1["V"], s2["V"], s0["V"] - min(s1["V"], s2["V"])
    ), flush=True)
    print("  STOP: encL=%d (raw=%d), encR=%d (raw=%d), V=%.2fV" % (
        s3["encL"], s3["rawL"], s3["encR"], s3["rawR"], s3["V"]
    ), flush=True)

finally:
    ser.write(b"s\n")
    ser.flush()
    time.sleep(0.2)
    ser.close()
