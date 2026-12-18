#!/usr/bin/env python3
import serial, time

ser = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.05)

def parse_telem(line):
    if not line.startswith("T,"):
        return None
    p = line.split(",")
    if len(p) != 13:
        return None
    return {
        "ms": int(p[1]),
        "encL": int(p[2]),
        "encR": int(p[3]),
        "V": float(p[4]),
        "I": float(p[5]),
        "measL": float(p[6]),
        "measR": float(p[7]),
        "tgtL": float(p[8]),
        "tgtR": float(p[9]),
        "pwmL": int(p[10]),
        "pwmR": int(p[11]),
        "wd": int(p[12]),
    }

def collect(duration_s, cmd_fn=None):
    samples = []
    t0 = time.time()
    last_tx = 0.0
    while time.time() - t0 < duration_s:
        now = time.time()
        if cmd_fn and (now - last_tx >= 0.1):
            cmd_fn(now - t0)
            last_tx = now
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if line:
            t = parse_telem(line)
            if t:
                t["host_t"] = time.time() - t0
                samples.append(t)
    return samples

try:
    # Wait for boot
    t0 = time.time()
    print("=== BOOT INFO ===", flush=True)
    while time.time() - t0 < 2.2:
        l = ser.readline().decode("utf-8", errors="replace").strip()
        if l and not l.startswith("T,"):
            print(" ", l, flush=True)

    # 1. Check telemetry rate
    rate_s = collect(1.0)
    print("\n=== 1. TELEMETRY CHECK ===", flush=True)
    print("  rate=%.1f Hz | V=%.2fV | I=%.1fmA" % (
        len(rate_s), rate_s[-1]["V"], rate_s[-1]["I"]
    ), flush=True)

    # 2. PID tracking tests
    print("\n=== 2. PID TRACKING & L/R BALANCE (1.6s each, steady-state last 0.8s) ===", flush=True)
    cases = [
        ("FWD_SLOW (+250,+250)", 250.0, 250.0),
        ("FWD_MED  (+450,+450)", 450.0, 450.0),
        ("FWD_FAST (+700,+700)", 700.0, 700.0),
        ("REV_MED  (-450,-450)", -450.0, -450.0),
        ("SPIN_CCW (-350,+350)", -350.0, 350.0),
    ]
    for name, tl, tr in cases:
        ser.write(b"Z\n"); ser.flush()
        time.sleep(0.05)
        samples = collect(1.6, lambda _: (ser.write(("V %.1f %.1f\n" % (tl, tr)).encode()), ser.flush()))
        # Steady-state window: 0.7s .. 1.5s
        ss = [s for s in samples if 0.7 <= s["host_t"] <= 1.55]
        dt = (ss[-1]["ms"] - ss[0]["ms"]) / 1000.0
        actL = (ss[-1]["encL"] - ss[0]["encL"]) / dt
        actR = (ss[-1]["encR"] - ss[0]["encR"]) / dt
        errL = (actL - tl) / abs(tl) * 100.0
        errR = (actR - tr) / abs(tr) * 100.0
        avg_pwmL = sum(s["pwmL"] for s in ss) / len(ss)
        avg_pwmR = sum(s["pwmR"] for s in ss) / len(ss)
        minV = min(s["V"] for s in ss)
        # Check overshoot/ripple in measL/measR during steady state
        stdL = (sum((s["measL"] - actL)**2 for s in ss) / len(ss)) ** 0.5
        stdR = (sum((s["measR"] - actR)**2 for s in ss) / len(ss)) ** 0.5
        print("  %s -> actL=%+6.1f (%+4.1f%%, std=%4.1f, pwm=%+4.0f) | actR=%+6.1f (%+4.1f%%, std=%4.1f, pwm=%+4.0f) | minV=%.2fV" % (
            name, actL, errL, stdL, avg_pwmL, actR, errR, stdR, avg_pwmR, minV
        ), flush=True)
        # Clean stop between cases
        ser.write(b"V 0 0\n"); ser.flush()
        stop_s = collect(0.5)

    # 3. Deadband stop check
    print("\n=== 3. ZERO DEADBAND CHECK ===", flush=True)
    last = stop_s[-1]
    print("  After V 0 0: pwmL=%d pwmR=%d measL=%.1f measR=%.1f" % (
        last["pwmL"], last["pwmR"], last["measL"], last["measR"]
    ), flush=True)

    # 4. Watchdog 500ms test
    print("\n=== 4. WATCHDOG 500ms TEST ===", flush=True)
    ser.write(b"V 400 400\n"); ser.flush()
    t_cmd = time.time()
    wd_trip_ms = None
    max_pwm_seen = 0
    while time.time() - t_cmd < 1.2:
        l = ser.readline().decode("utf-8", errors="replace").strip()
        t = parse_telem(l)
        if t:
            max_pwm_seen = max(max_pwm_seen, abs(t["pwmL"]), abs(t["pwmR"]))
            if t["wd"] == 1 and wd_trip_ms is None:
                wd_trip_ms = (time.time() - t_cmd) * 1000.0
                print("  WD_TRIPPED at %.0f ms | pwmL=%d pwmR=%d wd=%d (max_pwm_before=%d)" % (
                    wd_trip_ms, t["pwmL"], t["pwmR"], t["wd"], max_pwm_seen
                ), flush=True)
    if wd_trip_ms is None:
        print("  ERROR: Watchdog did NOT trip!", flush=True)

finally:
    ser.write(b"S\n"); ser.flush()
    time.sleep(0.2)
    ser.close()
