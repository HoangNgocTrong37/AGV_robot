#!/usr/bin/env python3
import serial, sys, time, select

ser = serial.Serial("/dev/ttyUSB0", 115200, timeout=0.2)
time.sleep(2.0)
ser.reset_input_buffer()
ser.write(b"z\n")
print("Da reset encL=0, encR=0. Hay xoay tay banh xe dung 1 vong (hoac 5 vong roi chia 5).")
print("Nhan Enter de reset ve 0, Ctrl+C de thoat.\n")
try:
    while True:
        if select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            ser.write(b"z\n")
            print("\n--- ZEROED ---")
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if line.startswith("STAT "):
            parts = line.split("|")
            print("\r" + parts[0].strip() + "  |  " + parts[1].strip() + "        ", end="", flush=True)
except KeyboardInterrupt:
    print("\nDone.")
finally:
    ser.close()
