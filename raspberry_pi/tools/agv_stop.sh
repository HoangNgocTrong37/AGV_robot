#!/bin/bash
pkill -INT -f "roslaunch agv_diff" 2>/dev/null || true
sleep 2
python3 -c "import serial, time
for p, cmd in [(\"/dev/ttyUSB0\", b\"S\n\"), (\"/dev/ttyAMA0\", b\"\$stoplds\$\")]:
    try:
        s=serial.Serial(p,115200,timeout=0.1); s.write(cmd); s.flush(); time.sleep(0.05); s.close()
    except Exception: pass
"
echo "AGV stopped cleanly."
