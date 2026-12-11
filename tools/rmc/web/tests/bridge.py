"""把真实串口桥接到 stdin/stdout，供 node 侧的 WebSerial 替身使用（仅排障用）。

    python tools/rmc/web/tests/_bridge.py COM7
"""
import sys
import threading

import serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM7"
ser = serial.Serial(port, 115200, timeout=0.02)
out = sys.stdout.buffer
out.write(b"#BRIDGE-READY\n")
out.flush()


def pump():
    while True:
        data = ser.read(4096)
        if data:
            out.write(data)
            out.flush()


threading.Thread(target=pump, daemon=True).start()
while True:
    chunk = sys.stdin.buffer.read1(4096)
    if not chunk:
        break
    ser.write(chunk)
    ser.flush()
ser.close()
