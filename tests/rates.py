"""Check FIFO rates, batch depth and orientation at rest on Nesso with DSOW."""
import math
import re
import sys
import time

import serial


def measure(port, name, target):
    points = []
    peak = 0
    end = time.monotonic() + 7
    while time.monotonic() < end:
        line = port.readline().decode(errors="replace")
        result = re.search(r"^(\d+) " + name + r" live .* a=(\S+) gyro=(\S+) .*peak=(\d+) fifoErrors=(\d+) samples=(\d+)", line)
        if not result:
            continue
        stamp, accel, gyro, depth, errors, count = result.groups()
        if len(points) > 10:
            gravity = math.hypot(*map(float, accel.split(",")))
            rotation = math.hypot(*map(float, gyro.split(",")))
            if not (0.85 < gravity < 1.15 and rotation < 10):
                raise RuntimeError(f"Unexpected axes at rest: {line}")
        if int(errors):
            raise RuntimeError(f"FIFO drain failed: {line}")
        peak = max(peak, int(depth))
        points.append((int(stamp), int(count)))
    if len(points) < 20:
        raise RuntimeError(f"Cannot measure {name}")
    t, n = points[0]
    dt = points[-1][0] - t
    count = points[-1][1] - n
    hz = 1000*count/dt
    print(f"{name}: {count} samples over {dt} ms, {hz:.2f} Hz, peak {peak}, no FIFO errors")
    if abs(hz-target) > target*0.06 or peak < 2:
        raise RuntimeError("Unexpected rate or no multi-frame burst observed")


with serial.Serial(sys.argv[1], 115200, timeout=0.25, write_timeout=2) as port:
    time.sleep(4)
    port.reset_input_buffer()
    measure(port, "BMI270", 200)
    port.write(b"s")
    try:
        measure(port, "DSOW", 208)
    finally:
        port.write(b"s")
    measure(port, "BMI270", 200)
