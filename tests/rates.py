"""Measure fresh IMU acquisitions via USB status counters on a Nesso with DSOW."""
import re
import sys
import time
import serial


def measure(port, name):
    points = []
    end = time.monotonic() + 8
    while time.monotonic() < end:
        line = port.readline().decode(errors="replace")
        result = re.search(r"^(\d+) " + name + r" live .*samples=(\d+)", line)
        if result:
            points.append(tuple(map(int, result.groups())))
    if len(points) < 20:
        raise RuntimeError(f"Cannot measure {name}")
    t, n = points[0]
    dt = points[-1][0] - t
    count = points[-1][1] - n
    print(f"{name}: {count} samples over {dt} ms, {1000*count/dt:.2f} Hz")


with serial.Serial(sys.argv[1], 115200, timeout=0.25, write_timeout=2) as port:
    time.sleep(4)
    port.reset_input_buffer()
    measure(port, "BMI270")
    port.write(b"s")
    try:
        measure(port, "DSOW")
    finally:
        port.write(b"s")
