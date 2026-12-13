"""Run with both IMUs at rest. Starts and ends on the Nesso's BMI270."""
import argparse
import time

import serial


def collect(port, seconds, command=b""):
    port.write(command)
    end = time.monotonic() + seconds
    lines = []
    while time.monotonic() < end:
        line = port.readline().decode("utf-8", errors="replace").strip()
        if line:
            lines.append(line)
    return lines


def check(lines, expected):
    match = next((line for line in lines if expected in line), None)
    if not match:
        raise RuntimeError(f"Missing {expected!r}. Last lines {lines[-3:]}")
    print(match)


def run(port, dsow):
    initial = collect(port, 3, b"i")
    check(initial, "BMI270 live READY")
    check(initial, "I2C ")
    if dsow:
        try:
            check(collect(port, 3, b"s"), "DSOW live READY")
        finally:
            if any("DSOW live" in s for s in collect(port, 0.7)):
                check(collect(port, 3, b"s"), "BMI270 live READY")
    live = collect(port, 1, b"d")
    if any(" demo " in line for line in live):
        raise RuntimeError("Legacy demo command rearmed the startup sequence")
    check(live, "BMI270 live READY rgb=0,0,0")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--dsow", action="store_true")
    args = parser.parse_args()
    with serial.Serial(args.port, 115200, timeout=0.25) as board:
        run(board, args.dsow)
