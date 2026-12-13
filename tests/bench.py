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
    # USB-JTAG can reset the board on open. Let the sketch start before 'i'.
    collect(port, 2)
    initial = collect(port, 3, b"i")
    check(initial, "BMI270 live READY")
    check(initial, "I2C ")
    # A front-button reset should settle into soft white without a motion cue.
    reset = collect(port, 3, b"r")
    check(reset, "live HOLD STILL rgb=0,50,12")
    check(reset, "live READY rgb=18,18,18")
    samples = [line for line in reset if "accGauge=" in line and "rotGauge=" in line]
    if not samples or not all("learned=0" in line for line in samples):
        raise RuntimeError("Expected live gauges and no learned direction at rest")
    if dsow:
        try:
            check(collect(port, 3, b"s"), "DSOW live READY rgb=18,18,18")
        finally:
            if any("DSOW live" in s for s in collect(port, 0.7)):
                check(collect(port, 3, b"s"), "BMI270 live READY")
    live = collect(port, 1, b"d")
    if any(" demo " in line for line in live):
        raise RuntimeError("Legacy demo command rearmed the startup sequence")
    check(live, "BMI270 live READY rgb=18,18,18")
    check(live, "learned=0")
    # The old direction setup command must not send us back into a wizard.
    settled = collect(port, 1, b"f")
    check(settled, "BMI270 live READY rgb=18,18,18")
    if any(" setup " in line or "MOVE_FORWARD" in line for line in settled):
        raise RuntimeError("Legacy direction prompt still active")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--dsow", action="store_true")
    args = parser.parse_args()
    with serial.Serial(args.port, 115200, timeout=0.25, write_timeout=2) as board:
        run(board, args.dsow)
