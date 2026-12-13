"""Compare a synthetic pull-away and two decelerations at four rates."""
import csv
import math
import subprocess
import sys
import tempfile
from pathlib import Path


def generate(path, hz):
    with path.open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow("phone_ms,link,segment,sensor_us,elapsed_us,seq,missing,interval_us,sensor,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,state,learned,demo,forward_g".split(","))
        last = 0
        for n in range(10*hz):
            us = round(n * 1000000 / hz)
            x = 0
            if 2000000 <= us < 2500000:
                x = .13
            if 3800000 <= us < 4100000 or 5800000 <= us < 5900000:
                x = -.16
            y = yaw_rate = 0
            if 7000000 <= us < 7600000:
                t = (us-7000000)/1000000
                yaw_rate = 120
                yaw = math.radians(t*yaw_rate)
                side = .14 if t < .24 else -.14 if t >= .36 else 0
                x, y = side*math.sin(yaw), side*math.cos(yaw)
            if 8500000 <= us < 9100000:
                yaw_rate = -120
            writer.writerow([us // 1000, 1, 0, us, us, n, 0, us-last,
                             "BMI270" if hz == 200 else "LSM6DSOW",
                             x, y, 1, 0, 0, yaw_rate, "Ready", 0, 0, 0])
            last = us


with tempfile.TemporaryDirectory() as tmp:
    source = Path(tmp) / "test.csv"
    for rate in (200, 208):
        generate(source, rate)
        result = subprocess.check_output([sys.argv[1], str(source)], text=True)
        rows = list(csv.DictReader(result.splitlines()))
        for hz in ("0", "100", "50", "20"):
            changes = [r for r in rows if r["hz_or_0_for_native"] == hz]
            accel = [int(r["timeline_us"]) for r in changes if r["state"] == "accel"]
            brake = [int(r["timeline_us"]) for r in changes if r["state"] == "brake"]
            turn = [int(r["timeline_us"]) for r in changes if r["state"] == "turn"]
            print(rate, "->", hz if hz != "0" else "native", "accel", accel, "brake", brake, "turn", turn)
            assert accel and 2000000 < accel[0] < 2500000
            assert brake and 3800000 < brake[0] < 4200000
            assert len(turn) == 1 and 7600000 < turn[0] < 8500000
            assert changes[-1]["state"] == "ready"
