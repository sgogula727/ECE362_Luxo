"""Read (only) the position limits stored INSIDE each servo, plus where it is now.

Why: the Proton can command any position 0-4095, but an STS3215 refuses to go past the
Min/Max_Position_Limit stored in its own memory (set by lelamp.calibrate). If the lamp
won't move past some angle no matter what lamp_control.c says, this shows whether the
servo's own limit is the reason.

Driver on USB (jumper B, GP24 unplugged), servo power on:
    uv run -m lelamp.servo_limits --port COM4

Nothing is written to the servos. Torque is left as it is.
"""
import argparse

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

JOINTS = ["base_yaw", "base_pitch", "elbow_pitch", "wrist_pitch"]

# Positions lamp_control.c (main, Dec 9) sends for HOME, raw 0-4095:
#   raw = 2048 + (servo_deg - 90) * 4096/360,  servo_deg = offset + sign * model_deg
CAL = {"base_yaw": (89.0, -1.0), "base_pitch": (181.7, -1.0),
       "elbow_pitch": (57.7, -1.0), "wrist_pitch": (38.7, 1.0)}
HOME = {"base_yaw": -2.4, "base_pitch": 111.1, "elbow_pitch": -67.6, "wrist_pitch": 3.0}


def raw_of(joint, model_deg):
    off, sign = CAL[joint]
    return round(2048 + (off + sign * model_deg - 90.0) * 4096 / 360)


def main():
    ap = argparse.ArgumentParser(description="Read the servos' own position limits")
    ap.add_argument("--port", required=True, help="servo driver port, e.g. COM4")
    args = ap.parse_args()

    bus = FeetechMotorsBus(
        port=args.port,
        motors={name: Motor(i + 1, "sts3215", MotorNormMode.RANGE_M100_100) for i, name in enumerate(JOINTS)},
    )
    bus.connect()
    try:
        print(f"{'joint':12s} {'ID':>2s} {'min':>5s} {'max':>5s} {'now':>5s} {'HOME sent':>9s}")
        for i, j in enumerate(JOINTS):
            lo = int(bus.read("Min_Position_Limit", j, normalize=False))
            hi = int(bus.read("Max_Position_Limit", j, normalize=False))
            now = int(bus.read("Present_Position", j, normalize=False))
            want = raw_of(j, HOME[j])
            note = "" if lo <= want <= hi else "   <-- HOME is OUTSIDE this servo's own limit: it stops at the limit"
            print(f"{j:12s} {i + 1:2d} {lo:5d} {hi:5d} {now:5d} {want:9d}{note}")
        print("\n(min = max = 0 means no limit is stored.)")
    finally:
        bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    main()
