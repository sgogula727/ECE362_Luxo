"""Measure the numbers lamp_control.c needs (lamp_cal, HOME_DEG, SLEEP_DEG).

The servo driver must be plugged into THIS computer over USB (not driven by the
Proton) while this runs. Torque is switched off so you can move the lamp by hand.

Usage:
    uv run -m lelamp.calibrate_tracking --port COM4

Model angles used by lamp_control.c (all in degrees, seen from the lamp's side
with the lamp facing right):
    yaw   : 0 = facing forward, + = turned to the lamp's LEFT (counter-clockwise from above)
    base  : lower arm angle from horizontal-forward. 90 = straight up, + = up/back
    elbow : upper arm angle RELATIVE to the lower arm, + = rotates up (counter-clockwise)
    wrist : head angle RELATIVE to the upper arm, + = tilts up (counter-clockwise)
    head pitch = base + elbow + wrist   (0 = looking level, -90 = straight down)
"""
import argparse
import threading
import time

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

# TEMPORARY: the wrist_pitch servo (ID 4) is not connected. Set True when it is back.
# Must match HAS_WRIST in src/lamp_control.c.
HAS_WRIST = True
WRIST_FIXED_DEG = 0.0   # must match WRIST_FIXED_DEG in src/lamp_control.c

ALL_JOINTS = ["base_yaw", "base_pitch", "elbow_pitch", "wrist_pitch"]
SHORT = ["yaw", "base", "elbow", "wrist"]
ACTIVE = [0, 1, 2, 3] if HAS_WRIST else [0, 1, 2]       # indices of connected joints
JOINTS = [ALL_JOINTS[j] for j in ACTIVE]
TPD = 4096 / 360  # steps per degree

# Reference pose (model degrees). Any pose works if you type the real angles.
REF_DEFAULT = [0.0, 90.0, -90.0, 0.0]
REF_TEXT = [
    "  yaw   : head facing straight forward                      (0)",
    "  base  : lower arm pointing straight UP                     (90)",
    "  elbow : upper arm pointing straight FORWARD, level         (-90 relative to the lower arm)",
    "  wrist : head looking straight forward, level               (0 relative to the upper arm)",
]
POSITIVE_TEXT = [
    "turn the head to the lamp's LEFT (counter-clockwise seen from above)",
    "tilt the lower arm BACK / up (away from the desk in front)",
    "rotate the upper arm UP",
    "tilt the head UP",
]
MARGIN_DEG = 5.0  # pulled in from the recorded range, for safety


def read_raw(bus):
    """Raw positions as a 4-list (index = joint); missing wrist -> None."""
    vals = bus.sync_read("Present_Position", JOINTS, normalize=False)
    out = [None] * 4
    for j in ACTIVE:
        out[j] = int(vals[ALL_JOINTS[j]])
    return out


def servo_deg(raw):
    return 90.0 + (raw - 2048) / TPD  # same convention as servo_write_deg() in main.c


def ask_float(prompt, default):
    s = input(f"{prompt} [{default:g}]: ").strip()
    return float(s) if s else default


def main():
    ap = argparse.ArgumentParser(description="Calibrate the joints for lamp_control.c")
    ap.add_argument("--port", required=True, help="servo driver port, e.g. COM4")
    args = ap.parse_args()

    bus = FeetechMotorsBus(
        port=args.port,
        motors={ALL_JOINTS[j]: Motor(j + 1, "sts3215", MotorNormMode.RANGE_M100_100) for j in ACTIVE},
    )
    bus.connect()
    bus.disable_torque()
    print("Torque OFF - you can move the lamp by hand. Support it so it doesn't fall.")
    if not HAS_WRIST:
        print("(wrist_pitch skipped: HAS_WRIST = False)")
    print()

    offsets = [90.0] * 4
    signs = [1.0] * 4
    mins = [-100.0, 0, 0, -100.0]
    maxs = [100.0, 0, 0, 60.0]
    home = [0.0, 0, 0, WRIST_FIXED_DEG]
    sleep = [0.0, 0, 0, WRIST_FIXED_DEG]

    try:
        # 1) reference pose -> offsets
        print("STEP 1: put the lamp in the REFERENCE pose:")
        for j in ACTIVE:
            print(REF_TEXT[j])
        input("Press ENTER when it is there...")
        ref_raw = read_raw(bus)
        print("If a joint can't reach that exact pose, type the angle it is really at.")
        ref_model = list(REF_DEFAULT)
        for j in ACTIVE:
            ref_model[j] = ask_float(f"  {SHORT[j]} model angle", REF_DEFAULT[j])
        print(f"  raw positions: {[ref_raw[j] for j in ACTIVE]}\n")

        # 2) directions -> signs
        for n, j in enumerate(ACTIVE):
            while True:
                input(f"STEP 2.{n+1}: from the reference pose, {POSITIVE_TEXT[j]} by ~30 deg "
                      f"(move ONLY {ALL_JOINTS[j]}), then press ENTER...")
                d = read_raw(bus)[j] - ref_raw[j]
                if abs(d) >= 3 * TPD:
                    signs[j] = 1.0 if d > 0 else -1.0
                    print(f"  moved {d:+d} steps -> sign {signs[j]:+.0f}")
                    break
                print(f"  only moved {d:+d} steps; move it further and try again")
            input("  put that joint back to the reference pose and press ENTER...")

        for j in ACTIVE:
            offsets[j] = servo_deg(ref_raw[j]) - signs[j] * ref_model[j]

        def model(j, raw):
            return (servo_deg(raw) - offsets[j]) / signs[j]

        # 3) safe range
        print("\nSTEP 3: slowly move EVERY joint through the range it may SAFELY use")
        print("        (no hitting itself, the table or the cables). Press ENTER when done.")
        lo = list(ref_raw); hi = list(ref_raw)
        stop = threading.Event()

        def poll():
            while not stop.is_set():
                try:
                    r = read_raw(bus)
                    for j in ACTIVE:
                        lo[j] = min(lo[j], r[j]); hi[j] = max(hi[j], r[j])
                except Exception:
                    pass
                time.sleep(0.02)

        t = threading.Thread(target=poll, daemon=True); t.start()
        input(); stop.set(); t.join()
        for j in ACTIVE:
            a, b = sorted((model(j, lo[j]), model(j, hi[j])))
            if hi[j] - lo[j] > 3500:
                print(f"  WARNING: {ALL_JOINTS[j]} crossed the 0/4095 wrap point. Run "
                      f"'uv run -m lelamp.calibrate --id lelamp --port {args.port} --follower-only' "
                      f"first (it re-centres every servo), then run this again.")
            mins[j] = a + MARGIN_DEG; maxs[j] = b - MARGIN_DEG

        # 4) home + sleep poses
        input("\nSTEP 4: put the lamp in its HOME pose (looking at the desk where the finger "
              "will be), press ENTER...")
        r = read_raw(bus)
        for j in ACTIVE:
            home[j] = model(j, r[j])
        input("STEP 5: put the lamp in its SLEEP pose (folded, head down), press ENTER...")
        r = read_raw(bus)
        for j in ACTIVE:
            sleep[j] = model(j, r[j])
    finally:
        bus.disconnect(disable_torque=True)

    def arr(v):
        return ", ".join(f"{x:7.1f}f" for x in v)

    out = []
    out.append("/* ---- paste into src/lamp_control.c (replace the old values) ---- */")
    if not HAS_WRIST:
        out.append("/* wrist values are placeholders (HAS_WRIST = 0): re-run with the wrist connected */")
    out.append(f"static const float HOME_DEG[NJ]  = {{ {arr(home)} }};")
    out.append(f"static const float SLEEP_DEG[NJ] = {{ {arr(sleep)} }};")
    out.append("static const joint_cal_t lamp_cal[NJ] = {")
    out.append("    /* offset  sign    min      max  (model deg) */")
    for j in range(4):
        out.append(f"    {{ {offsets[j]:7.1f}f, {signs[j]:4.1f}f, {mins[j]:7.1f}f, {maxs[j]:7.1f}f }},  /* {SHORT[j]} */")
    out.append("};")
    text = "\n".join(out)
    print("\n" + text)
    for j in ACTIVE:
        if not (mins[j] <= home[j] <= maxs[j]) or not (mins[j] <= sleep[j] <= maxs[j]):
            print(f"WARNING: {SHORT[j]} home/sleep angle is outside its safe range - the lamp "
                  f"will clamp it. Redo step 3 covering that pose.")
    with open("tracking_calibration.txt", "w") as f:
        f.write(text + "\n")
    print("\nAlso saved to tracking_calibration.txt")


if __name__ == "__main__":
    main()
