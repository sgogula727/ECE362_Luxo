"""Move base_yaw (ID 1) and base_pitch (ID 2) SIMULTANEOUSLY.

Both servos are daisy-chained on the same bus. Each frame (30 per second) one
sync_write packet sends both goal positions at once, following a smooth
ease-in/ease-out path, so both joints start and finish every move together.

Pattern (offsets from the start pose, in degrees):
    yaw +, pitch +   ->   yaw -, pitch +   ->   yaw -, pitch -   ->   yaw +, pitch -   ->   start
i.e. the lamp head traces a box shape.

Works before or after calibration (raw units: 0-4095 = one full turn).

Usage:
    uv run -m lelamp.test.test_yaw_pitch_together --port COM4
    uv run -m lelamp.test.test_yaw_pitch_together --port COM4 --yaw-degrees 30 --pitch-degrees 10 --repeats 3
"""
import argparse
import time

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

MOTORS = {"base_yaw": 1, "base_pitch": 2}
TICKS_PER_DEGREE = 4096 / 360
FPS = 30


class ServoStrainError(Exception):
    pass


def ease(t: float) -> float:
    """Smooth ease-in/ease-out curve, 0 -> 1."""
    return t * t * (3 - 2 * t)


def read_positions(bus) -> dict[str, int]:
    return bus.sync_read("Present_Position", list(MOTORS), normalize=False)


def read_loads(bus) -> dict[str, int]:
    # bits 0-9 = magnitude (0-1000 = 0-100%), bit 10 = direction
    raw = bus.sync_read("Present_Load", list(MOTORS), normalize=False)
    return {n: v & 0x3FF for n, v in raw.items()}


def move_together(bus, start: dict, end: dict, duration: float, label: str, max_load: int) -> None:
    """Move both servos from start to end along the same timeline."""
    frames = max(1, int(duration * FPS))
    peak = {n: 0 for n in MOTORS}

    for i in range(1, frames + 1):
        t0 = time.perf_counter()
        k = ease(i / frames)
        goal = {n: int(round(start[n] + (end[n] - start[n]) * k)) for n in MOTORS}
        goal = {n: max(0, min(4095, v)) for n, v in goal.items()}
        bus.sync_write("Goal_Position", goal, normalize=False)  # one packet -> both servos

        loads = read_loads(bus)
        for n, load in loads.items():
            peak[n] = max(peak[n], load)
            if load > max_load:
                bus.sync_write("Goal_Position", read_positions(bus), normalize=False)  # hold here
                raise ServoStrainError(f"{label}: {n} load {load / 10:.0f}%. Joint blocked, stiff, or arm too heavy.")

        sleep = 1 / FPS - (time.perf_counter() - t0)
        if sleep > 0:
            time.sleep(sleep)

    time.sleep(0.15)  # let them settle
    pos = read_positions(bus)
    parts = []
    for n in MOTORS:
        err = pos[n] - end[n]
        ok = "OK" if abs(err) <= 25 else "MISSED"
        parts.append(f"{n} {pos[n]:4d} (err {err:+3d}, peak {peak[n] / 10:3.0f}%) {ok}")
    print(f"  {label:<18} " + "  |  ".join(parts))


def safe_shutdown(bus):
    for name in MOTORS:
        for _ in range(3):
            try:
                bus.disable_torque(name)
                break
            except Exception:
                time.sleep(0.1)
    try:
        bus.port_handler.closePort()
    except Exception:
        pass


def main():
    parser = argparse.ArgumentParser(description="Move base_yaw and base_pitch at the same time")
    parser.add_argument("--port", required=True, help="Servo driver port, e.g. COM4")
    parser.add_argument("--yaw-degrees", type=float, default=20, help="base_yaw offset each way (default 20°)")
    parser.add_argument("--pitch-degrees", type=float, default=8, help="base_pitch offset each way (default 8°)")
    parser.add_argument("--duration", type=float, default=1.2, help="Seconds per move (default 1.2)")
    parser.add_argument("--repeats", type=int, default=2, help="How many times to trace the pattern (default 2)")
    parser.add_argument("--max-load", type=float, default=70,
                        help="Stop if a servo pushes harder than this %% of max torque (default 70)")
    args = parser.parse_args()

    max_load = int(args.max_load * 10)
    dy = int(args.yaw_degrees * TICKS_PER_DEGREE)
    dp = int(args.pitch_degrees * TICKS_PER_DEGREE)

    bus = FeetechMotorsBus(
        port=args.port,
        motors={n: Motor(i, "sts3215", MotorNormMode.RANGE_M100_100) for n, i in MOTORS.items()},
    )
    bus.connect(handshake=False)

    try:
        missing = [f"{n} (ID {i})" for n, i in MOTORS.items() if bus.ping(n) is None]
        if missing:
            print(f"Not responding on {args.port}: {', '.join(missing)}. Check power and the daisy-chain cable.")
            return

        home = read_positions(bus)
        for n in MOTORS:
            volts = bus.read("Present_Voltage", n, normalize=False) / 10
            print(f"{n:<11} ID {MOTORS[n]}  start={home[n]:4d}  voltage={volts:.1f}V")
            if volts < 6:
                print(f"  WARNING: {n} voltage is low. Is the power supply plugged into the driver?")

        # Hold current pose, then enable torque on both, so nothing jumps
        bus.sync_write("Goal_Position", home, normalize=False)
        for n in MOTORS:
            bus.write("Acceleration", n, 0, normalize=False)  # 0 = no extra ramp; our path is already smooth
            bus.enable_torque(n)
        time.sleep(0.3)

        y, p = home["base_yaw"], home["base_pitch"]
        poses = [
            ("yaw +  pitch +", {"base_yaw": y + dy, "base_pitch": p + dp}),
            ("yaw -  pitch +", {"base_yaw": y - dy, "base_pitch": p + dp}),
            ("yaw -  pitch -", {"base_yaw": y - dy, "base_pitch": p - dp}),
            ("yaw +  pitch -", {"base_yaw": y + dy, "base_pitch": p - dp}),
        ]

        print(f"\nMoving both together: yaw ±{args.yaw_degrees:.0f}°, pitch ±{args.pitch_degrees:.0f}°, "
              f"{args.duration:.1f}s per move, {args.repeats} cycle(s)")
        current = dict(home)
        for cycle in range(args.repeats):
            print(f"Cycle {cycle + 1}:")
            for label, target in poses:
                move_together(bus, current, target, args.duration, label, max_load)
                current = target

        move_together(bus, current, home, args.duration, "back to start", max_load)
        print("\nDone.")

    except KeyboardInterrupt:
        print("\nStopped.")
    except ServoStrainError as e:
        print(f"\nSTOPPED, servo straining. {e}")
        print("With power off, move that joint by hand: it should move freely. "
              "Try smaller --pitch-degrees or a longer --duration.")
    except RuntimeError as e:
        if "Overload" in str(e):
            print("\nSERVO OVERLOAD PROTECTION TRIPPED. Switch the power supply OFF for 5 s, then ON, "
                  "and check both joints move freely.")
        else:
            raise
    finally:
        safe_shutdown(bus)
        print("Torque disabled, disconnected.")


if __name__ == "__main__":
    main()
