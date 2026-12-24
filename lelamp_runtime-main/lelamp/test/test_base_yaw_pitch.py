"""Test base_yaw (ID 1) and base_pitch (ID 2) only.

Test 1: base_yaw alone   -> left, right, back to start
Test 2: base_pitch alone -> forward, back, back to start
Test 3: both together    -> move at the same time, back to start

No other servo is touched. Works before or after calibration (raw units:
0-4095 = one full turn, ~11.4 units per degree). Every move is watched: if a servo
pushes harder than --max-load it stops and holds instead of overloading.

Usage:
    uv run -m lelamp.test.test_base_yaw_pitch --port COM4
    uv run -m lelamp.test.test_base_yaw_pitch --port COM4 --yaw-degrees 30 --pitch-degrees 10
    uv run -m lelamp.test.test_base_yaw_pitch --port COM4 --only pitch
"""
import argparse
import time

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

MOTORS = {"base_yaw": 1, "base_pitch": 2}
TICKS_PER_DEGREE = 4096 / 360


class ServoStrainError(Exception):
    pass


def read_pos(bus, name):
    return bus.read("Present_Position", name, normalize=False)


def read_load(bus, name):
    # Present_Load: bits 0-9 = magnitude (0-1000 = 0-100%), bit 10 = direction
    return bus.read("Present_Load", name, normalize=False) & 0x3FF


def move(bus, targets: dict[str, int], label: str, max_load: int, timeout: float = 3.0) -> None:
    """Move one or more servos to raw targets at the same time, watching load."""
    targets = {n: max(0, min(4095, t)) for n, t in targets.items()}
    for name, target in targets.items():
        bus.write("Goal_Position", name, target, normalize=False)

    peak = {n: 0 for n in targets}
    pos = {n: read_pos(bus, n) for n in targets}
    start = time.time()
    while time.time() - start < timeout and any(abs(pos[n] - targets[n]) > 10 for n in targets):
        time.sleep(0.05)
        for name in targets:
            pos[name] = read_pos(bus, name)
            load = read_load(bus, name)
            peak[name] = max(peak[name], load)
            if load > max_load:
                # Stop every moving servo where it is
                for n in targets:
                    bus.write("Goal_Position", n, read_pos(bus, n), normalize=False)
                raise ServoStrainError(
                    f"{label}: {name} load {load / 10:.0f}% at position {pos[name]} "
                    f"(target {targets[name]}). Joint blocked, stiff, or arm too heavy."
                )

    for name in targets:
        err = pos[name] - targets[name]
        status = "OK" if abs(err) <= 25 else "DID NOT REACH TARGET"
        print(f"  {label:<14} {name:<11} target={targets[name]:4d}  reached={pos[name]:4d}  "
              f"peak load={peak[name] / 10:3.0f}%  -> {status}")


def test_single(bus, name, start, step, labels, max_load):
    print(f"\nTest: {name} alone (±{step / TICKS_PER_DEGREE:.0f}°)")
    move(bus, {name: start + step}, labels[0], max_load)
    time.sleep(0.3)
    move(bus, {name: start - step}, labels[1], max_load)
    time.sleep(0.3)
    move(bus, {name: start}, "return", max_load)


def test_together(bus, starts, steps, max_load):
    print("\nTest: base_yaw + base_pitch together")
    move(bus, {n: starts[n] + steps[n] for n in starts}, "both +", max_load)
    time.sleep(0.3)
    move(bus, {n: starts[n] - steps[n] for n in starts}, "both -", max_load)
    time.sleep(0.3)
    move(bus, dict(starts), "return", max_load)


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
    parser = argparse.ArgumentParser(description="Test base_yaw and base_pitch servos")
    parser.add_argument("--port", required=True, help="Servo driver port, e.g. COM4")
    parser.add_argument("--yaw-degrees", type=float, default=20, help="base_yaw turn each way (default 20°)")
    parser.add_argument("--pitch-degrees", type=float, default=8, help="base_pitch tilt each way (default 8°)")
    parser.add_argument("--max-load", type=float, default=70,
                        help="Stop if a servo pushes harder than this %% of max torque (default 70)")
    parser.add_argument("--only", choices=["yaw", "pitch", "both"],
                        help="Run only one test (default: all three)")
    args = parser.parse_args()

    max_load = int(args.max_load * 10)
    steps = {
        "base_yaw": int(args.yaw_degrees * TICKS_PER_DEGREE),
        "base_pitch": int(args.pitch_degrees * TICKS_PER_DEGREE),
    }

    bus = FeetechMotorsBus(
        port=args.port,
        motors={n: Motor(i, "sts3215", MotorNormMode.RANGE_M100_100) for n, i in MOTORS.items()},
    )
    bus.connect(handshake=False)

    try:
        missing = [f"{n} (ID {MOTORS[n]})" for n in MOTORS if bus.ping(n) is None]
        if missing:
            print(f"Not responding on {args.port}: {', '.join(missing)}. Check power and cables.")
            return

        starts = {}
        for name in MOTORS:
            starts[name] = read_pos(bus, name)
            volts = bus.read("Present_Voltage", name, normalize=False) / 10
            temp = bus.read("Present_Temperature", name, normalize=False)
            print(f"{name:<11} found. start={starts[name]:4d}  voltage={volts:.1f}V  temp={temp}°C")
            if volts < 6:
                print(f"  WARNING: {name} voltage is low. Is the power supply plugged into the driver?")

        # Hold current positions first so nothing jumps, then enable torque
        for name in MOTORS:
            bus.write("Acceleration", name, 20, normalize=False)
            bus.write("Goal_Position", name, starts[name], normalize=False)
            bus.enable_torque(name)
        time.sleep(0.3)

        if args.only in (None, "yaw"):
            test_single(bus, "base_yaw", starts["base_yaw"], steps["base_yaw"], ("left", "right"), max_load)
        if args.only in (None, "pitch"):
            test_single(bus, "base_pitch", starts["base_pitch"], steps["base_pitch"], ("tilt +", "tilt -"), max_load)
        if args.only in (None, "both"):
            test_together(bus, starts, steps, max_load)

        print("\nAll tests done.")

    except KeyboardInterrupt:
        print("\nStopped.")
    except ServoStrainError as e:
        print(f"\nSTOPPED, servo straining. {e}")
        print("With power off, move that joint by hand: it should move freely. "
              "For base_pitch, try a smaller --pitch-degrees or support the arm.")
    except RuntimeError as e:
        if "Overload" in str(e):
            print("\nSERVO OVERLOAD PROTECTION TRIPPED. A servo cut its own power because it was straining.")
            print("Fix: switch the power supply OFF for 5 seconds, then ON. Then check the joint moves freely.")
        else:
            raise
    finally:
        safe_shutdown(bus)
        print("Torque disabled, disconnected.")


if __name__ == "__main__":
    main()
