"""Test a single LeLamp servo.

Works before or after calibration: it uses raw servo units (0-4095 = one full turn,
~11.4 units per degree) and only moves a small step either side of where the servo
already is, then returns to the starting position.

Usage:
    uv run -m lelamp.test.test_servo --port COM4 --joint base_yaw
    uv run -m lelamp.test.test_servo --port COM4 --id 3 --step 200
    uv run -m lelamp.test.test_servo --port COM4 --joint wrist_pitch --watch   # torque off, live position
"""
import argparse
import time

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

JOINTS = {
    "base_yaw": 1,
    "base_pitch": 2,
    "elbow_pitch": 3,
    "wrist_pitch": 4,
}
TICKS_PER_DEGREE = 4096 / 360


def print_status(bus: FeetechMotorsBus, name: str) -> int:
    pos = bus.read("Present_Position", name, normalize=False)
    volts = bus.read("Present_Voltage", name, normalize=False) / 10
    temp = bus.read("Present_Temperature", name, normalize=False)
    load = bus.read("Present_Load", name, normalize=False)
    print(f"  position={pos:4d}  voltage={volts:4.1f}V  temp={temp}°C  load={load}")
    return pos


def move_and_wait(bus: FeetechMotorsBus, name: str, target: int, timeout: float = 2.0) -> int:
    target = max(0, min(4095, target))
    bus.write("Goal_Position", name, target, normalize=False)
    start = time.time()
    pos = bus.read("Present_Position", name, normalize=False)
    while time.time() - start < timeout:
        pos = bus.read("Present_Position", name, normalize=False)
        if abs(pos - target) <= 10:
            break
        time.sleep(0.05)
    error = pos - target
    result = "OK" if abs(error) <= 25 else "DID NOT REACH TARGET (blocked, limit, or low power?)"
    print(f"  target={target:4d}  reached={pos:4d}  error={error:+d}  -> {result}")
    return pos


def watch(bus: FeetechMotorsBus, name: str) -> None:
    bus.disable_torque(name)
    print("Torque OFF. Turn the joint by hand; position updates live. Ctrl+C to stop.")
    try:
        while True:
            pos = bus.read("Present_Position", name, normalize=False)
            print(f"\r  position={pos:4d}  ({pos / TICKS_PER_DEGREE:6.1f}°)   ", end="", flush=True)
            time.sleep(0.05)
    except KeyboardInterrupt:
        print()


def sweep(bus: FeetechMotorsBus, name: str, step: int) -> None:
    print("Status before moving:")
    start = print_status(bus, name)

    bus.write("Acceleration", name, 20, normalize=False)  # gentle acceleration
    bus.write("Goal_Position", name, start, normalize=False)  # hold current position, no jump
    bus.enable_torque(name)
    time.sleep(0.3)

    print(f"\nMoving ±{step} units (~{step / TICKS_PER_DEGREE:.0f}°) around the start position:")
    move_and_wait(bus, name, start + step)
    time.sleep(0.3)
    move_and_wait(bus, name, start - step)
    time.sleep(0.3)
    move_and_wait(bus, name, start)

    print("\nStatus after moving:")
    print_status(bus, name)


def main():
    parser = argparse.ArgumentParser(description="Test one LeLamp servo")
    parser.add_argument("--port", required=True, help="Servo driver port, e.g. COM4")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--joint", choices=JOINTS.keys(), help="Joint name")
    group.add_argument("--id", type=int, help="Servo ID (1-4, or any ID for a loose servo)")
    parser.add_argument("--step", type=int, default=150,
                        help="How far to move each way, in raw units (default 150 ≈ 13°)")
    parser.add_argument("--watch", action="store_true",
                        help="Don't move; turn torque off and show live position while you move it by hand")
    args = parser.parse_args()

    if args.joint:
        name, motor_id = args.joint, JOINTS[args.joint]
    else:
        motor_id = args.id
        name = next((j for j, i in JOINTS.items() if i == motor_id), f"servo_{motor_id}")

    bus = FeetechMotorsBus(
        port=args.port,
        motors={name: Motor(motor_id, "sts3215", MotorNormMode.RANGE_M100_100)},
    )
    bus.connect(handshake=False)

    try:
        if bus.ping(name) is None:
            print(f"Servo '{name}' (ID {motor_id}) did not respond on {args.port}. "
                  f"Check power, cable, and run `python -m lelamp.scan_motors --port {args.port}`.")
            return
        print(f"Found servo '{name}' (ID {motor_id}) on {args.port}\n")

        if args.watch:
            watch(bus, name)
        else:
            sweep(bus, name, args.step)
    except KeyboardInterrupt:
        print("\nStopped.")
    finally:
        bus.disconnect(disable_torque=True)
        print("Torque disabled, disconnected.")


if __name__ == "__main__":
    main()
