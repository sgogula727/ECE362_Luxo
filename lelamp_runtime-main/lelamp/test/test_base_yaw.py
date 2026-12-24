"""Move ONLY the base_yaw servo (ID 1): turn left, turn right, return to start.

No other servo is touched. Works before or after calibration (uses raw units:
0-4095 = one full turn, ~11.4 units per degree).

Usage:
    uv run -m lelamp.test.test_base_yaw --port COM4
    uv run -m lelamp.test.test_base_yaw --port COM4 --degrees 30 --repeats 3
"""
import argparse
import time

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.feetech import FeetechMotorsBus

MOTOR_NAME = "base_yaw"
MOTOR_ID = 1
TICKS_PER_DEGREE = 4096 / 360


MAX_LOAD = 600  # Present_Load is 0-1000 (= 0-100% of max torque); stop above 60%


class ServoStrainError(Exception):
    pass


def read_load(bus: FeetechMotorsBus) -> int:
    raw = bus.read("Present_Load", MOTOR_NAME, normalize=False)
    return abs(raw) & 0x3FF  # bit 10 is direction; bits 0-9 are magnitude


def go_to(bus: FeetechMotorsBus, target: int, label: str) -> None:
    target = max(0, min(4095, target))
    bus.write("Goal_Position", MOTOR_NAME, target, normalize=False)

    # Wait until it arrives (or 2 seconds pass), watching how hard it is pushing
    start = time.time()
    pos = bus.read("Present_Position", MOTOR_NAME, normalize=False)
    peak_load = 0
    while time.time() - start < 2.0 and abs(pos - target) > 10:
        time.sleep(0.05)
        pos = bus.read("Present_Position", MOTOR_NAME, normalize=False)
        load = read_load(bus)
        peak_load = max(peak_load, load)
        if load > MAX_LOAD:
            # Stop pushing: hold where it is right now
            bus.write("Goal_Position", MOTOR_NAME, pos, normalize=False)
            raise ServoStrainError(
                f"{label}: load {load / 10:.0f}% at position {pos} (target {target}). "
                "The joint is blocked or stiff."
            )

    status = "OK" if abs(pos - target) <= 25 else "DID NOT REACH TARGET"
    print(f"  {label:<6} target={target:4d}  reached={pos:4d}  peak load={peak_load / 10:3.0f}%  -> {status}")


def safe_shutdown(bus: FeetechMotorsBus) -> None:
    """Turn torque off and close the port, even if the servo is reporting an error."""
    for _ in range(3):
        try:
            bus.disable_torque(MOTOR_NAME)
            break
        except Exception:
            time.sleep(0.1)
    try:
        bus.port_handler.closePort()
    except Exception:
        pass


def main():
    parser = argparse.ArgumentParser(description="Move only the base_yaw servo left and right")
    parser.add_argument("--port", required=True, help="Servo driver port, e.g. COM4")
    parser.add_argument("--degrees", type=float, default=20, help="How far to turn each way (default 20°)")
    parser.add_argument("--repeats", type=int, default=2, help="How many left-right cycles (default 2)")
    args = parser.parse_args()

    step = int(args.degrees * TICKS_PER_DEGREE)

    # Bus with only base_yaw registered, so no other servo can be commanded
    bus = FeetechMotorsBus(
        port=args.port,
        motors={MOTOR_NAME: Motor(MOTOR_ID, "sts3215", MotorNormMode.RANGE_M100_100)},
    )
    bus.connect(handshake=False)

    try:
        if bus.ping(MOTOR_NAME) is None:
            print(f"base_yaw (ID {MOTOR_ID}) did not respond on {args.port}. Check power and cable.")
            return

        start = bus.read("Present_Position", MOTOR_NAME, normalize=False)
        volts = bus.read("Present_Voltage", MOTOR_NAME, normalize=False) / 10
        print(f"base_yaw found. Start position={start}, voltage={volts:.1f}V")
        if volts < 6:
            print("WARNING: voltage is low. Is the power supply plugged into the driver?")

        # Hold the current position first so it doesn't jump, then enable torque
        bus.write("Acceleration", MOTOR_NAME, 20, normalize=False)
        bus.write("Goal_Position", MOTOR_NAME, start, normalize=False)
        bus.enable_torque(MOTOR_NAME)
        time.sleep(0.3)

        print(f"Turning ±{args.degrees:.0f}° for {args.repeats} cycle(s)...")
        for i in range(args.repeats):
            print(f"Cycle {i + 1}:")
            go_to(bus, start + step, "left")
            time.sleep(0.3)
            go_to(bus, start - step, "right")
            time.sleep(0.3)

        go_to(bus, start, "center")
        print("Done.")

    except KeyboardInterrupt:
        print("\nStopped.")
    except ServoStrainError as e:
        print(f"\nSTOPPED, servo straining. {e}")
        print("Turn base_yaw by hand with power off: it should rotate freely. Check for cables or parts in the way.")
    except RuntimeError as e:
        if "Overload" in str(e):
            print("\nSERVO OVERLOAD PROTECTION TRIPPED. The servo cut its own power because it was straining.")
            print("Fix: switch the power supply OFF for 5 seconds, then ON (this resets it).")
            print("Then check base_yaw turns freely by hand, and try again with a smaller --degrees.")
        else:
            raise
    finally:
        safe_shutdown(bus)
        print("Torque disabled, disconnected.")


if __name__ == "__main__":
    main()
