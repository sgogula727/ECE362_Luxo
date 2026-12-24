import argparse

from .follower import LeLampFollower, LeLampFollowerConfig


def turn_off(port: str, lamp_id: str):
    """Connect to the servos and disconnect again, which disables torque so the lamp goes limp."""
    robot_config = LeLampFollowerConfig(port=port, id=lamp_id)
    robot = LeLampFollower(robot_config)

    try:
        print(f"Connecting to robot on port {port} with ID {lamp_id}...")
        robot.connect(calibrate=False)
        print("Robot connected successfully")
    except Exception as e:
        print(f"Error during turn off: {e}")
    finally:
        if robot.is_connected:
            print("Disabling torque and disconnecting...")
            robot.disconnect()
            print("Robot disconnected, servos are now free to move by hand")


def main():
    parser = argparse.ArgumentParser(description="Disable servo torque and disconnect LeLamp")
    parser.add_argument('--id', type=str, required=True, help='ID of the lamp')
    parser.add_argument('--port', type=str, required=True, help='Serial port for the lamp (e.g. COM3)')
    args = parser.parse_args()

    turn_off(args.port, args.id)


if __name__ == "__main__":
    main()
