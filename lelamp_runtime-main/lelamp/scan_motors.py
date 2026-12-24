"""Scan the servo driver for any Feetech servos, at every baud rate and both protocol versions.

Usage:
    uv run -m lelamp.scan_motors --port COM4
"""
import argparse

from lerobot.motors.feetech import FeetechMotorsBus

# Known Feetech model numbers (STS3215 = 777)
MODEL_NAMES = {777: "sts3215", 1284: "sts3250", 2825: "sm8512bl", 1029: "scs0009"}


def scan(port: str) -> None:
    found_any = False
    for protocol in (0,):  # STS-series servos use protocol 0; protocol 1 has no broadcast ping
        bus = FeetechMotorsBus(port, {}, protocol_version=protocol)
        bus._connect(handshake=False)
        try:
            for baudrate in bus.available_baudrates:
                bus.set_baudrate(baudrate)
                ids_models = bus.broadcast_ping()
                if ids_models:
                    found_any = True
                    for motor_id, model_nb in ids_models.items():
                        name = MODEL_NAMES.get(model_nb, "unknown model")
                        print(f"FOUND  protocol={protocol}  baudrate={baudrate}  id={motor_id}  model={model_nb} ({name})")
        finally:
            bus.port_handler.closePort()

    if not found_any:
        print(
            "No servos answered on any baud rate.\n"
            "Check: power supply plugged into the driver and switched on, servo cable fully seated\n"
            "on the driver's servo header (not the USB/UART pins), jumper set to 'A' (USB) on Waveshare boards."
        )


def main():
    parser = argparse.ArgumentParser(description="Scan the servo bus for connected Feetech servos")
    parser.add_argument("--port", type=str, required=True, help="Serial port of the servo driver (e.g. COM4)")
    args = parser.parse_args()
    scan(args.port)


if __name__ == "__main__":
    main()
