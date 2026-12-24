# Archive

Older versions kept for reference. None of these are built.

| File | What it was |
|---|---|
| `camera_test_main.c.bak` | first camera-only bring-up program (now `tests/test_camera.c`) |
| `main_step_controller.c.bak` | earlier lamp with a simple step-and-look controller (before `lamp_control.c`) |
| `main_team_before_lockon.c.bak` | team version before the lock-on / following state machine |
| `touch_board_main.c` | program for a separate touch-pad board (CAP1203 + LEDs) that sent on/off to the Proton. The touch pads now connect to the Proton directly (`src/i2c_touch.c`); set `LAMP_SIGNAL 1` in `include/config.h` to use a separate board again |
