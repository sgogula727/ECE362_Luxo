"""
Collect training photos from the OV7670 for Edge Impulse.

Before running: in include/config.h set COLLECT_MODE 1, then upload.
Install:  pip install pyserial numpy opencv-python
Run:      python tools/capture.py COM5  (close the PlatformIO Serial Monitor first)

Keys:  SPACE = start / stop auto-saving (one photo every 0.3 s)
       s     = save one photo now
       r / g = lamp light red / green   (the two colors used at the demo)
       w / o = lamp light white / off
       q     = quit

After a light change the camera re-adjusts its brightness for ~1 s;
auto-saving pauses during that time.

Photos are saved at the camera's real size (160x120 grayscale, nothing drawn on them)
into  ml/dataset/  and named by light color, e.g.  img_0042_red.png
"""
import os
import sys
import time
import serial
import numpy as np
import cv2

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"
BAUD = 3000000                  # must match CAM_BAUD in include/config.h
MAGIC = b"\xAA\x55\xAA\x55"
W, H = 160, 120
EVERY = 0.3                     # seconds between auto-saved photos
SETTLE = 1.5                    # seconds to wait after a light change
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "ml", "dataset")
# Window only: photos are SAVED as the board sees them (not rotated), because the
# ML model on the board gets the unrotated picture. None = show unrotated too.
ROTATE = None
LIGHTS = {ord("r"): "red", ord("g"): "green", ord("w"): "white", ord("o"): "off"}

os.makedirs(OUT, exist_ok=True)
existing = [f for f in os.listdir(OUT) if f.endswith(".png")]
# continue after the highest number, so deleting bad photos never causes overwrites
nums = [int(f[4:8]) for f in existing if f.startswith("img_") and f[4:8].isdigit()]
count = max(nums) + 1 if nums else 0
per_light = {name: sum(name in f for f in existing) for name in LIGHTS.values()}

ser = serial.Serial(PORT, BAUD, timeout=2)
ser.dtr = True
buf = b""
auto = False
t_save = 0.0
light = "green"                 # COLLECT_MODE starts with the light green
t_light = time.time()
print(f"Listening on {PORT}. SPACE auto, s save, r/g/w/o light, q quit")


def read_exact(n):
    global buf
    while len(buf) < n:
        buf += ser.read(n - len(buf))
    data, buf = buf[:n], buf[n:]
    return data


while True:
    buf += ser.read(max(1, ser.in_waiting))
    i = buf.find(MAGIC)
    if i < 0:
        buf = buf[-3:]
        continue
    buf = buf[i + len(MAGIC):]
    mode = read_exact(1)[0]
    if mode == 0:                                   # 160x120, 8 bits/pixel
        img = np.frombuffer(read_exact(W * H), np.uint8).reshape(H, W)
    elif mode == 5:                                 # 160x120, 4 bits/pixel
        raw = np.frombuffer(read_exact(W * H // 2), np.uint8)
        px = np.empty(W * H, np.uint8)
        px[0::2] = (raw >> 4) * 17
        px[1::2] = (raw & 0x0F) * 17
        img = px.reshape(H, W)
    else:
        continue

    now = time.time()
    key = cv2.waitKey(1) & 0xFF
    settling = now - t_light < SETTLE

    if key in LIGHTS and LIGHTS[key] != light:
        ser.write(bytes([key]))                     # tell the board to change the light
        light = LIGHTS[key]
        t_light = now
        settling = True

    save = key == ord("s") or (auto and not settling and now - t_save >= EVERY)
    if save:
        name = os.path.join(OUT, f"img_{count:04d}_{light}.png")
        cv2.imwrite(name, img)                      # clean, full-resolution photo
        count += 1
        per_light[light] += 1
        print("saved", name)
        t_save = now

    view = cv2.rotate(img, ROTATE) if ROTATE is not None else img
    show = cv2.cvtColor(cv2.resize(view, (view.shape[1] * 4, view.shape[0] * 4)), cv2.COLOR_GRAY2BGR)
    status = "SETTLING..." if settling else ("AUTO ON" if auto else "auto off")
    cv2.putText(show, f"{sum(per_light.values())} saved   light: {light}   {status}", (5, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255) if auto else (0, 255, 0), 2)
    counts = "  ".join(f"{k}:{v}" for k, v in per_light.items())
    cv2.putText(show, counts, (5, show.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
    cv2.imshow("capture (SPACE auto, s save, r/g/w/o light, q quit)", show)

    if key == ord("q"):
        break
    if key == ord(" "):
        auto = not auto

ser.close()
cv2.destroyAllWindows()
