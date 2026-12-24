"""
OV7670 camera viewer for the Proton (display only: all processing runs on the board).

Install:  pip install pyserial numpy opencv-python
Run:      python tools/viewer.py COM5     (the debugger's port)
Close the PlatformIO Serial Monitor first.

Keys:  q = quit
       + / - = brighter / darker (on the PC side)
       c = swap U/V (if red and blue look swapped)
       p = save a PNG snapshot
"""
import sys
import time
import serial
import numpy as np
import cv2

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"   # check Device Manager: it can change (e.g. COM4)
BAUD = 3000000                # must match CAM_BAUD in include/config.h
SCALE = 4                     # window size multiplier (160x120 -> 640x480)
ROTATE = None   # display only; None = as the camera sends it
MAGIC = b"\xAA\x55\xAA\x55"
# mode byte -> (width, height, bytes)
MODES = {0: (160, 120, 160 * 120),                    # 160x120 grayscale
         1: (160, 120, 160 * 120 + 80 * 60 * 2),      # 160x120 color
         2: (320, 240, 320 * 240),                    # 320x240 grayscale
         3: (96, 96, 96 * 96),                        # 96x96 ML input
         4: None,                                     # size sent in the next 2 bytes
         5: (160, 120, 160 * 120 // 2)}               # 160x120, 4 bits/pixel

ser = serial.Serial(PORT, BAUD, timeout=0.1)
ser.dtr = True                # tells the Proton the viewer is connected
buf = b""
gain = 1.0
swap_uv = False
shot = 0
t_last = time.time()
fps = 0.0
print(f"Listening on {PORT} at {BAUD} baud ... (q to quit)")
WIN = "OV7670 (q quit, +/- bright, c swap color, p save)"
got_frame = False
got_bytes = 0
t_start = time.time()
t_hint = t_start


def waiting_screen():
    # Shown until the first picture arrives, so the window opens right away
    global t_hint
    img = np.zeros((120 * SCALE, 160 * SCALE, 3), np.uint8)
    secs = time.time() - t_start
    cv2.putText(img, f"waiting for pictures... {secs:.0f} s", (20, 220),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    cv2.putText(img, f"bytes from board: {got_bytes}", (20, 260),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)
    cv2.imshow(WIN, img)
    if cv2.waitKey(1) & 0xFF == ord("q"):
        raise SystemExit
    if time.time() - t_hint > 5:
        t_hint = time.time()
        if got_bytes == 0:
            print(f"(no bytes from the board after {secs:.0f} s: press the Proton's reset, "
                  "check GP0/GP1 to the debugger, or the COM port)")
        else:
            print(f"(text but no pictures after {secs:.0f} s: see the [board] lines above)")


def read_exact(n):
    global buf
    while len(buf) < n:
        buf += ser.read(n - len(buf))
        if not got_frame:
            waiting_screen()
    data, buf = buf[:n], buf[n:]
    return data


def yuv_to_bgr(y, u, v, W, H):
    # full-range BT.601 (camera set to 0-255 output)
    y = y.astype(np.float32)
    u = cv2.resize(u, (W, H), interpolation=cv2.INTER_LINEAR).astype(np.float32) - 128
    v = cv2.resize(v, (W, H), interpolation=cv2.INTER_LINEAR).astype(np.float32) - 128
    r = y + 1.402 * v
    g = y - 0.344 * u - 0.714 * v
    b = y + 1.772 * u
    return np.dstack([b, g, r])


while True:
    d = ser.read(max(1, ser.in_waiting))
    got_bytes += len(d)
    buf += d
    if not got_frame:
        waiting_screen()
    i = buf.find(MAGIC)
    if i < 0:
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            txt = line.decode(errors="ignore").strip()
            if txt:
                print("[board]", txt)
        buf = buf[-3:] if len(buf) > 3 else buf
        continue

    buf = buf[i + len(MAGIC):]
    mode = read_exact(1)[0]
    if mode not in MODES:
        continue
    if mode == 4:
        W, H = read_exact(2)
        nbytes = W * H
    else:
        W, H, nbytes = MODES[mode]
    raw = np.frombuffer(read_exact(nbytes), dtype=np.uint8)
    if not got_frame:
        got_frame = True
        print(f"first picture after {time.time() - t_start:.1f} s")

    if mode == 5:                                     # unpack 2 pixels per byte
        px = np.empty(W * H, dtype=np.uint8)
        px[0::2] = (raw >> 4) * 17
        px[1::2] = (raw & 0x0F) * 17
        raw = px
    y = raw[:W * H].reshape(H, W)
    if mode == 1:
        q = (W // 2) * (H // 2)
        u = raw[W * H:W * H + q].reshape(H // 2, W // 2)
        v = raw[W * H + q:].reshape(H // 2, W // 2)
        if swap_uv:
            u, v = v, u
        img = yuv_to_bgr(y, u, v, W, H)
    else:
        img = y.astype(np.float32)

    img = np.clip(img * gain, 0, 255).astype(np.uint8)
    if ROTATE is not None:
        img = cv2.rotate(img, ROTATE)
    big = cv2.resize(img, (img.shape[1] * SCALE, img.shape[0] * SCALE), interpolation=cv2.INTER_LINEAR)

    now = time.time()
    fps = 0.8 * fps + 0.2 / max(now - t_last, 1e-6)
    t_last = now
    cv2.putText(big, f"{fps:.1f} fps  x{gain:.1f}", (5, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    cv2.imshow(WIN, big)

    key = cv2.waitKey(1) & 0xFF
    if key == ord("q"):
        break
    if key in (ord("+"), ord("=")):
        gain = min(gain + 0.1, 3.0)
    if key == ord("-"):
        gain = max(gain - 0.1, 0.3)
    if key == ord("c"):
        swap_uv = not swap_uv
    if key == ord("p"):
        name = f"frame_{shot}.png"
        cv2.imwrite(name, big)
        print("saved", name)
        shot += 1

ser.close()
cv2.destroyAllWindows()