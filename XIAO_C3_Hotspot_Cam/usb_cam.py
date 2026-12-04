"""
USB camera viewer for XIAO ESP32C3 + Grove Vision AI V2.

Plug the XIAO into the PC with USB and run:
    python usb_cam.py                 # 640x480 (the highest the camera board offers)
    python usb_cam.py --res 480       # 480x480
    python usb_cam.py --res 240       # 240x240 (fastest)
    python usb_cam.py --virtualcam    # also show it as a webcam in Zoom/Teams/OBS/browser
    python usb_cam.py --port COM5     # if the XIAO is not found automatically

Keys in the window:  S = save snapshot,  1/2/3 = 240 / 480 / 640,  Q or Esc = quit.

How it works: the script sends "BRIDGE" to the XIAO (sketch XIAO_C3_Hotspot_Cam),
which then passes bytes straight through to the Grove Vision AI V2. The script
asks for pictures with "AT+SAMPLE=1" and decodes the base64 JPEG itself, so the
picture size is not limited by the XIAO's memory. When the script closes, the
XIAO goes back to hotspot mode by itself after 3 seconds.

Needs:  pip install pyserial opencv-python numpy
Optional for --virtualcam:  pip install pyvirtualcam  (and OBS Studio installed once,
which provides the "OBS Virtual Camera" device that pyvirtualcam feeds).
"""

import argparse
import base64
import json
import os
import sys
import time
from datetime import datetime

import cv2
import numpy as np
import serial
from serial.tools import list_ports

RES_OPTS = {240: 0, 480: 1, 640: 2}          # camera board option ids (from AT+SENSORS?)
OPT_NAMES = {0: "240x240", 1: "480x480", 2: "640x480"}
ESPRESSIF_VID = 0x303A


def find_port():
    for p in list_ports.comports():
        if p.vid == ESPRESSIF_VID:
            return p.device
    return None


class VisionCam:
    def __init__(self, port):
        self.ser = serial.Serial(port, 115200, timeout=0.05)   # baud is ignored by USB CDC
        self.ser.dtr = True
        self.rx = bytearray()
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        # The XIAO may be printing hotspot status lines; keep asking until it answers.
        t0 = time.time()
        buf = b""
        while time.time() - t0 < 6:
            self.ser.write(b"BRIDGE\n")
            t1 = time.time()
            while time.time() - t1 < 0.5:
                buf += self.ser.read(4096)
                if b"BRIDGE OK" in buf:
                    break
            if b"BRIDGE OK" in buf:
                break
        if b"BRIDGE OK" not in buf:
            raise RuntimeError("The XIAO did not answer. Is the XIAO_C3_Hotspot_Cam sketch uploaded?")
        time.sleep(0.15)
        self.ser.reset_input_buffer()

    def _send(self, cmd):
        self.ser.write(cmd.encode() + b"\r\n")

    def _wait(self, name, typ, timeout=3.0):
        """Return the next JSON message with this name/type, or None on timeout."""
        t = time.time()
        while time.time() - t < timeout:
            self.rx += self.ser.read(65536)
            while True:
                end = self.rx.find(b"}\n")
                if end < 0:
                    break
                start = self.rx.rfind(b"\r{", 0, end)
                raw = bytes(self.rx[start + 1:end + 1]) if start >= 0 else None
                del self.rx[:end + 2]
                if raw is None:
                    continue
                try:
                    msg = json.loads(raw)
                except ValueError:
                    continue
                if msg.get("name") == name and msg.get("type") == typ:
                    return msg
            if len(self.rx) > 4 * 1024 * 1024:      # garbage protection
                self.rx.clear()
        return None

    def set_resolution(self, opt):
        self._send(f"AT+SENSOR=1,1,{opt}")
        msg = self._wait("SENSOR", 0)
        time.sleep(0.3)                              # let auto-exposure settle
        return msg is not None and msg.get("code") == 0

    def grab_jpeg(self):
        self._send("AT+SAMPLE=1")
        msg = self._wait("SAMPLE", 1)
        if not msg or "image" not in msg.get("data", {}):
            return None
        return base64.b64decode(msg["data"]["image"])

    def close(self):
        try:
            self._send("AT+BREAK")                   # the XIAO restores its hotspot size itself
            time.sleep(0.1)
        finally:
            self.ser.close()


def main():
    ap = argparse.ArgumentParser(description="XIAO + Grove Vision AI V2 USB camera")
    ap.add_argument("--port", help="serial port of the XIAO, e.g. COM5 (auto-detected)")
    ap.add_argument("--res", type=int, choices=sorted(RES_OPTS), default=640, help="picture size (default 640)")
    ap.add_argument("--scale", type=float, default=1.5, help="window zoom (default 1.5)")
    ap.add_argument("--virtualcam", action="store_true", help="also send frames to OBS Virtual Camera")
    ap.add_argument("--outdir", default=os.path.join(os.path.expanduser("~"), "Pictures", "XIAO-Cam"),
                    help="where snapshots are saved")
    args = ap.parse_args()

    port = args.port or find_port()
    if not port:
        sys.exit("XIAO not found. Plug it in, or pass --port COMx.")
    print(f"Connecting to XIAO on {port} ...")
    cam = VisionCam(port)

    opt = RES_OPTS[args.res]
    if not cam.set_resolution(opt):
        print("Warning: camera did not confirm the resolution change.")
    print(f"Camera at {OPT_NAMES[opt]}.  Keys: S snapshot, 1/2/3 = 240/480/640, Q quit")

    vcam = None
    vcam_size = None
    if args.virtualcam:
        try:
            import pyvirtualcam  # noqa: F401
        except ImportError:
            print("pyvirtualcam is not installed: pip install pyvirtualcam  (and install OBS Studio once)")
            args.virtualcam = False

    win = "XIAO Vision Cam (USB)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    frames, t_fps, fps, fails = 0, time.time(), 0.0, 0
    try:
        while True:
            jpg = cam.grab_jpeg()
            if jpg is None:
                fails += 1
                if fails % 5 == 0:
                    print("No picture from the camera board, retrying ...")
                    cam._send("AT+BREAK")
                if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                    break
                continue
            fails = 0
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            h, w = img.shape[:2]

            frames += 1
            now = time.time()
            if now - t_fps >= 1.0:
                fps = frames / (now - t_fps)
                frames, t_fps = 0, now

            if args.virtualcam:
                import pyvirtualcam
                if vcam_size != (w, h):
                    if vcam:
                        vcam.close()
                    vcam = pyvirtualcam.Camera(width=w, height=h, fps=10)
                    vcam_size = (w, h)
                    print(f"Virtual camera: {vcam.device} ({w}x{h})")
                vcam.send(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))

            view = cv2.resize(img, None, fx=args.scale, fy=args.scale, interpolation=cv2.INTER_LINEAR)
            label = f"{w}x{h}  {fps:.1f} fps  {len(jpg) // 1024} KB"
            cv2.putText(view, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(view, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow(win, view)

            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in (ord("s"), ord("S")):
                os.makedirs(args.outdir, exist_ok=True)
                path = os.path.join(args.outdir, datetime.now().strftime("xiao_%Y%m%d_%H%M%S.jpg"))
                with open(path, "wb") as f:
                    f.write(jpg)                   # the original JPEG, not the zoomed view
                print("Saved", path)
            if key in (ord("1"), ord("2"), ord("3")):
                opt = key - ord("1")
                cam.set_resolution(opt)
                print("Camera at", OPT_NAMES[opt])
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        if vcam:
            vcam.close()
        cam.close()
        print("Closed. The XIAO returns to hotspot mode in about 3 seconds.")


if __name__ == "__main__":
    main()
