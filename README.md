# XIAO Vision Cam

Wi-Fi hotspot camera and USB camera for the **Seeed Studio XIAO Smart Vision AI Camera kit**:
a **Grove Vision AI V2** board (Himax WiseEye2 HX6538, OV5647 camera) with a **XIAO ESP32C3** plugged on top.

The XIAO makes its own Wi-Fi network. Join it from a phone or laptop and watch the camera in a browser,
with no router needed. You can also plug the XIAO into a PC and view the camera over USB with a Python script.

## What's in here

| Folder | What it is |
|---|---|
| `XIAO_C3_Hotspot_Cam/` | **Main sketch (tested).** Own code, no Seeed library. 640x480 at ~3 fps. |
| `XIAO_C3_Hotspot_Cam/usb_cam.py` | PC viewer over USB (uses the sketch's "BRIDGE" mode). |
| `XIAO_C3_Hotspot_Cam_SSCMA/` | **Same camera using Seeed's SSCMA library (compiled, not yet tested on the board).** Also draws the AI boxes. Default 480x480. |

Flash only one of the two sketches at a time. Both use the same hotspot name and address.

## Hardware

- Grove Vision AI V2 + OV5647 camera (as shipped in the kit)
- XIAO ESP32C3 plugged into the Grove board's XIAO socket (no wires)
- Link: UART at 921600 baud. XIAO D6 (TX) / D7 (RX) go to the Grove board's UART.
- The Grove board keeps Seeed's stock firmware (SSCMA, tested with 2025.01.02). Nothing is flashed to it.

## Using the hotspot camera

1. Flash one of the sketches (see *Build*).
2. Join the Wi-Fi network **`XIAO-Cam`** with password **`12345678`**. Change both at the top of the sketch.
3. Open **http://192.168.4.1**.

| Address | What you get |
|---|---|
| `http://192.168.4.1` | Page with the live picture |
| `http://192.168.4.1:81/stream` | Plain MJPEG stream for VLC, OpenCV, OBS and other apps |
| `http://192.168.4.1/jpg` | One still picture |
| `http://192.168.4.1/status` | fps, frame size, errors, free memory (JSON) |
| `http://192.168.4.1/info` | *(SSCMA sketch only)* class names of the AI model |

In the SSCMA sketch, `/jpg` also returns the AI boxes in an `X-Boxes` header, as
`[[cx,cy,w,h,score,class],...]` in picture pixels.

## Using the USB viewer

```
pip install pyserial opencv-python numpy
python XIAO_C3_Hotspot_Cam/usb_cam.py              # 640x480
python XIAO_C3_Hotspot_Cam/usb_cam.py --res 240    # 240 / 480 / 640
python XIAO_C3_Hotspot_Cam/usb_cam.py --port COM5  # if the XIAO is not found automatically
```

Keys: **S** saves a snapshot (to `~/Pictures/XIAO-Cam`), **1/2/3** switch to 240/480/640, **Q** or **Esc** quits.
`--virtualcam` also feeds OBS Virtual Camera (needs `pip install pyvirtualcam` and OBS; not tested).

The script sends `BRIDGE`, and the XIAO then passes bytes straight through to the Grove board.
3 seconds after the script closes, the XIAO goes back to hotspot mode by itself.

## Build

- Arduino IDE 2.x, ESP32 core **2.0.17**, board **XIAO_ESP32C3**, *USB CDC On Boot: Enabled*.
- `XIAO_C3_Hotspot_Cam` needs no extra libraries.
- `XIAO_C3_Hotspot_Cam_SSCMA` needs **Seeed_Arduino_SSCMA** (1.0.3) and **ArduinoJson** (7.x).

Command line, using the Arduino IDE's bundled `arduino-cli`:

```
arduino-cli compile --fqbn esp32:esp32:XIAO_ESP32C3 XIAO_C3_Hotspot_Cam
arduino-cli upload  --fqbn esp32:esp32:XIAO_ESP32C3 -p COM5 XIAO_C3_Hotspot_Cam
```

## Why there are two sketches

Seeed's library keeps several copies of every picture while it works: its 32 KB receive buffer,
a JSON copy, its own `String`, and the `String` that `last_image()` returns. At 640x480 that comes to about
100 KB per frame on a board with ~300 KB of RAM, which it also shares with Wi-Fi. The main sketch reads the UART itself,
decodes the base64 JPEG **in place** in one buffer, and reserves all buffers at start-up. That's why it runs
640x480 reliably (measured: ~3.1 fps, ~18.5 KB frames, 0 errors, ~80 KB heap free).

The SSCMA sketch is the "library way". It also gets the AI results (boxes, labels, scores), but it **needs a model
loaded on the Grove board** (from SenseCraft AI), because the library only gives pictures together with AI results.
On a XIAO ESP32**S3** the library has room to spare.

## Limits of this camera (with Seeed's firmware)

- Picture sizes are fixed at **240x240, 480x480 and 640x480** (`AT+SENSOR=1,1,<0|1|2>`).
  640x480 is the full view: the sensor runs 1296x972 binned and is scaled down.
  480/240 are centre crops. There's no 1600x1200 mode, despite some web pages claiming one.
  Source: `porting/himax/we2/el_camera_we2.cpp` in [SSCMA-Micro](https://github.com/Seeed-Studio/SSCMA-Micro) (branch `1.0.x`).
- Speed is capped by the 921600-baud UART (~50-57 KB/s of JPEG after base64), so Wi-Fi vs USB
  makes no difference, and 5 GHz Wi-Fi wouldn't help (the C3 is 2.4 GHz only anyway).
- The camera pads each JPEG with ~33 zero bytes after the `FF D9` end marker. Both sketches trim them.
- Bigger pictures (1280x960) need custom Himax firmware on the Grove board. Full 5 MP needs a Raspberry Pi.

## References

- Seeed web-camera example (needs an ESP32S3 for its full buffers):
  [Seeed_Arduino_SSCMA `examples/camera_web_server`](https://github.com/Seeed-Studio/Seeed_Arduino_SSCMA)
  and the [Seeed wiki guide](https://wiki.seeedstudio.com/grove_vision_ai_v2_webcamera/)
- [AT command guide for Grove Vision AI V2](https://wiki.seeedstudio.com/grove_vision_ai_v2_at/)
- ESP32 MJPEG server pattern: [arduino-esp32 `CameraWebServer`](https://github.com/espressif/arduino-esp32)
- Grove board firmware source: [SSCMA-Micro](https://github.com/Seeed-Studio/SSCMA-Micro)
- Himax SDK for custom Grove firmware: [Seeed_Grove_Vision_AI_Module_V2](https://github.com/HimaxWiseEyePlus/Seeed_Grove_Vision_AI_Module_V2)
