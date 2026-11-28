# V4L2 Camera Viewer

A single-file Python tool for viewing a USB camera (UVC / USB 2.0 / USB 3.x) on Linux, with a live control panel next to the video.

The tool talks to the camera through the V4L2 kernel API (`ioctl`). It reads everything the camera reports about itself: formats, resolutions, frame rates and every control. From that it builds the control panel automatically, so it works with any V4L2 camera without per-model configuration.

<!-- Add a screenshot: save it as docs/screenshot.png and uncomment the next line -->
<!-- ![screenshot](docs/screenshot.png) -->

## Features

- **Device discovery**: reads the driver, card name, bus info, all pixel formats (MJPG, YUYV, NV12, …), resolutions and frame rates directly from the device.
- **Live video**: the image scales to the window size while keeping its aspect ratio. The status bar shows the negotiated mode and the frame rate actually received.
- **Automatic control panel**, built from whatever controls the camera reports:
  - integer controls (Exposure, Brightness, Contrast, Gain, Saturation, Sharpness, Gamma, White Balance Temperature, …) get a slider plus a number box for exact values
  - on/off controls are shown as check boxes
  - menu controls (Auto Exposure mode, Power Line Frequency, …) are shown as drop-downs
  - button controls are shown as push buttons
  - each control has a reset-to-default button (↺), and there is a **Reset all controls** button
- **Smart state tracking**: controls that currently have no effect are greyed out automatically, for example *Exposure Time* while *Auto Exposure* is on. Values are re-read every second, so values the camera adjusts automatically stay up to date.
- **Video mode switching**: change format, resolution and frame rate on the fly from a drop-down.
- **JPEG snapshots**: saves the full-resolution frame with adjustable JPEG quality, using a button or the <kbd>Space</kbd> key.
- **Console dump**: `--list` prints the complete V4L2 description of the device, similar to `v4l2-ctl --all`.

## Requirements

- Linux with V4L2 (any modern distribution; the `uvcvideo` driver for USB cameras)
- Python 3.7 or newer
- Python packages: `opencv-python-headless`, `numpy`, `PyQt5` (or `PySide6`)

## Installation

### 1. Clone the repository

```bash
git clone https://github.com/<your-account>/<this-repo>.git
cd <this-repo>
```

### 2. Install the Python dependencies

Using a virtual environment is recommended:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

or install the packages directly:

```bash
pip install opencv-python-headless numpy PyQt5
```

> **Important:** use `opencv-python-headless`, **not** `opencv-python`.
> The regular OpenCV wheel bundles its own Qt plugins, which conflict with PyQt5/PySide6 and cause errors such as
> `Could not load the Qt platform plugin "xcb"`. If you already have `opencv-python` installed, remove it first:
> ```bash
> pip uninstall opencv-python
> ```

**Alternative: distribution packages** (Debian / Ubuntu):

```bash
sudo apt install python3-opencv python3-numpy python3-pyqt5
```

### 3. Allow access to the camera

Your user must be able to open `/dev/video*`. On most systems this means being a member of the `video` group:

```bash
sudo usermod -aG video $USER
# log out and back in for the change to take effect
```

### 4. (Optional) Install v4l-utils

This package isn't required by the script, but it is useful for finding your camera's device node:

```bash
sudo apt install v4l-utils      # Debian / Ubuntu
sudo dnf install v4l-utils      # Fedora
v4l2-ctl --list-devices
```

## Usage

```bash
python3 v4l2_viewer.py [options]
```

You can also make the script executable:

```bash
chmod +x v4l2_viewer.py
./v4l2_viewer.py
```

### Command-line options

| Option | Default | Description |
|---|---|---|
| `-d`, `--device` | `/dev/video0` | V4L2 device node |
| `--fourcc` | auto | Pixel format, e.g. `MJPG`, `YUYV`, `NV12` |
| `--width` | auto | Requested frame width |
| `--height` | auto | Requested frame height |
| `--fps` | auto | Requested frame rate (the nearest supported value is used) |
| `-o`, `--outdir` | `.` | Folder where snapshots are saved (created if missing) |
| `-q`, `--quality` | `95` | JPEG quality for snapshots, 1–100 |
| `--list` | — | Print all V4L2 information about the device and exit |

If no mode is given, the viewer picks the **largest resolution**, then the **highest frame rate**, and prefers **MJPG** when two modes tie.

### Examples

```bash
# Default camera, best available mode
python3 v4l2_viewer.py

# A specific device
python3 v4l2_viewer.py -d /dev/video2

# Full HD, MJPEG, 60 fps
python3 v4l2_viewer.py --fourcc MJPG --width 1920 --height 1080 --fps 60

# Uncompressed YUYV at 1280x720
python3 v4l2_viewer.py --fourcc YUYV --width 1280 --height 720

# Save snapshots to ~/Pictures/camera with maximum quality
python3 v4l2_viewer.py -o ~/Pictures/camera -q 100

# Only print the camera's formats, resolutions, frame rates and controls
python3 v4l2_viewer.py --list
```

### Example `--list` output

```
=== /dev/video0: USB 3.0 Camera  (driver uvcvideo 6.8.0, bus usb-0000:00:14.0-2)

--- Formats / resolutions / frame rates ---
  [MJPG] Motion-JPEG
       3840x2160  : 30, 25, 15 fps
       1920x1080  : 60, 30 fps
  [YUYV] YUYV 4:2:2
       1920x1080  : 30 fps
        640x480   : 60, 30 fps

--- Controls ---
  User Controls
    0x00980900 Brightness                             int min=-64 max=64 step=1 default=0 value=0 flags=-
    0x00980901 Contrast                               int min=0 max=100 step=1 default=50 value=50 flags=-
  Camera Controls
    0x009a0901 Auto Exposure                         menu min=0 max=3 step=1 default=3 value=3 flags=-
          1: Manual Mode
          3: Aperture Priority Mode
    0x009a0902 Exposure Time, Absolute                int min=1 max=5000 step=1 default=157 value=157 flags=inactive
```

(The exact contents depend on your camera.)

### The window

```
┌──────────────────────────────────────────┬────────────────────────┐
│                                          │ Device                 │
│                                          │  name / driver / bus   │
│                                          │  Video mode: [ ▼ ]     │
│                                          ├────────────────────────┤
│               live video                 │ User Controls          │
│                                          │  Brightness  ──●── [ ] │
│                                          │  Contrast    ──●── [ ] │
│                                          │ Camera Controls        │
│                                          │  Auto Exposure [ ▼ ]   │
│                                          │  Exposure    ──●── [ ] │
│                                          ├────────────────────────┤
│                                          │ [Reset all] [Quality]  │
│                                          │ [ Snapshot (JPEG) ]    │
├──────────────────────────────────────────┴────────────────────────┤
│ status messages              MJPG 1920x1080 | driver 60 | 59.9 fps │
└────────────────────────────────────────────────────────────────────┘
```

- **Video mode** drop-down: switch format, resolution and frame rate. The stream restarts in the new mode.
- **Sliders / number boxes**: changes are applied immediately. Hover over a control to see its V4L2 ID, range, step and default.
- **↺**: reset a single control to its default value.
- **Reset all controls**: restore all controls to the camera's defaults.
- **Snapshot (JPEG)** or <kbd>Space</kbd>: save the current full-resolution frame as `snapshot_YYYYMMDD_HHMMSS_mmm.jpg` in the output folder.

### Manual exposure

Most UVC cameras ignore *Exposure Time, Absolute* while automatic exposure is on, so the viewer greys that slider out. To control exposure manually:

1. Set **Auto Exposure** to **Manual Mode**.
2. The **Exposure Time, Absolute** slider becomes active. On UVC cameras its unit is 100 µs, so a value of `100` means 10 ms.

White balance works the same way: turn off **White Balance, Automatic** to enable **White Balance Temperature**.

## Troubleshooting

| Problem | Solution |
|---|---|
| `Cannot open /dev/video0: Permission denied` | Add your user to the `video` group (see Installation step 3) and log in again. |
| `... is not a capture node` | UVC cameras create two nodes per camera, one of which carries only metadata. Try the other node, e.g. `/dev/video1`, `/dev/video2`. Use `v4l2-ctl --list-devices`. |
| `Could not load the Qt platform plugin "xcb"` | Replace `opencv-python` with `opencv-python-headless`. On minimal systems you may also need `sudo apt install libxcb-xinerama0 libxkbcommon-x11-0`. |
| Low frame rate at high resolution | Use `MJPG`: uncompressed `YUYV` at high resolution needs more USB bandwidth. Check that the camera is on a USB 3 port (`lsusb -t` should show `5000M`). Long exposure times also limit the frame rate. Disable *Exposure, Dynamic Framerate* if your camera has it. |
| Measured fps differs from the requested fps | The status bar shows what the driver actually negotiated. Not every resolution supports every frame rate; check `--list`. |
| A control shows an error in the status bar | The camera rejected the value, usually because the control is inactive in the current mode (see *Manual exposure*). |
| `Device or resource busy` | Another application (browser, video-call app, `cheese`, OBS, …) is using the camera. Close it. |

## How it works

- **Device queries and controls** use raw V4L2 ioctls through `ctypes` + `fcntl`: `VIDIOC_QUERYCAP`, `VIDIOC_ENUM_FMT`, `VIDIOC_ENUM_FRAMESIZES`, `VIDIOC_ENUM_FRAMEINTERVALS`, `VIDIOC_QUERYCTRL` (with `V4L2_CTRL_FLAG_NEXT_CTRL`), `VIDIOC_QUERYMENU`, `VIDIOC_G_CTRL` and `VIDIOC_S_CTRL`. No external `v4l2` Python bindings are needed.
- **Video capture** uses OpenCV's V4L2 backend (`cv2.CAP_V4L2`) in a background thread. The GUI always displays the newest frame and drops older ones, so the display never lags behind the camera.
- **GUI** uses Qt (PyQt5, or PySide6 if PyQt5 is not installed).

V4L2 allows several file descriptors on the same device, so controls can be changed on one descriptor while OpenCV streams on another.

Not supported in the panel: 64-bit integer, string and bitmask controls. These are rare on UVC cameras; they are still listed by `--list`.

## License

Released under the MIT License. See [LICENSE](LICENSE).

Copyright © 2026 DAB-Embedded BV
