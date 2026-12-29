# Subbots Pier Vision

**UBC Subbots · EDGE 2027 · Mission 1 · Integration release 3.1.0**

Feed one upright, unmirrored BGR camera stream into the detector. It returns confirmed **Dent**, **Rust**, **Marine Growth** and **Missing Bolt** detections with a pixel box and a grid square when the wall provides enough evidence. Columns run A–F left to right. Row 1 is above the wall divider and row 2 is below it.

![Synthetic partial wall with Marine Growth in C2, Rust in D2 and Missing Bolt in E1](docs/Pier_Grid_Demo.png)

## Start here

Unzip the archive. Open a terminal in the extracted folder containing this README and `setup.py`. Commands below target macOS or Linux.

| Your goal | First step |
| --- | --- |
| Try it in the existing Subbots environment | Run `python3 -m subbots_pier --demo` with NumPy and OpenCV available. |
| Add it to an existing Python camera callback | Install the wheel below and follow [Python integration](#python-integration). |
| Run in a ROS 2 workspace | Follow [ROS 2 integration and bench check](docs/ROS2.md). |
| Use the previous single-file version | Run `python3 subbots_pier/pier_grid_v3.py --source 0`. The file is the original v3 detector. |

### New desktop environment

Python 3.9–3.12 can use the pinned dependencies included here. Python 3.12 is the verified environment. The first install needs access to Python packages. The detector has embedded templates and runs offline.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m pip install --no-deps wheels/subbots_pier-3.1.0-py3-none-any.whl
python -m subbots_pier --demo
```

The eight-second demo pans from A–D to C–F. It checks **Dent B1**, **Marine Growth C2**, **Rust D2** and **Missing Bolt E1**. Those positions belong to this test only. The real layout is determined from the image. Press **Q** or **Esc** to stop the viewer.

For a server without a display, use `requirements-headless.txt` in place of `requirements.txt` and add `--headless`. Pick one OpenCV build per environment. If the Jetson or ROS image already supplies working `cv2` and `numpy`, use that interpreter and skip the requirements file.

### Existing environment

```bash
python3 -c "import cv2, numpy; print(cv2.__version__, numpy.__version__)"
python3 -m pip install --no-deps wheels/subbots_pier-3.1.0-py3-none-any.whl
python3 -m subbots_pier --demo --headless
```

Use `python3 -m pip install --no-deps -e .` instead of the wheel for source development with existing dependencies. On a fresh development machine, `python3 -m pip install -e '.[desktop]'` or `python3 -m pip install -e '.[headless]'` selects a compatible dependency set. The base distribution leaves the OpenCV provider to the host. The wheel contains the Python and ROS code. Keep the extracted folder for practice assets, tests and examples.

## Run the camera or a recording

```bash
# Local camera 0 on the computer running this command
python3 -m subbots_pier --source 0

# Synthetic underwater clip, deliberately without the pier grid
python3 -m subbots_pier --source assets/underwater_test.mp4

# One JSON object per frame, including frames with no confirmed labels
python3 -m subbots_pier --source assets/underwater_test.mp4 --headless --jsonl run-01.jsonl
```

`--source` also accepts a URL supported by the host OpenCV build. For the tethered vehicle, use the actual stream URL, a ROS image topic, or frames already decoded by the pilot station. Camera index 0 always refers to a local device. Keep the pilot's original feed independent.

Use `--jsonl -` for machine-readable stdout. Human progress goes to stderr. Named logs must be new files. `--max-frames 60` limits playback. `--no-panel` draws only labels and boxes. The installed command `pier-grid` accepts the same arguments as `python3 -m subbots_pier`.

## Python integration

Create the detector **once per stream**, outside the frame callback. The application owns camera capture, scheduling, display and transport.

```python
from subbots_pier import PierDetector, render

detector = PierDetector()

def on_camera_frame(bgr, capture_seconds):
    result = detector.process(bgr, timestamp_s=capture_seconds)
    for marker in result.detections:
        if marker.cell is not None:
            print(marker.label, marker.cell, marker.center_xy)
    return result.to_json(), render(bgr, result, panel=False)
```

The callback returns a JSON string and an annotated copy at the original resolution. For telemetry alone, omit `render`. Use `panel=True` for the operator map. The panel changes the output size. [Camera loop](examples/camera_loop.py) and [offline replay](examples/replay.py) are complete examples.

- Input is a NumPy `uint8` array in **H × W × 3 BGR** order. Convert RGB with `cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)`. Send the clean image before drawing any overlays.
- Pass strictly increasing capture times in seconds. Omit the timestamp for local live acquisition using a monotonic clock. For replay, use recorded timestamps or frame number divided by FPS.
- Use one serial worker per camera. Drop outdated frames if processing falls behind. A gap over 0.25 s or a resolution change clears tracking. Call `detector.reset()` at a new run, camera swap or seek.
- Treat each result as a snapshot, including an empty set. Clear the display when the stream stops. The API never publishes to a network or opens a camera by itself.

### Reading the result

| Field | Meaning |
| --- | --- |
| `label` | Exact display name, including `Marine Growth` |
| `cell` | A1–F2, or Python `None` / JSON `null` when unresolved |
| `bbox_xyxy` | Left, top, right, bottom in original pixels. Right and bottom are exclusive. |
| `center_xy`, `quad_xy` | Centre and four corners in original pixels, measured from the top left |
| `evidence` | `contour` for a fresh classification or `patch` for short visual tracking |
| `cell_source` | `observed`, `retained` or `unknown` |

For logging a new grid observation, require `cell_source == "observed"`. A retained coordinate repeats the last fix during a short interruption. A missing grid coordinate does not invalidate the symbol classification. See the [sample message](docs/example.json) and [JSON Schema](docs/result.schema.json).

## How to test a change

```bash
python3 -m unittest discover -s tests -v
python3 -m subbots_pier --demo --headless
python3 examples/replay.py
```

The example script expects an installed package. The replay clip should identify all four symbol types over time and produce **no grid coordinates**. The demo and tests are synthetic. They do not establish underwater accuracy.

For the pool setup, print [the 150 mm targets](assets/Subbots_Pier_Markers.pdf) at 100%, check the 100 mm bar, waterproof the targets and shuffle them between runs. Follow the [bench and pool checklist](docs/VALIDATION.md) before relying on the coordinates.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| Module or file missing | Run from the directory containing this README. Confirm the same Python interpreter installed the wheel. |
| Correct name, blank square | Include the column tabs and row divider. Aim for two adjacent readable letters. A single label without grid context cannot establish a cell. |
| Left and right reversed | Disable camera mirroring and verify A appears to the left of F. |
| Names rarely settle | Hold the camera steady. Check lighting, focus, compression and frame gaps. At least five observations spanning 0.40 s are required. |
| No GUI window | Use `--headless` for a server, or install the desktop dependencies in a separate environment. |
| No camera frames | Check OS camera permissions, a competing camera process, the source index or URL, or the ROS topic type. |

The code for symbol matching, header recognition, geometry and temporal filtering lives in [the original detector](subbots_pier/pier_grid_v3.py). The public wrapper is [api.py](subbots_pier/api.py). For development use an editable install. To hand off your changes, increment the version in `setup.py`, `package.xml` and `subbots_pier/__init__.py`, then run `python3 -m pip wheel --no-deps --wheel-dir dist .` and install the new wheel on the receiving machine. When using ROS, rebuild and source the workspace again.
