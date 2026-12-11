# Calibrate Camera

Standalone tool that measures a camera's intrinsics (fx, fy, cx, cy) and lens distortion from
photos of a printed checkerboard, and saves them to a YAML file that
[`pink_detect --calib`](../pink_detector/README.md) (or `CameraIntrinsics::load()`) can read.

## Build

Requires CMake 3.16+ and OpenCV 4 or 5 (`brew install opencv` on macOS).

```bash
cmake -S . -B build
cmake --build build
```

This produces `build/calibrate_camera`.

## Usage

`--hfov` assumes an ideal camera. Real cameras differ from their datasheet FOV, the lens
center is a few pixels off, and lenses distort the image. This tool measures all
of this from photos of a checkerboard. Do it once per camera + lens + resolution + focus
setting. Not needed for the simulator.

```
./build/calibrate_camera <camera_index|image_folder> --corners COLSxROWS --square SIZE [--out FILE] [--min N] [--save-dir DIR]
```

| Flag | What it does |
|---|---|
| `--corners COLSxROWS` | **Required.** Number of **inner** corners (where 4 squares meet), not squares. A 10×7-square board is `9x6`. If wrong, the board is never found. |
| `--square SIZE` | **Required.** Side length of one square, measured on your printout (e.g. `25` for 25 mm). Does not affect fx/fy/cx/cy; it sets the units of the board positions. |
| `--out FILE` | Output file (default `camera.yaml`). |
| `--min N` | Camera mode: minimum captures before calibrating (default 15). |
| `--save-dir DIR` | Camera mode: also save each captured frame as a PNG in `DIR` (must exist), so you can re-run on a folder later. |

### Steps

1. **Make a board.** Print OpenCV's checkerboard (10×7 squares → `9x6` inner corners) at 100%
   scale. Measure one square with a ruler, since printers scale slightly. Glue it to something
   rigid and flat (foam board, clipboard). A bent board ruins the calibration.
2. **Set the camera up as it will fly:** same resolution, autofocus/zoom off if possible.
3. **Capture 20–30 views.** Either:
   - **Live:** `./build/calibrate_camera 0 --corners 9x6 --square 25`. Corners are drawn when the
     board is detected. Press **SPACE** to capture, **U** to undo, **C** to calibrate and save,
     **Esc** to quit. Gray outlines show the areas you've already covered.
   - **From photos:** put them in a folder and run `./build/calibrate_camera photos/ --corners 9x6 --square 25`.

   Vary the views: board in the center, all four corners and edges of the frame (distortion is
   strongest there), tilted ±30–45° in each direction, near and far. Keep every photo sharp.
4. **Check the report.**
   - **RMS reprojection error:** < 0.5 px is good, < 1 px usable. If higher, delete views
     marked `<-- high` (blurry or misdetected) and rerun.
   - `fx ≈ fy`, and `cx, cy` near the image center. The tool warns if not.
5. **Use it:** `../pink_detector/build/pink_detect 0 --calib camera.yaml`.

### Output file

```yaml
image_width: 1280
image_height: 720
camera_matrix: [fx 0 cx; 0 fy cy; 0 0 1]
distortion_coefficients: [k1 k2 p1 p2 k3]
rms_reprojection_error: 0.136
hfov_deg: 65.25
vfov_deg: 39.50
# + calibration time, number of views, board size
```

A calibration file can be used at a different resolution if the aspect ratio is the same
(e.g. 1920×1080 → 1280×720); values are scaled automatically. A different aspect ratio
usually means the sensor is cropped, so recalibrate at that resolution.
