# Pink Detector

Finds a pink target (e.g. a tarp) in a camera frame and returns the pixel to aim a laser at,
plus optional pan/tilt angles for a gimbal. Written in C++17 with OpenCV, and works with any
frame source: images, video files, live cameras or simulator frames.

## Build

Requires CMake 3.16+ and OpenCV 4 or 5 (`brew install opencv` on macOS).

```bash
cmake -S . -B build
cmake --build build
```

This produces:
- `build/pink_detect`, a command-line test program
- `build/calibrate`, a camera calibration tool (see [Camera calibration](#camera-calibration))
- `build/libpink_detector.a`, the detector library to link into other code (sim bridge, flight software)

## Usage

```
./build/pink_detect <image|video|camera_index> [--hfov DEG | --calib FILE] [--tune] [--headless] [--out FILE]
```

### Input (required)

| Input | Example | Behavior |
|---|---|---|
| Image file | `tarp.jpg` | Processes one image |
| Video file | `flight.mp4` | Processes every frame |
| Camera index | `0` | Live camera (`0` = built-in Mac camera) |

### Flags

| Flag | What it does |
|---|---|
| `--hfov DEG` | Camera horizontal field of view in degrees. Adds pan/tilt angles to the output, assuming an ideal camera. Use for the simulator. Without it (or `--calib`), output is in pixels only. |
| `--calib FILE` | Loads measured camera values from the `calibrate` tool (fx, fy, cx, cy + lens distortion). Adds pan/tilt angles with distortion corrected. Use for real cameras. Overrides `--hfov`. Works at other resolutions with the same aspect ratio. |
| `--tune` | Opens a "mask" window with HSV sliders so you can tune which colors count as pink. White = detected, black = not. Values are **not saved**; copy them into `DetectorConfig` when done. |
| `--headless` | Shows no windows and only prints results. For SSH, onboard computers and scripts. With a single image, the exit code is `0` if a target is found, `2` if none, `1` on error. |
| `--out FILE` | Saves the annotated image. **Single-image mode only.** |

Unknown or misspelled flags are ignored without a warning.

### Examples

```bash
./build/pink_detect 0                                  # live webcam
./build/pink_detect 0 --tune                           # webcam + HSV sliders for tuning
./build/pink_detect 0 --hfov 65                        # webcam, also print pan/tilt angles
./build/pink_detect 0 --calib camera.yaml              # webcam, angles from calibrated values
./build/pink_detect tarp.jpg --out result.png          # annotate one image and save it
./build/pink_detect tarp.jpg --headless --hfov 90      # print the result only, no windows
./build/pink_detect flight.mp4 --headless > log.txt    # log detections for a whole video
```

Press **Esc** in the video window to quit.

**Output:** one line per frame:
```
frame 12  aim (812.0, 403.0)  margin 37.5 px  pan 7.41 deg  tilt -1.83 deg
frame 13  no target
```

**Overlay:**
- green outline: detected target
- red cross: aim point
- blue tilted cross: centroid of the pink object detected
- cyan circle: edge margin (how much aiming error the aim point can absorb)

## How it works

`PinkDetector::detect()` in [pink_detector.cpp](pink_detector.cpp) runs these steps on each frame:

1. **Downscale** the frame to 640 px wide, for speed.
2. **Color threshold in HSV.** Keep pixels within the hue/saturation/value range (default
   H 140–175, S/V ≥ 60). HSV separates color from brightness, so shadowed and sunlit pink
   both match.
3. **Clean up** the mask. *Opening* removes speckle noise, then *closing* fills small holes
   such as tarp folds and shadows.
4. **Pick the target:** the largest blob that is big enough (≥ 0.05% of the frame) and
   solid enough (area / convex hull area ≥ 0.5, which rejects stringy noise).
5. **Choose the aim point:** the pixel *deepest inside* the blob, found with a distance
   transform. Unlike the centroid, it is always on the target, even for L-shaped or folded
   tarps, and it leaves the most margin for laser spot size and aiming error.
6. **Scale results back** to the original resolution.

`PinkDetector::pixelToAngles()` converts the aim pixel to pan/tilt angles using the
**pinhole camera model**:

```
pan  =  atan((u - cx) / fx)
tilt = -atan((v - cy) / fy)
```

- `cx, cy` (the principal point) are the pixel the camera points straight at.
- `fx, fy` (the focal length in pixels) set how many degrees a pixel offset corresponds to.

These come from `CameraIntrinsics::fromHFov()` (simulator) or from the `calibrate` tool via
`CameraIntrinsics::load()` (real camera). With calibrated values, lens distortion is removed
from the pixel first (`cv::undistortPoints`). See the comments in [pink_detector.hpp](pink_detector.hpp).

### Using the library from other code

```cpp
#include "pink_detector.hpp"

PinkDetector detector;                                    // or PinkDetector(myConfig)
auto K = CameraIntrinsics::fromHFov(1280, 720, 90.0);  // simulator, or for a real camera:
// auto K = CameraIntrinsics::load("camera.yaml").scaledTo(frame.cols, frame.rows);

if (auto d = detector.detect(frame)) {                    // frame: cv::Mat in BGR
    cv::Point2d ang = PinkDetector::pixelToAngles(d->aimPixel, K);   // radians
    // send ang.x (pan) and ang.y (tilt) to the gimbal
}
```

Link against the `pink_detector` CMake target.

## Camera calibration

`--hfov` assumes an ideal camera. Real cameras differ from their datasheet FOV, the lens
center is a few pixels off, and lenses distort the image. The `calibrate` tool measures all
of this from photos of a checkerboard. Do it once per camera + lens + resolution + focus
setting. Not needed for the simulator.

```
./build/calibrate <camera_index|image_folder> --corners COLSxROWS --square SIZE [--out FILE] [--min N] [--save-dir DIR]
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
   - **Live:** `./build/calibrate 0 --corners 9x6 --square 25`. Corners are drawn when the
     board is detected. Press **SPACE** to capture, **U** to undo, **C** to calibrate and save,
     **Esc** to quit. Gray outlines show the areas you've already covered.
   - **From photos:** put them in a folder and run `./build/calibrate photos/ --corners 9x6 --square 25`.

   Vary the views: board in the center, all four corners and edges of the frame (distortion is
   strongest there), tilted ±30–45° in each direction, near and far. Keep every photo sharp.
4. **Check the report.**
   - **RMS reprojection error:** < 0.5 px is good, < 1 px usable. If higher, delete views
     marked `<-- high` (blurry or misdetected) and rerun.
   - `fx ≈ fy`, and `cx, cy` near the image center. The tool warns if not.
5. **Use it:** `./build/pink_detect 0 --calib camera.yaml`.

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

## Tuning

Run with `--tune` on frames from the actual environment (simulator renders, then real
footage outdoors). Adjust the sliders until the target is solid white and the background
is black:

- **H (hue)** picks the color. Pink/magenta is roughly 140–175 on OpenCV's 0–179 scale.
- **S (saturation)**: raise S low to reject washed-out colors such as skin and beige.
- **V (value)**: raise V low to reject dark shadows.

Copy the final values into `hsvLow` / `hsvHigh` in [pink_detector.hpp](pink_detector.hpp).
For pinks close to red, set `useWrapBand = true`. This adds the 0–8 hue range, which has no
slider.

## Limitations and next steps

The current code handles **perception only**: where the target is and which direction to point.

- [ ] **Simulator integration.** Replace the `cv::VideoCapture` loop in `main.cpp` with frames from the sim (ROS topic via `cv_bridge`, socket, shared memory, …).
- [ ] **Gimbal control.** Send pan/tilt to the laser gimbal; nothing moves hardware yet.
- [ ] **Laser–camera parallax.** Angles are measured from the camera. If the laser is mounted apart from it, the angles need a correction that depends on target distance.
- [ ] **Calibrate the payload camera.** The tool exists (`calibrate`); run it on the real camera at flight resolution and focus, and verify with a target at a known angle.
- [ ] **Temporal smoothing/tracking.** Each frame is detected independently, so the aim point can jitter. Add filtering (e.g. exponential smoothing or a Kalman filter) and reject sudden jumps.
- [ ] **Robust target selection.** Currently "largest solid pink blob." Consider shape or size checks and the previous frame's position to reject false targets.
- [ ] **Persist tuned thresholds.** Load `DetectorConfig` from a config file instead of hardcoding it, and have `--tune` print or save the final values.
- [ ] **Warn on unknown flags** in `main.cpp`.
