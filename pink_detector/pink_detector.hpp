// pink_detector.hpp
// Finds the pink target in a BGR image and returns the pixel to aim the laser at.
// Simulator-agnostic: feed it any cv::Mat frame (from a sim camera topic, a video, or a real camera).
#pragma once

#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <vector>

struct DetectorConfig {
    // HSV thresholds (OpenCV scale: H 0-179, S 0-255, V 0-255).
    // Pink/magenta is roughly H 140-175. Tune these against your sim's renders.
    cv::Scalar hsvLow  {140,  60,  60};
    cv::Scalar hsvHigh {175, 255, 255};

    // Optional second hue band for pinks that wrap past 179 into 0-10 (salmon / light pink).
    // Off by default because it also catches red objects.
    bool useWrapBand = false;
    cv::Scalar wrapLow  {0,   60,  60};
    cv::Scalar wrapHigh {8,  255, 255};

    int    processWidth = 640;   // frames are resized to this width before processing (0 = no resize)
    int    morphKernel  = 5;     // open/close kernel size in pixels (at processWidth)
    double minAreaFrac  = 0.0005;// reject blobs smaller than this fraction of the image
    double minSolidity  = 0.5;   // area / convex hull area; rejects stringy noise
};

// Pinhole camera model: converts a pixel in the image into a direction (pan/tilt angle)
// from the camera. The detector only knows "the target is N pixels from center"; these
// values say what angle that corresponds to, which is what the laser gimbal needs.
//
// Get them from cv::calibrateCamera (real camera) or fromHFov() (simulator).
// All values are in pixels at the ORIGINAL frame resolution.
struct CameraIntrinsics {
    // Focal length in pixel units (lens-to-sensor distance / pixel width).
    // Sets the scale between pixel offset and angle:  angle = atan(offset_px / fx).
    // Needed because the same pixel offset means a different angle on different lenses:
    // a small fx (wide-angle lens) makes 300 px ~= 39 deg; a large fx (zoom lens) makes it ~= 5 deg.
    double fx;  // horizontal: used for pan
    double fy;  // vertical: used for tilt. Equal to fx for square pixels (the sim case);
                //   calibration measures it separately because real sensors differ slightly.

    // Principal point: the pixel where the camera's optical axis (straight ahead) hits the image.
    // This is the reference that offsets are measured from (offset = u - cx, v - cy), i.e. the
    // pixel that means "0 deg pan, 0 deg tilt". Ideally the image center; a real lens may be a few px off,
    // and using the wrong value would add a constant aiming error to every shot.
    double cx;  // horizontal pixel coordinate (column)
    double cy;  // vertical pixel coordinate (row)

    // Lens distortion coefficients (k1, k2, p1, p2, k3) from calibration. Real lenses bend straight
    // lines, mostly near the image edges; pixelToAngles() corrects for it when this is non-empty.
    // Empty = ideal pinhole, no distortion (the fromHFov / simulator case).
    std::vector<double> dist = {};

    // Resolution the values above were measured at (0 = unknown, e.g. from fromHFov before use).
    int width  = 0;
    int height = 0;

    // Build from a horizontal field of view (useful in simulation, where FOV is a camera parameter).
    // Assumes an ideal camera: square pixels, centered principal point, no distortion.
    static CameraIntrinsics fromHFov(int width, int height, double hfovDeg);

    // Load measured values from a YAML file written by the `calibrate_camera` tool.
    // Throws std::runtime_error if the file can't be read.
    static CameraIntrinsics load(const std::string& path);

    // Same camera at a different frame resolution (e.g. calibrated at 1920x1080, running at 1280x720).
    // Only valid if the aspect ratio is unchanged (a pure resize, not a crop).
    CameraIntrinsics scaledTo(int newWidth, int newHeight) const;
};

/*
Result of the detection. Finds the pixel for where to aim the laser by taking the largest
pink blob and than finding the spot htat is the furthest from the edge.
*/
struct Detection {
    cv::Point2f aimPixel;      // where to point the laser: deepest point inside the blob
    cv::Point2f centroid;      // blob centroid (for reference / tracking)
    float       edgeMarginPx;  // distance from aimPixel to the nearest blob edge, in original pixels
    cv::Rect    bbox;          // bounding box in original pixels
    double      areaPx;        // blob area in original pixels^2
    std::vector<cv::Point> contour; // in original pixels
};

class PinkDetector {
public:
    explicit PinkDetector(DetectorConfig cfg = {}) : cfg_(cfg) {}

    // Returns the best pink target in the frame, or nullopt if none passes the filters.
    std::optional<Detection> detect(const cv::Mat& bgr);

    // Binary mask from the last detect() call (at processing resolution), for debugging/tuning.
    const cv::Mat& lastMask() const { return mask_; }

    DetectorConfig& config() { return cfg_; }

    // Pixel -> pan/tilt angles (radians) relative to the camera's optical axis.
    // pan > 0 = right, tilt > 0 = up. Removes lens distortion first if K.dist is set.
    // Does NOT include laser-camera parallax.
    static cv::Point2d pixelToAngles(const cv::Point2f& px, const CameraIntrinsics& K);

private:
    DetectorConfig cfg_;
    cv::Mat mask_;
};
