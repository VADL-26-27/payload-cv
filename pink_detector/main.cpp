// main.cpp - test harness for PinkDetector.
//
// Usage:
//   pink_detect <image|video|camera_index> [--hfov DEG | --calib FILE] [--tune] [--headless] [--out FILE]
//
//   --hfov DEG   camera horizontal field of view (from your sim's camera settings);
//                enables printing pan/tilt angles for the laser
//   --calib FILE measured intrinsics from the `calibrate_camera` tool (real cameras); overrides --hfov
//   --tune       show HSV trackbars + mask window to tune thresholds live
//   --headless   no windows; just print results (for CI / remote machines)
//   --out FILE   save the annotated frame (single image mode)
//
// Prints one line per frame:  frame N  aim (u, v)  margin M px  [pan P deg  tilt T deg]
// or "frame N  no target".
//
// To connect a simulator: replace the cv::VideoCapture loop with frames from the sim
// (ROS image topic via cv_bridge, a socket, shared memory, ...) and call detector.detect(frame).

#include "pink_detector.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <exception>
#include <optional>
#include <string>

static void drawOverlay(cv::Mat& img, const std::optional<Detection>& d) {
    if (!d) {
        cv::putText(img, "NO TARGET", {20, 40}, cv::FONT_HERSHEY_SIMPLEX, 1.0, {0, 0, 255}, 2);
        return;
    }
    std::vector<std::vector<cv::Point>> c{d->contour};
    cv::drawContours(img, c, 0, {0, 255, 0}, 2);
    cv::circle(img, d->aimPixel, static_cast<int>(d->edgeMarginPx), {255, 255, 0}, 1);
    cv::drawMarker(img, d->aimPixel, {0, 0, 255}, cv::MARKER_CROSS, 30, 2);
    cv::drawMarker(img, d->centroid, {255, 0, 0}, cv::MARKER_TILTED_CROSS, 15, 1);
    char buf[96];
    std::snprintf(buf, sizeof buf, "aim (%.0f, %.0f)", d->aimPixel.x, d->aimPixel.y);
    cv::putText(img, buf, {20, 40}, cv::FONT_HERSHEY_SIMPLEX, 0.9, {0, 0, 255}, 2);
}

static void printResult(int frame, const std::optional<Detection>& d,
                        const std::optional<CameraIntrinsics>& K) {
    if (!d) { std::printf("frame %d  no target\n", frame); return; }
    std::printf("frame %d  aim (%.1f, %.1f)  margin %.1f px", frame,
                d->aimPixel.x, d->aimPixel.y, d->edgeMarginPx);
    if (K) {
        cv::Point2d a = PinkDetector::pixelToAngles(d->aimPixel, *K);
        std::printf("  pan %.2f deg  tilt %.2f deg", a.x * 180 / CV_PI, a.y * 180 / CV_PI);
    }
    std::printf("\n");
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <image|video|camera_index> [--hfov DEG | --calib FILE] "
                             "[--tune] [--headless] [--out FILE]\n", argv[0]);
        return 1;
    }
    std::string src = argv[1];
    double hfov = 0;
    bool tune = false, headless = false;
    std::string outPath, calibPath;
    for (int i = 2; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--hfov") && i + 1 < argc) hfov = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--calib") && i + 1 < argc) calibPath = argv[++i];
        else if (!std::strcmp(argv[i], "--tune")) tune = true;
        else if (!std::strcmp(argv[i], "--headless")) headless = true;
        else if (!std::strcmp(argv[i], "--out") && i + 1 < argc) outPath = argv[++i];
    }

    std::optional<CameraIntrinsics> calib;
    if (!calibPath.empty()) {
        try {
            calib = CameraIntrinsics::load(calibPath);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "%s\n", e.what());
            return 1;
        }
    }
    // Camera intrinsics for a frame of this size: calibration file if given, else --hfov, else none.
    auto makeIntrinsics = [&](int w, int h) -> std::optional<CameraIntrinsics> {
        if (calib) {
            if (calib->width > 0 && calib->height > 0 &&
                std::abs(static_cast<double>(w) / h - static_cast<double>(calib->width) / calib->height) > 0.01)
                std::fprintf(stderr, "warning: frame %dx%d has a different aspect ratio than the "
                             "calibration (%dx%d); angles will be wrong. Recalibrate at this resolution.\n",
                             w, h, calib->width, calib->height);
            return calib->scaledTo(w, h);
        }
        if (hfov > 0) return CameraIntrinsics::fromHFov(w, h, hfov);
        return std::nullopt;
    };

    PinkDetector detector;

    // Trackbars write straight into the detector's thresholds.
    int hL = 140, sL = 60, vL = 60, hH = 175, sH = 255, vH = 255;
    if (tune && !headless) {
        cv::namedWindow("mask");
        cv::createTrackbar("H low",  "mask", &hL, 179);
        cv::createTrackbar("H high", "mask", &hH, 179);
        cv::createTrackbar("S low",  "mask", &sL, 255);
        cv::createTrackbar("S high", "mask", &sH, 255);
        cv::createTrackbar("V low",  "mask", &vL, 255);
        cv::createTrackbar("V high", "mask", &vH, 255);
    }
    auto applyTrackbars = [&] {
        if (!tune) return;
        detector.config().hsvLow  = cv::Scalar(hL, sL, vL);
        detector.config().hsvHigh = cv::Scalar(hH, sH, vH);
    };

    // Single image mode.
    cv::Mat img = cv::imread(src);
    if (!img.empty()) {
        std::optional<CameraIntrinsics> K = makeIntrinsics(img.cols, img.rows);
        do {
            applyTrackbars();
            auto d = detector.detect(img);
            cv::Mat vis = img.clone();
            drawOverlay(vis, d);
            if (headless) {
                printResult(0, d, K);
                if (!outPath.empty()) cv::imwrite(outPath, vis);
                return d ? 0 : 2;
            }
            cv::imshow("detection", vis);
            if (tune) cv::imshow("mask", detector.lastMask());
            if (!tune) { printResult(0, d, K); if (!outPath.empty()) cv::imwrite(outPath, vis); }
        } while (cv::waitKey(tune ? 30 : 0) != 27 && tune);
        return 0;
    }

    // Video file or camera index.
    cv::VideoCapture cap;
    bool isIndex = !src.empty() && src.find_first_not_of("0123456789") == std::string::npos;
    if (isIndex) cap.open(std::stoi(src)); else cap.open(src);
    if (!cap.isOpened()) { std::fprintf(stderr, "cannot open %s\n", src.c_str()); return 1; }

    std::optional<CameraIntrinsics> K;
    cv::Mat frame;
    for (int n = 0; cap.read(frame); ++n) {
        if (n == 0) K = makeIntrinsics(frame.cols, frame.rows);
        applyTrackbars();
        auto d = detector.detect(frame);
        printResult(n, d, K);
        if (!headless) {
            drawOverlay(frame, d);
            cv::imshow("detection", frame);
            if (tune) cv::imshow("mask", detector.lastMask());
            if (cv::waitKey(1) == 27) break;
        }
    }
    return 0;
}
