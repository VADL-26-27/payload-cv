// calibrate_camera.cpp - measures a camera's intrinsics (fx, fy, cx, cy) and lens distortion
// from photos of a printed checkerboard, and saves them to a YAML file that
// `pink_detect --calib FILE` (or CameraIntrinsics::load) can read.
//
// Usage:
//   calibrate_camera <camera_index|image_folder> --corners COLSxROWS --square SIZE [--out FILE] [--min N]
//
//   --corners COLSxROWS  INNER corners of the board (where 4 squares meet), e.g. 9x6 for a
//                        10x7-square board. Required.
//   --square SIZE        side length of one square as measured on your printout (e.g. 25 for 25 mm).
//                        Required. Doesn't affect fx/fy/cx/cy; it sets the units of the board poses.
//   --out FILE           output file (default camera.yaml)
//   --min N              minimum captures before calibrating in camera mode (default 15)
//   --save-dir DIR       camera mode: also save each captured frame as a PNG in DIR (must exist)
//
// Camera mode: live preview; corners are drawn when the board is found.
//   SPACE = capture this view   C = calibrate and save   U = undo last capture   ESC = quit
// Folder mode: uses every readable image in the folder, then calibrates and saves.

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#if __has_include(<opencv2/calib.hpp>)
// OpenCV 5 split calib3d: calibrateCamera -> calib, findChessboardCorners -> objdetect,
// projectPoints -> geometry.
#include <opencv2/calib.hpp>
#include <opencv2/geometry.hpp>
#include <opencv2/objdetect.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

namespace {

struct Options {
    std::string source;
    cv::Size corners{0, 0};
    double square = 0;
    std::string out = "camera.yaml";
    int minCaptures = 15;
    std::string saveDir;
};

struct View {
    std::string name;
    std::vector<cv::Point2f> corners;
};

bool isNumber(const std::string& s) {
    return !s.empty() && s.find_first_not_of("0123456789") == std::string::npos;
}

// Finds the board and refines corners to sub-pixel accuracy. `fast` is for the live preview.
bool findBoard(const cv::Mat& gray, cv::Size pattern, std::vector<cv::Point2f>& corners, bool fast) {
    int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE;
    if (fast) flags |= cv::CALIB_CB_FAST_CHECK;
    if (!cv::findChessboardCorners(gray, pattern, corners, flags)) return false;
    if (!fast)
        cv::cornerSubPix(gray, corners, {11, 11}, {-1, -1},
                         {cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.001});
    return true;
}

// Calibrates, prints a report and writes the YAML file. Returns false on failure.
bool calibrateAndSave(const std::vector<View>& views, cv::Size imageSize, const Options& opt) {
    if (views.size() < 3) {
        std::fprintf(stderr, "need at least 3 views with the board found (have %zu)\n", views.size());
        return false;
    }

    // The board's known 3D corner positions (flat, Z = 0), identical for every view.
    std::vector<cv::Point3f> board;
    for (int r = 0; r < opt.corners.height; ++r)
        for (int c = 0; c < opt.corners.width; ++c)
            board.emplace_back(static_cast<float>(c * opt.square),
                               static_cast<float>(r * opt.square), 0.f);

    std::vector<std::vector<cv::Point3f>> objectPoints(views.size(), board);
    std::vector<std::vector<cv::Point2f>> imagePoints;
    for (const auto& v : views) imagePoints.push_back(v.corners);

    std::printf("\ncalibrating with %zu views at %dx%d ...\n", views.size(),
                imageSize.width, imageSize.height);
    cv::Mat K, D;
    std::vector<cv::Mat> rvecs, tvecs;
    double rms = cv::calibrateCamera(objectPoints, imagePoints, imageSize, K, D, rvecs, tvecs);

    // Per-view error: shows which photos fit badly (blurry, misdetected) so you can drop them.
    std::printf("\nper-view reprojection error (px):\n");
    for (size_t i = 0; i < views.size(); ++i) {
        std::vector<cv::Point2f> projected;
        cv::projectPoints(board, rvecs[i], tvecs[i], K, D, projected);
        double err = cv::norm(imagePoints[i], projected, cv::NORM_L2) / std::sqrt(board.size());
        std::printf("  %-32s %.3f%s\n", views[i].name.c_str(), err,
                    err > 2 * rms && err > 0.5 ? "   <-- high, consider removing" : "");
    }

    const double fx = K.at<double>(0, 0), fy = K.at<double>(1, 1);
    const double cx = K.at<double>(0, 2), cy = K.at<double>(1, 2);
    const double hfov = 2 * std::atan(imageSize.width / (2 * fx)) * 180 / CV_PI;
    const double vfov = 2 * std::atan(imageSize.height / (2 * fy)) * 180 / CV_PI;

    std::printf("\nRMS reprojection error: %.3f px  (%s)\n", rms,
                rms < 0.5 ? "good" : rms < 1.0 ? "usable" : "poor: retake blurry/bad views");
    std::printf("fx = %.2f   fy = %.2f\n", fx, fy);
    std::printf("cx = %.2f   cy = %.2f   (image center %.1f, %.1f)\n", cx, cy,
                imageSize.width / 2.0, imageSize.height / 2.0);
    std::printf("HFOV = %.2f deg   VFOV = %.2f deg\n", hfov, vfov);
    std::printf("distortion (k1 k2 p1 p2 k3):");
    for (int i = 0; i < static_cast<int>(D.total()); ++i) std::printf(" %.5f", D.at<double>(i));
    std::printf("\n");

    // Sanity checks for common mistakes.
    if (std::abs(fx - fy) / fx > 0.05)
        std::printf("WARNING: fx and fy differ by >5%%. Check --corners and that the board is flat.\n");
    if (std::abs(cx - imageSize.width / 2.0) > 0.1 * imageSize.width ||
        std::abs(cy - imageSize.height / 2.0) > 0.1 * imageSize.height)
        std::printf("WARNING: principal point is far from the image center. "
                    "Add views covering the corners/edges of the frame.\n");

    cv::FileStorage fs(opt.out, cv::FileStorage::WRITE);
    if (!fs.isOpened()) { std::fprintf(stderr, "cannot write %s\n", opt.out.c_str()); return false; }
    char stamp[32];
    std::time_t now = std::time(nullptr);
    std::strftime(stamp, sizeof stamp, "%Y-%m-%d %H:%M:%S", std::localtime(&now));
    fs << "calibration_time" << stamp;
    fs << "image_width" << imageSize.width;
    fs << "image_height" << imageSize.height;
    fs << "camera_matrix" << K;
    fs << "distortion_coefficients" << D;
    fs << "rms_reprojection_error" << rms;
    fs << "hfov_deg" << hfov;
    fs << "vfov_deg" << vfov;
    fs << "num_views" << static_cast<int>(views.size());
    fs << "board_inner_corners_cols" << opt.corners.width;
    fs << "board_inner_corners_rows" << opt.corners.height;
    fs << "square_size" << opt.square;
    std::printf("\nsaved %s\n", opt.out.c_str());
    return true;
}

int runFolder(const Options& opt) {
    std::vector<cv::String> files;
    cv::glob(opt.source + "/*", files, false);
    std::sort(files.begin(), files.end());

    std::vector<View> views;
    cv::Size imageSize;
    for (const auto& f : files) {
        cv::Mat gray = cv::imread(f, cv::IMREAD_GRAYSCALE);
        if (gray.empty()) continue;  // not an image
        std::string name = f.substr(f.find_last_of("/\\") + 1);
        if (imageSize.area() == 0) imageSize = gray.size();
        if (gray.size() != imageSize) {
            std::printf("  %-32s skipped: size %dx%d differs from %dx%d\n", name.c_str(),
                        gray.cols, gray.rows, imageSize.width, imageSize.height);
            continue;
        }
        View v{name, {}};
        bool found = findBoard(gray, opt.corners, v.corners, false);
        std::printf("  %-32s %s\n", name.c_str(), found ? "board found" : "board NOT found");
        if (found) views.push_back(std::move(v));
    }
    if (imageSize.area() == 0) {
        std::fprintf(stderr, "no readable images in %s\n", opt.source.c_str());
        return 1;
    }
    return calibrateAndSave(views, imageSize, opt) ? 0 : 1;
}

int runCamera(const Options& opt) {
    cv::VideoCapture cap(std::stoi(opt.source));
    if (!cap.isOpened()) { std::fprintf(stderr, "cannot open camera %s\n", opt.source.c_str()); return 1; }

    std::vector<View> views;
    cv::Size imageSize;
    cv::Mat frame, gray;
    int flash = 0;
    std::printf("SPACE = capture   C = calibrate   U = undo   ESC = quit\n");

    while (cap.read(frame)) {
        imageSize = frame.size();
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        std::vector<cv::Point2f> corners;
        bool found = findBoard(gray, opt.corners, corners, true);

        cv::Mat vis = frame.clone();
        // Outlines of previous captures, so you can see which parts of the frame are covered.
        for (const auto& v : views) {
            const auto& c = v.corners;
            const int w = opt.corners.width, n = static_cast<int>(c.size());
            std::vector<cv::Point> quad{c[0], c[w - 1], c[n - 1], c[n - w]};
            cv::polylines(vis, quad, true, {160, 160, 160}, 1);
        }
        cv::drawChessboardCorners(vis, opt.corners, corners, found);
        if (flash > 0) { vis = vis * 0.5 + cv::Scalar(255, 255, 255) * 0.5; --flash; }

        char buf[128];
        std::snprintf(buf, sizeof buf, "captured %zu/%d  %s", views.size(), opt.minCaptures,
                      found ? "BOARD FOUND - SPACE to capture" : "board not found");
        cv::putText(vis, buf, {20, 40}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
                    found ? cv::Scalar(0, 200, 0) : cv::Scalar(0, 0, 255), 2);
        cv::putText(vis, "C = calibrate  U = undo  ESC = quit", {20, 75},
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, {255, 255, 255}, 1);
        cv::imshow("calibrate_camera", vis);

        int key = cv::waitKey(1) & 0xFF;
        if (key == 27) return 0;
        if (key == ' ') {
            View v{"capture_" + std::to_string(views.size()), {}};
            if (found && findBoard(gray, opt.corners, v.corners, false)) {  // full-accuracy pass
                if (!opt.saveDir.empty())
                    cv::imwrite(opt.saveDir + "/" + v.name + ".png", frame);
                views.push_back(std::move(v));
                flash = 3;
                std::printf("captured %zu\n", views.size());
            } else {
                std::printf("board not found, not captured\n");
            }
        } else if (key == 'u' || key == 'U') {
            if (!views.empty()) { views.pop_back(); std::printf("undo -> %zu captures\n", views.size()); }
        } else if (key == 'c' || key == 'C') {
            if (static_cast<int>(views.size()) < opt.minCaptures) {
                std::printf("only %zu captures; need %d (change with --min)\n",
                            views.size(), opt.minCaptures);
                continue;
            }
            return calibrateAndSave(views, imageSize, opt) ? 0 : 1;
        }
    }
    std::fprintf(stderr, "camera stopped delivering frames\n");
    return 1;
}

}  // namespace

int main(int argc, char** argv) {
    Options opt;
    if (argc >= 2) opt.source = argv[1];
    for (int i = 2; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--corners") && i + 1 < argc) {
            int c = 0, r = 0;
            if (std::sscanf(argv[++i], "%dx%d", &c, &r) == 2) opt.corners = {c, r};
        } else if (!std::strcmp(argv[i], "--square") && i + 1 < argc) {
            opt.square = std::atof(argv[++i]);
        } else if (!std::strcmp(argv[i], "--out") && i + 1 < argc) {
            opt.out = argv[++i];
        } else if (!std::strcmp(argv[i], "--min") && i + 1 < argc) {
            opt.minCaptures = std::atoi(argv[++i]);
        } else if (!std::strcmp(argv[i], "--save-dir") && i + 1 < argc) {
            opt.saveDir = argv[++i];
        } else {
            std::fprintf(stderr, "unknown or incomplete option: %s\n", argv[i]);
            return 1;
        }
    }
    if (opt.source.empty() || opt.corners.width < 2 || opt.corners.height < 2 || opt.square <= 0) {
        std::fprintf(stderr,
            "usage: %s <camera_index|image_folder> --corners COLSxROWS --square SIZE "
            "[--out FILE] [--min N] [--save-dir DIR]\n"
            "  e.g. %s 0 --corners 9x6 --square 25\n", argv[0], argv[0]);
        return 1;
    }
    return isNumber(opt.source) ? runCamera(opt) : runFolder(opt);
}
