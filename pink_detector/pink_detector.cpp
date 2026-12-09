// pink_detector.cpp
#include "pink_detector.hpp"

#include <opencv2/imgproc.hpp>
#if __has_include(<opencv2/geometry.hpp>)
// OpenCV 5 moved contourArea, convexHull, boundingRect, moments and DIST_* here.
#include <opencv2/geometry.hpp>
#endif
#include <climits>
#include <cmath>

CameraIntrinsics CameraIntrinsics::fromHFov(int width, int height, double hfovDeg) {
    double fx = (width / 2.0) / std::tan(hfovDeg * CV_PI / 360.0);
    return {fx, fx, width / 2.0, height / 2.0};  // square pixels, centered principal point
}

std::optional<Detection> PinkDetector::detect(const cv::Mat& bgr) {
    if (bgr.empty()) return std::nullopt;

    // 1. Downscale for speed. Everything is mapped back to original pixels at the end.
    double scale = 1.0;
    cv::Mat small;
    if (cfg_.processWidth > 0 && bgr.cols > cfg_.processWidth) {
        scale = static_cast<double>(cfg_.processWidth) / bgr.cols;
        cv::resize(bgr, small, cv::Size(), scale, scale, cv::INTER_AREA);
    } else {
        small = bgr;
    }

    // 2. Color threshold in HSV.
    cv::Mat hsv;
    cv::cvtColor(small, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cfg_.hsvLow, cfg_.hsvHigh, mask_);
    if (cfg_.useWrapBand) {
        cv::Mat wrap;
        cv::inRange(hsv, cfg_.wrapLow, cfg_.wrapHigh, wrap);
        mask_ |= wrap;
    }

    // 3. Clean up: open removes speckle, close fills small holes (tarp folds, shadows).
    cv::Mat k = cv::getStructuringElement(cv::MORPH_ELLIPSE,
                                          cv::Size(cfg_.morphKernel, cfg_.morphKernel));
    cv::morphologyEx(mask_, mask_, cv::MORPH_OPEN, k);
    cv::morphologyEx(mask_, mask_, cv::MORPH_CLOSE, k);

    // 4. Find candidate blobs and keep the largest one that passes the filters.
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask_, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    const double minArea = cfg_.minAreaFrac * small.cols * small.rows;
    int best = -1;
    double bestArea = 0;
    for (int i = 0; i < static_cast<int>(contours.size()); ++i) {
        double a = cv::contourArea(contours[i]);
        if (a < minArea || a <= bestArea) continue;
        std::vector<cv::Point> hull;
        cv::convexHull(contours[i], hull);
        double hullArea = cv::contourArea(hull);
        if (hullArea <= 0 || a / hullArea < cfg_.minSolidity) continue;
        best = i;
        bestArea = a;
    }
    if (best < 0) return std::nullopt;

    // 5. Aim point = the point deepest inside the blob (max of the distance transform).
    //    Unlike the centroid, this is always inside the target, even for L-shaped or folded
    //    tarps, and it maximizes the margin for the laser spot and aiming error.
    cv::Rect bb = cv::boundingRect(contours[best]);
    cv::Mat blob = cv::Mat::zeros(bb.size(), CV_8U);
    cv::drawContours(blob, contours, best, cv::Scalar(255), cv::FILLED, cv::LINE_8,
                     cv::noArray(), INT_MAX, -bb.tl());
    cv::Mat blobPadded;  // pad so pixels on the bbox border measure distance to the edge correctly
    cv::copyMakeBorder(blob, blobPadded, 1, 1, 1, 1, cv::BORDER_CONSTANT, 0);
    cv::Mat dist;
    cv::distanceTransform(blobPadded, dist, cv::DIST_L2, cv::DIST_MASK_PRECISE);
    double maxDist;
    cv::Point maxLoc;
    cv::minMaxLoc(dist, nullptr, &maxDist, nullptr, &maxLoc);
    cv::Point2f aimSmall(static_cast<float>(bb.x + maxLoc.x - 1),
                         static_cast<float>(bb.y + maxLoc.y - 1));

    cv::Moments m = cv::moments(contours[best]);
    cv::Point2f centroidSmall(static_cast<float>(m.m10 / m.m00),
                              static_cast<float>(m.m01 / m.m00));

    // 6. Map back to original resolution (+0.5 offsets keep pixel centers aligned).
    const float inv = static_cast<float>(1.0 / scale);
    auto up = [&](cv::Point2f p) { return cv::Point2f((p.x + 0.5f) * inv - 0.5f,
                                                      (p.y + 0.5f) * inv - 0.5f); };
    Detection d;
    d.aimPixel     = up(aimSmall);
    d.centroid     = up(centroidSmall);
    d.edgeMarginPx = static_cast<float>(maxDist) * inv;
    d.bbox         = cv::Rect(cv::Point(cvRound(bb.x * inv), cvRound(bb.y * inv)),
                              cv::Size(cvRound(bb.width * inv), cvRound(bb.height * inv)));
    d.areaPx       = bestArea * inv * inv;
    d.contour.reserve(contours[best].size());
    for (const auto& p : contours[best])
        d.contour.emplace_back(cvRound(p.x * inv), cvRound(p.y * inv));
    return d;
}

cv::Point2d PinkDetector::pixelToAngles(const cv::Point2f& px, const CameraIntrinsics& K) {
    double pan  = std::atan2(px.x - K.cx, K.fx);
    double tilt = -std::atan2(px.y - K.cy, K.fy);  // image y grows downward
    return {pan, tilt};
}
