#include "detector.hpp"
#include <iostream>
#include <stdexcept>

void check(SideMarkerDetector& detector, const std::vector<int>& markers,
           const std::vector<int>& expected) {
    cv::Mat scene(360, 1000, CV_8UC1, cv::Scalar(242));
    auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    int x = 40;
    for (int id : markers) {
        cv::Mat marker;
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7
        cv::aruco::generateImageMarker(dictionary, id, 144, marker);
#else
        cv::aruco::drawMarker(dictionary, id, 144, marker);
#endif
        marker.copyTo(scene(cv::Rect(x, 60, 144, 144)));
        x += 220;
    }
    std::vector<uint8_t> jpeg;
    cv::imencode(".jpg", scene, jpeg, {cv::IMWRITE_JPEG_QUALITY, 85});
    if (detector.detect(jpeg) != expected)
        throw std::runtime_error("Unexpected marker IDs");
}

int main() {
    SideMarkerDetector detector;
    check(detector, {7}, {7});
    check(detector, {42, 3, 42}, {3, 42});
    check(detector, {}, {});
    try {
        detector.detect({1, 2, 3});
        return 1;
    } catch (const cv::Exception&) {
        check(detector, {49}, {49});
    }
    std::cout << "JPEG marker, duplicate, blank and corrupt-frame checks passed\n";
}
