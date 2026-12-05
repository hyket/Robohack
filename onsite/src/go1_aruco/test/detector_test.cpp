#include "detector.hpp"
#include <iostream>
#include <stdexcept>

void check(MarkerDetector& detector, const std::vector<int>& markers,
           const std::vector<int>& expected, const std::string& name = "DICT_4X4_50") {
    cv::Mat scene(360, 1000, CV_8UC1, cv::Scalar(242));
    auto dictionary = cv::aruco::getPredefinedDictionary(marker_dictionary(name));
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
    MarkerDetector detector;
    check(detector, {7}, {7});
    check(detector, {42, 3, 42}, {3, 42});
    check(detector, {}, {});
    try {
        detector.detect({1, 2, 3});
        return 1;
    } catch (const cv::Exception&) {
        check(detector, {49}, {49});
    }
    MarkerDetector other_dictionary("DICT_5X5_100");
    check(other_dictionary, {65}, {65}, "DICT_5X5_100");
    try {
        MarkerDetector invalid_dictionary("unknown");
        return 1;
    } catch (const std::invalid_argument&) {
        // Configuration errors must surface before subscribing to camera frames.
    }
    std::cout << "JPEG marker, duplicate, blank and corrupt-frame checks passed\n";
}
