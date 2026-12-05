#pragma once

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
#include <opencv2/imgcodecs.hpp>
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7
#include <opencv2/objdetect/aruco_detector.hpp>
#else
#include <opencv2/aruco.hpp>
#endif

inline auto marker_dictionary(const std::string& name) {
    using namespace cv::aruco;
    using DictionaryName = decltype(DICT_4X4_50);
    static const std::unordered_map<std::string, DictionaryName> dictionaries{
        {"DICT_4X4_50", DICT_4X4_50}, {"DICT_4X4_100", DICT_4X4_100},
        {"DICT_4X4_250", DICT_4X4_250}, {"DICT_4X4_1000", DICT_4X4_1000},
        {"DICT_5X5_50", DICT_5X5_50}, {"DICT_5X5_100", DICT_5X5_100},
        {"DICT_5X5_250", DICT_5X5_250}, {"DICT_5X5_1000", DICT_5X5_1000},
        {"DICT_6X6_50", DICT_6X6_50}, {"DICT_6X6_100", DICT_6X6_100},
        {"DICT_6X6_250", DICT_6X6_250}, {"DICT_6X6_1000", DICT_6X6_1000},
        {"DICT_7X7_50", DICT_7X7_50}, {"DICT_7X7_100", DICT_7X7_100},
        {"DICT_7X7_250", DICT_7X7_250}, {"DICT_7X7_1000", DICT_7X7_1000},
        {"DICT_ARUCO_ORIGINAL", DICT_ARUCO_ORIGINAL},
    };
    auto found = dictionaries.find(name);
    if (found == dictionaries.end()) {
        throw std::invalid_argument("Unsupported ArUco dictionary: " + name);
    }
    return found->second;
}

class MarkerDetector {
public:
    explicit MarkerDetector(const std::string& name = "DICT_4X4_50")
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7
        : detector_(cv::aruco::getPredefinedDictionary(marker_dictionary(name)), parameters()) {}
#else
        : dictionary_(cv::aruco::getPredefinedDictionary(marker_dictionary(name))),
          parameters_(cv::makePtr<cv::aruco::DetectorParameters>(parameters())) {}
#endif

    std::vector<int> detect(const std::vector<uint8_t>& data) {
        const auto gray = cv::imdecode(data, cv::IMREAD_GRAYSCALE);
        if (gray.empty()) {
            CV_Error(cv::Error::StsBadArg, "Cannot decode compressed frame");
        }
        std::vector<std::vector<cv::Point2f>> corners;
        std::vector<int> ids;
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7
        detector_.detectMarkers(gray, corners, ids);
#else
        cv::aruco::detectMarkers(gray, dictionary_, corners, ids, parameters_);
#endif
        std::sort(ids.begin(), ids.end());
        ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
        return ids;
    }

private:
    static cv::aruco::DetectorParameters parameters() {
        // Use the same threshold and cell sampling settings as T5/aruco_node.py.
        cv::aruco::DetectorParameters options;
        options.adaptiveThreshWinSizeMin = 5;
        options.adaptiveThreshWinSizeMax = 19;
        options.adaptiveThreshWinSizeStep = 14;
        options.minDistanceToBorder = 1;
        options.perspectiveRemovePixelPerCell = 6;
        options.perspectiveRemoveIgnoredMarginPerCell = 0.20;
        return options;
    }

#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7
    cv::aruco::ArucoDetector detector_;
#else
    cv::Ptr<cv::aruco::Dictionary> dictionary_;
    cv::Ptr<cv::aruco::DetectorParameters> parameters_;
#endif
};
