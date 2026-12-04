#pragma once

#include <algorithm>
#include <cstdint>
#include <vector>
#include <opencv2/imgcodecs.hpp>
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7
#include <opencv2/objdetect/aruco_detector.hpp>
#else
#include <opencv2/aruco.hpp>
#endif

class SideMarkerDetector {
public:
    SideMarkerDetector() {
        // Match the threshold and cell sampling settings of T5/aruco_node.py.
        cv::aruco::DetectorParameters p;
        p.adaptiveThreshWinSizeMin = 5;
        p.adaptiveThreshWinSizeMax = 19;
        p.adaptiveThreshWinSizeStep = 14;
        p.minDistanceToBorder = 1;
        p.perspectiveRemovePixelPerCell = 6;
        p.perspectiveRemoveIgnoredMarginPerCell = 0.20;
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7
        detector_.setDetectorParameters(p);
#else
        parameters_ = cv::makePtr<cv::aruco::DetectorParameters>(p);
#endif
    }

    std::vector<int> detect(const std::vector<uint8_t>& data) {
        cv::Mat gray = cv::imdecode(data, cv::IMREAD_GRAYSCALE);
        if (gray.empty())
            CV_Error(cv::Error::StsBadArg, "Cannot decode compressed frame");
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
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7
    cv::aruco::ArucoDetector detector_{cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50)};
#else
    cv::Ptr<cv::aruco::Dictionary> dictionary_ =
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    cv::Ptr<cv::aruco::DetectorParameters> parameters_;
#endif
};
