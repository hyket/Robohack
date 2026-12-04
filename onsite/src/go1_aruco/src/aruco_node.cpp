#include "detector.hpp"

#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/string.hpp>

template<class Range>
std_msgs::msg::String id_message(const Range& ids) {
    std::ostringstream out;
    out << "{\"ids\":[";
    bool first = true;
    for (int id : ids) {
        if (!first) out << ',';
        out << id;
        first = false;
    }
    out << "]}";
    std_msgs::msg::String message;
    message.data = out.str();
    return message;
}

class ArucoNode : public rclcpp::Node {
    using Frame = sensor_msgs::msg::CompressedImage;
    using String = std_msgs::msg::String;
public:
    ArucoNode() : Node("go1_aruco") {
        current_ = create_publisher<String>("/aruco/detections", 10);
        summary_ = create_publisher<String>("/aruco/unique_ids", rclcpp::QoS(1).transient_local());
        summary_->publish(id_message(seen_));
        rclcpp::QoS input_qos = rclcpp::SensorDataQoS().keep_last(1);
        if (declare_parameter<bool>("snapshot_mode", false))
            input_qos.reliable().transient_local();
        for (const std::string side : {"left", "right"}) {
            const auto topic = "/camera/" + side + "/image_raw/compressed";
            inputs_.push_back(create_subscription<Frame>(
                topic, input_qos,
                [this, side](Frame::ConstSharedPtr msg) {
                    try {
                        const auto ids = detector_.detect(msg->data);
                        if (ids.empty()) return;
                        current_->publish(id_message(ids));
                        const auto previous_size = seen_.size();
                        seen_.insert(ids.begin(), ids.end());
                        if (seen_.size() != previous_size)
                            summary_->publish(id_message(seen_));
                    } catch (const cv::Exception& e) {
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                            "Invalid %s camera frame: %s", side.c_str(), e.what());
                    }
                }));
        }
    }
private:
    SideMarkerDetector detector_;
    std::set<int> seen_;
    std::vector<rclcpp::Subscription<Frame>::SharedPtr> inputs_;
    rclcpp::Publisher<String>::SharedPtr current_, summary_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArucoNode>());
    rclcpp::shutdown();
}
