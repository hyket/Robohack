#include "detector.hpp"

#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace {
using Frame = sensor_msgs::msg::CompressedImage;
using String = std_msgs::msg::String;
using Trigger = std_srvs::srv::Trigger;

template<class Range>
String id_message(const Range& ids) {
    std::ostringstream out;
    out << "{\"ids\":[";
    bool first = true;
    for (int id : ids) {
        if (!first) {
            out << ',';
        }
        out << id;
        first = false;
    }
    out << "]}";
    String message;
    message.data = out.str();
    return message;
}

class ArucoNode : public rclcpp::Node {
public:
    ArucoNode()
        : Node("go1_aruco"),
          snapshot_(startup_parameter<bool>("snapshot_mode", false)),
          detector_(startup_parameter<std::string>("dictionary", "DICT_4X4_50")) {
        current_ = create_publisher<String>("/aruco/detections", 10);
        summary_ = create_publisher<String>("/aruco/unique_ids", rclcpp::QoS(1).transient_local());
        summary_->publish(id_message(seen_));

        rclcpp::QoS input_qos = rclcpp::SensorDataQoS().keep_last(1);
        if (snapshot_) {
            input_qos.reliable().transient_local();
        }
        subscribe("/camera/left/image_raw/compressed", input_qos);
        subscribe("/camera/right/image_raw/compressed", input_qos);

        if (!snapshot_) {
            subscribe("/camera/front/color/image_raw/compressed", input_qos);
            start_ = create_service<Trigger>("/aruco/start_attempt",
                [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
                    if (active_) {
                        response->message = "An attempt is already active";
                        return;
                    }
                    attempt_start_ = now().nanoseconds();
                    seen_.clear();
                    active_ = true;
                    summary_->publish(id_message(seen_));
                    response->success = true;
                    response->message = "ArUco attempt started";
                });
            finish_ = create_service<Trigger>("/aruco/finish_attempt",
                [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
                    active_ = false;
                    const auto final_ids = id_message(seen_);
                    summary_->publish(final_ids);
                    response->success = true;
                    response->message = final_ids.data;
                });
        }
    }

private:
    template<class T>
    T startup_parameter(const std::string& name, const T& value) {
        rcl_interfaces::msg::ParameterDescriptor description;
        description.read_only = true;
        return declare_parameter<T>(name, value, description);
    }

    void subscribe(const std::string& topic, const rclcpp::QoS& qos) {
        inputs_.push_back(create_subscription<Frame>(
            topic, qos, [this, topic](Frame::ConstSharedPtr frame) {
                try {
                    const auto ids = detector_.detect(frame->data);
                    if (ids.empty()) {
                        return;
                    }
                    current_->publish(id_message(ids));
                    // A frame buffered before the start service must not enter the new attempt.
                    const auto stamp = rclcpp::Time(frame->header.stamp).nanoseconds();
                    if (snapshot_ || (active_ && stamp >= attempt_start_)) {
                        const auto previous_size = seen_.size();
                        seen_.insert(ids.begin(), ids.end());
                        if (seen_.size() != previous_size) {
                            summary_->publish(id_message(seen_));
                        }
                    }
                } catch (const std::exception& error) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                        "Invalid frame on %s: %s", topic.c_str(), error.what());
                }
            }));
    }

    bool snapshot_;
    MarkerDetector detector_;
    bool active_ = false;
    int64_t attempt_start_ = 0;
    std::set<int> seen_;
    std::vector<rclcpp::Subscription<Frame>::SharedPtr> inputs_;
    rclcpp::Publisher<String>::SharedPtr current_, summary_;
    rclcpp::Service<Trigger>::SharedPtr start_, finish_;
};
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        rclcpp::spin(std::make_shared<ArucoNode>());
    } catch (const std::exception& error) {
        RCLCPP_ERROR(rclcpp::get_logger("go1_aruco"), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
