#include "detector.hpp"

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <utility>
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

constexpr int64_t confirmation_window_ns = 500'000'000;

struct PreviousFrame {
    int64_t stamp_ns = 0;
    std::vector<int> ids;
};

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
          detector_(startup_parameter<std::string>("dictionary", "DICT_4X4_50")),
          detections_(create_publisher<String>("/aruco/detections", 10)),
          summary_(create_publisher<String>("/aruco/unique_ids", rclcpp::QoS(1).transient_local())) {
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
                    start_attempt(*response);
                });
            finish_ = create_service<Trigger>("/aruco/finish_attempt",
                [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
                    finish_attempt(*response);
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
                process_frame(*frame, topic);
            }));
    }

    void start_attempt(Trigger::Response& response) {
        if (attempt_start_) {
            response.message = "An attempt is already active";
            return;
        }
        attempt_start_ = now().nanoseconds();
        previous_frames_.clear();
        seen_.clear();
        summary_->publish(id_message(seen_));
        response.success = true;
        response.message = "ArUco attempt started";
    }

    void finish_attempt(Trigger::Response& response) {
        attempt_start_.reset();
        const auto final_ids = id_message(seen_);
        summary_->publish(final_ids);
        response.success = true;
        response.message = final_ids.data;
    }

    void process_frame(const Frame& frame, const std::string& topic) {
        std::vector<int> ids;
        try {
            ids = detector_.detect(frame.data);
        } catch (const cv::Exception& error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
                "Invalid frame on %s: %s", topic.c_str(), error.what());
            return;
        }
        if (!ids.empty()) {
            detections_->publish(id_message(ids));
        }

        const auto previous_size = seen_.size();
        if (snapshot_) {
            seen_.insert(ids.begin(), ids.end());
        } else if (const auto stamp_ns = attempt_frame_stamp(frame)) {
            confirm_ids(previous_frames_[topic], *stamp_ns, std::move(ids));
        }
        if (seen_.size() != previous_size) {
            summary_->publish(id_message(seen_));
        }
    }

    std::optional<int64_t> attempt_frame_stamp(const Frame& frame) const {
        const auto& stamp = frame.header.stamp;
        if (!attempt_start_ || stamp.sec < 0 || stamp.nanosec >= 1'000'000'000) {
            return std::nullopt;
        }
        // Compare capture time so queued frames from before the start cannot affect the score.
        const auto stamp_ns = rclcpp::Time(stamp).nanoseconds();
        if (stamp_ns == 0 || stamp_ns < *attempt_start_) {
            return std::nullopt;
        }
        return stamp_ns;
    }

    void confirm_ids(PreviousFrame& previous, int64_t stamp_ns, std::vector<int> ids) {
        if (stamp_ns <= previous.stamp_ns) {
            return;
        }
        // The detector returns sorted IDs. Count the ones seen in both frames from this camera.
        if (stamp_ns - previous.stamp_ns <= confirmation_window_ns) {
            std::set_intersection(previous.ids.begin(), previous.ids.end(), ids.begin(), ids.end(),
                std::inserter(seen_, seen_.end()));
        }
        previous = {stamp_ns, std::move(ids)};
    }

    const bool snapshot_;
    MarkerDetector detector_;
    std::optional<int64_t> attempt_start_;
    std::map<std::string, PreviousFrame> previous_frames_;
    std::set<int> seen_;
    rclcpp::Publisher<String>::SharedPtr detections_;
    rclcpp::Publisher<String>::SharedPtr summary_;
    std::vector<rclcpp::Subscription<Frame>::SharedPtr> inputs_;
    rclcpp::Service<Trigger>::SharedPtr start_;
    rclcpp::Service<Trigger>::SharedPtr finish_;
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
