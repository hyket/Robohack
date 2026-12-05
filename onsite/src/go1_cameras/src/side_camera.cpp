#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <UnitreeCameraSDK.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Image = sensor_msgs::msg::CompressedImage;

class SideCamera : public rclcpp::Node {
public:
    SideCamera()
        : Node("side_camera", rclcpp::NodeOptions().start_parameter_services(false)) {
        const auto side = declare_parameter<std::string>("side", "");
        if (side != "left" && side != "right") {
            throw std::invalid_argument("Set side to left or right");
        }

        device_ = declare_parameter<int>("device", 0);
        frame_id_ = declare_parameter<std::string>("frame_id", side + "_side_camera");
        const int fps = declare_parameter<int>("publish_fps", 10);
        jpeg_quality_ = declare_parameter<int>("jpeg_quality", 85);
        snapshot_ = declare_parameter<bool>("snapshot_mode", false);
        if (device_ < 0 || frame_id_.empty() || fps < 1 || fps > 30 ||
            jpeg_quality_ < 1 || jpeg_quality_ > 100) {
            throw std::invalid_argument(
                "Require a nonnegative device, nonempty frame_id, publish_fps in [1, 30] "
                "and jpeg_quality in [1, 100]");
        }
        period_ = std::chrono::nanoseconds(1s) / fps;

        rclcpp::QoS qos = rclcpp::SensorDataQoS().keep_last(1);
        if (snapshot_) {
            qos.reliable().transient_local();
        }
        publisher_ = create_publisher<Image>("/camera/" + side + "/image_raw/compressed", qos);
    }

    void capture() {
        UnitreeCamera camera(device_);
        if (!camera.isOpened()) {
            throw std::runtime_error("Cannot open /dev/video" + std::to_string(device_));
        }
        camera.setRawFrameSize(cv::Size(1856, 800));
        camera.setRawFrameRate(30);
        if (!camera.startCapture()) {
            throw std::runtime_error("Unitree Camera SDK failed to start capture");
        }
        RCLCPP_INFO(get_logger(), "Capturing /dev/video%d (SDK position %d) on %s",
                    device_, camera.getPosNumber(), publisher_->get_topic_name());
        try {
            publish_frames(camera);
        } catch (...) {
            camera.stopCapture();
            throw;
        }
        camera.stopCapture();
    }

    bool is_snapshot() const { return snapshot_; }

private:
    void publish_frames(UnitreeCamera& camera) {
        cv::Mat frame;
        std::chrono::microseconds previous_stamp{};
        auto deadline = Clock::now() + 5s;
        auto next_publish = Clock::now();

        while (rclcpp::ok()) {
            std::chrono::microseconds sdk_stamp{};
            if (!camera.getRawFrame(frame, sdk_stamp) || frame.empty() ||
                sdk_stamp <= 0us || sdk_stamp == previous_stamp) {
                if (Clock::now() >= deadline) {
                    throw std::runtime_error("No fresh camera frame received in 5 seconds");
                }
                std::this_thread::sleep_for(5ms);
                continue;
            }

            previous_stamp = sdk_stamp;
            const auto received_at = Clock::now();
            deadline = received_at + 5s;
            if (received_at < next_publish) {
                continue;
            }

            Image image;
            const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(sdk_stamp);
            image.header.stamp = rclcpp::Time(stamp.count(), RCL_SYSTEM_TIME);
            image.header.frame_id = frame_id_;
            image.format = "jpeg";
            // Encode before the next SDK read can reuse the frame buffer.
            if (!cv::imencode(".jpg", frame, image.data, {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_})) {
                throw std::runtime_error("JPEG encoding failed");
            }
            if (!rclcpp::ok()) {
                return;
            }
            publisher_->publish(image);
            if (snapshot_) {
                RCLCPP_INFO(get_logger(), "Published one JPEG (%zu bytes)", image.data.size());
                return;
            }
            if (received_at - next_publish >= period_) {
                next_publish = received_at;
            }
            next_publish += period_;
        }
    }

    int device_;
    int jpeg_quality_;
    bool snapshot_;
    std::string frame_id_;
    std::chrono::nanoseconds period_;
    rclcpp::Publisher<Image>::SharedPtr publisher_;
};
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        const auto camera = std::make_shared<SideCamera>();
        camera->capture();
        if (camera->is_snapshot() && rclcpp::ok()) {
            rclcpp::spin(camera);
        }
    } catch (const std::exception& error) {
        if (rclcpp::ok()) {
            RCLCPP_ERROR(rclcpp::get_logger("side_camera"), "%s", error.what());
            result = 1;
        }
    }
    rclcpp::shutdown();
    return result;
}
