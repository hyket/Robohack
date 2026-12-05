#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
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
constexpr int capture_fps = 30;
constexpr auto sdk_timeout = 10s;

class CaptureWatchdog {
public:
    CaptureWatchdog() : worker_([this] { wait_for_capture(); }) {}

    ~CaptureWatchdog() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            finished_ = true;
        }
        finished_condition_.notify_one();
        worker_.join();
    }

    void refresh() {
        std::lock_guard<std::mutex> lock(mutex_);
        deadline_ = Clock::now() + sdk_timeout;
    }

private:
    void wait_for_capture() {
        std::unique_lock<std::mutex> lock(mutex_);
        while (!finished_) {
            const auto deadline = deadline_;
            finished_condition_.wait_until(lock, deadline);
            if (!finished_ && Clock::now() >= deadline_) {
                // The SDK can block inside getRawFrame() or stopCapture(). Exit without calling it again.
                std::fputs("side_camera: capture stalled for 10 seconds, exiting\n", stderr);
                std::_Exit(EXIT_FAILURE);
            }
        }
    }

    std::mutex mutex_;
    std::condition_variable finished_condition_;
    bool finished_ = false;
    Clock::time_point deadline_ = Clock::now() + sdk_timeout;
    std::thread worker_;
};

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
        if (device_ < 0 || frame_id_.empty() || fps < 1 || fps > capture_fps ||
            jpeg_quality_ < 1 || jpeg_quality_ > 100) {
            throw std::invalid_argument(
                "Require a nonnegative device, nonempty frame_id, publish_fps in [1, 30] "
                "and jpeg_quality in [1, 100]");
        }
        publish_period_ = std::chrono::nanoseconds(1s) / fps;

        rclcpp::QoS qos = rclcpp::SensorDataQoS().keep_last(1);
        if (snapshot_) {
            qos.reliable().transient_local();
        }
        publisher_ = create_publisher<Image>("/camera/" + side + "/image_raw/compressed", qos);
    }

    void capture() {
        CaptureWatchdog watchdog;
        UnitreeCamera camera(device_);
        if (!camera.isOpened()) {
            throw std::runtime_error("Cannot open /dev/video" + std::to_string(device_));
        }
        camera.setRawFrameSize(cv::Size(1856, 800));
        camera.setRawFrameRate(capture_fps);
        if (!camera.startCapture()) {
            throw std::runtime_error("Unitree Camera SDK failed to start capture");
        }
        watchdog.refresh();
        RCLCPP_INFO(get_logger(), "Capturing /dev/video%d (SDK position %d) on %s",
                    device_, camera.getPosNumber(), publisher_->get_topic_name());
        try {
            publish_frames(camera, watchdog);
        } catch (...) {
            camera.stopCapture();
            throw;
        }
        camera.stopCapture();
    }

    bool is_snapshot() const { return snapshot_; }

private:
    void publish_frames(UnitreeCamera& camera, CaptureWatchdog& watchdog) {
        cv::Mat frame;
        std::chrono::microseconds previous_stamp{};
        auto last_fresh_frame = Clock::now();
        auto next_publish = last_fresh_frame;

        while (rclcpp::ok()) {
            std::chrono::microseconds sdk_stamp{};
            // The SDK waits for a frame. Check elapsed time after it returns.
            const bool received = camera.getRawFrame(frame, sdk_stamp);
            const auto received_at = Clock::now();
            if (!rclcpp::ok()) {
                return;
            }
            if (!received || frame.empty() || sdk_stamp <= 0us || sdk_stamp == previous_stamp) {
                if (received_at - last_fresh_frame >= 5s) {
                    throw std::runtime_error("Camera SDK produced no fresh frames for 5 seconds");
                }
                std::this_thread::sleep_for(5ms);
                continue;
            }

            previous_stamp = sdk_stamp;
            last_fresh_frame = received_at;
            watchdog.refresh();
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
            // Skip missed publishing slots after a long delay.
            if (received_at - next_publish >= publish_period_) {
                next_publish = received_at;
            }
            next_publish += publish_period_;
        }
    }

    int device_;
    int jpeg_quality_;
    bool snapshot_;
    std::string frame_id_;
    std::chrono::nanoseconds publish_period_;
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
