#include <chrono>
#include <stdexcept>
#include <string>
#include <thread>
#include <UnitreeCameraSDK.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

using namespace std::chrono_literals;
using Image = sensor_msgs::msg::CompressedImage;

Image capture_one(rclcpp::Node &node, int device, const std::string &frame_id)
{
    UnitreeCamera camera(device);
    if (!camera.isOpened())
        throw std::runtime_error("Cannot open camera device " + std::to_string(device));

    camera.setRawFrameSize(cv::Size(1856, 800));
    camera.setRawFrameRate(30);
    camera.startCapture();

    cv::Mat frame;
    std::chrono::microseconds sdk_time{};
    auto deadline = std::chrono::steady_clock::now() + 5s;
    Image message;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        if (camera.getRawFrame(frame, sdk_time) && !frame.empty()) {
            message.header.stamp = node.now();
            // Encode while the SDK buffer is still valid.
            message.header.frame_id = frame_id;
            message.format = "jpeg";
            bool encoded = cv::imencode(".jpg", frame, message.data,
                                        {cv::IMWRITE_JPEG_QUALITY, 85});
            camera.stopCapture();
            if (!encoded)
                throw std::runtime_error("JPEG encoding failed");
            return message;
        }
        std::this_thread::sleep_for(5ms);
    }
    camera.stopCapture();
    throw std::runtime_error("No camera frame received within 5 seconds or capture interrupted");
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("snapshot");
    int result = 0;
    try {
        int device = node->declare_parameter<int>("device", 0);
        auto frame_id = node->declare_parameter<std::string>("frame_id", "side_camera");
        auto publisher = node->create_publisher<Image>(
            "image_raw/compressed", rclcpp::QoS(1).reliable().transient_local());
        auto image = capture_one(*node, device, frame_id);
        publisher->publish(image);
        RCLCPP_INFO(node->get_logger(), "Published one JPEG (%zu bytes) on %s. Ctrl+C to exit.",
                    image.data.size(), publisher->get_topic_name());
        // Keep the sample available to late transient-local subscribers.
        rclcpp::spin(node);
    } catch (const std::exception &error) {
        RCLCPP_ERROR(node->get_logger(), "%s", error.what());
        result = 1;
    }
    rclcpp::shutdown();
    return result;
}
