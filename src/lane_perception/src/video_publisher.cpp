
#include <chrono>
#include <cstring>
#include <memory>
#include <opencv2/opencv.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/msg/image.hpp>

// This class reads from a video file, converts it to a ROS2 image message,
// and publishes it to the topic "video_frames".

class VideoPublisher : public rclcpp::Node {
public:
  VideoPublisher() : rclcpp::Node("video_publisher") {
    publisher_ =
        this->create_publisher<sensor_msgs::msg::Image>("video_frames", 10);
    // Will publish to topic 'video_frames' and hold
    // buffer of up to 10 frames before overwriting.
    RCLCPP_INFO(this->get_logger(), "Loaded test_video.mp4 as source video file!");
    cap_.open("/home/beilaus/lane-detection/data/test_video.mp4");

    timer_ = this->create_wall_timer(std::chrono::milliseconds(33), [this]() { this->timer_callback(); });
  }

private:
  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::Image>> publisher_;
  std::shared_ptr<rclcpp::TimerBase> timer_;
  cv::VideoCapture cap_;

  // Handles one frame per call, reads it and publishes it to the topic.
  void timer_callback() {
    cv::Mat frame;

    // Reads the frame from cap_ into frame,
    // and loops over to the beginning once covered all frames
    if (!cap_.read(frame)) {
      cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
    }
    if (frame.empty()) {
      return; // Skips cycle and waits for the next loop.
    }

    auto msg = sensor_msgs::msg::Image();
    msg.header.stamp = this->now(); // Capturing current time
    msg.header.frame_id = "camera_link";
    msg.height = frame.rows;
    msg.width = frame.cols;
    msg.encoding = "bgr8"; // Opencv uses blue-green-red format
    msg.step = frame.step;

    // Transferring image from frame to msg.data, using std::memcpy
    size_t size = frame.step * frame.rows; // Mat is row-majored.
    msg.data.resize(size);
    std::memcpy(msg.data.data(), frame.data, size);

    // Publishing to topic
    publisher_->publish(msg);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  // Create the node as a shared ptr
  auto node = std::make_shared<VideoPublisher>();
  rclcpp::spin(node); // Spins until receives stop command.
  if (rclcpp::ok())
    rclcpp::shutdown();
  return 0;
}
