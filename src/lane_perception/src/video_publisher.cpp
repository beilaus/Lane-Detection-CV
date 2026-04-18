
#include <chrono>
#include <functional>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

class VideoPublisher : public rclcpp::Node {
public:
  VideoPublisher() : rclcpp::Node("video_publisher") {
    // 1. Create your publisher here:
    publisher_ =
        this->create_publisher<sensor_msgs::msg::Image>("video_frames", 10);

    // 2. Open your video file:
    cap_.open("/path/to/your/video.mp4");

    // 3. Create your timer (runs every 33ms):
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(33),
        std::bind(&VideoPublisher::timer_callback, this));
  }

private:
  void timer_callback() {
    cv::Mat frame;
    // A. Read the frame from cap_ into frame

    // B. If reading fails (at the end), go back to frame 0

    // C. Build the Message:
    auto msg = sensor_msgs::msg::Image();
    msg.height = frame.rows;
    msg.width = frame.cols;
    msg.encoding = "bgr8";
    msg.step = frame.step;

    // D. Pixel Transfer:
    msg.data.assign(frame.datastart, frame.dataend);

    // E. Publish!
  }

  // These keep the tools alive:
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  cv::VideoCapture cap_;
};

int main(int argc, char **argv) {
  // I. Initialize ROS2
  // II. Create the Node (as a shared_ptr)
  // III. Spin the Node
  // IV. Shutdown
  return 0;
}
