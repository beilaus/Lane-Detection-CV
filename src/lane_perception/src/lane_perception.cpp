#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

// This class subscribes to the 'video_frames' topic,
// and displays the image onto the screen.
class LanePerceptionNode : public rclcpp::Node {
public:
  LanePerceptionNode() : Node("lane_perception") {
    // Subscribes to the topic 'video_frames'
    subscriber_ = this->create_subscription<sensor_msgs::msg::Image>(
        "video_frames", 10,
        std::bind(&LanePerceptionNode::image_callback, this,
                  std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
                "\033[1;32mLane Perception Node Initialized!\033[0m");
  }

private:
  std::shared_ptr<rclcpp::Subscription<sensor_msgs::msg::Image>> subscriber_;

    // =======================================================================
    // DISCLAIMER: CAMERA CALIBRATION
    // TODO: Currently, the 4 source points for perspective warping are manually
    // tuned based on a standard forward-facing dashcam perspective. In the future,
    // this will be replaced with more precise algorithms such as Auto-Calibration
    // (Vanishing Point detection) or Exact Extrinsic Camera Matrices to be fully
    // generalized for any camera angle.
    // =======================================================================

  void image_callback(const std::shared_ptr<sensor_msgs::msg::Image> msg) {
    try {
      // Access the frame data from shared memory
      cv::Mat frame = cv_bridge::toCvShare(msg, "bgr8")->image;
      int w = frame.cols;
      int h = frame.rows;
      cv::Point2f src_pts[4] = {
        {w * 0.45f, h * 0.65f},
        {w * 0.55f, h * 0.65f},
        {w * 0.95f, h * 0.95f},
        {w * 0.05f, h * 0.95f}
      };

      cv::Point2f dest_pts[4] = {
        {w * 0.2f, 0.0f},
        {w * 0.8f, 0.0f},
        {w * 0.80f, (float)h},
        {w * 0.2f, (float)h}
      };

      cv::Mat mat = cv::getPerspectiveTransform(src_pts, dest_pts);
      cv::Mat warped_frame;
      cv::warpPerspective(frame, warped_frame, mat, cv::Size(w, h)); // Birds eye view angle

      cv::Mat hls_frame;
      cv::cvtColor(warped_frame, hls_frame, cv::COLOR_BGR2HLS); // Hue-Light-Saturation
      cv::Mat s_channel;
      cv::extractChannel(hls_frame, s_channel, 2); // Saturation only, blacks and whites

      cv::Mat binary;
      cv::threshold(s_channel, binary, 150, 255, cv::THRESH_BINARY);

      cv::Mat vis_frame = draw_trapezoid_frame(frame, src_pts);
      

      // Opens the frame windows
      cv::imshow("Binary frame", binary);
      cv::imshow("Saturation Frame", s_channel);
      // cv::imshow("Source Points", vis_frame);
      // cv::imshow("Warped Frame", warped_frame);
      // cv::imshow("Lane Perception", frame);
      cv::waitKey(1);
    }
    catch (cv_bridge::Exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Could not convert '%s' to 'bgr8'.",
      msg->encoding.c_str());
    }
  }

  cv::Mat draw_trapezoid_frame(cv::Mat frame, cv::Point2f src_pts[4]) {
    cv::Mat vis_frame = frame.clone();
    for (int i = 0; i < 4; i++) {
      cv::circle(vis_frame, src_pts[i], 5, cv::Scalar(0, 0, 255), -1);
      cv::line(vis_frame, src_pts[i], src_pts[(i + 1) % 4], cv::Scalar(0, 255, 0), 2);
    }
    return vis_frame;
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<LanePerceptionNode>();
  rclcpp::spin(node);

  if (rclcpp::ok())
    rclcpp::shutdown();
  return 0;
}


