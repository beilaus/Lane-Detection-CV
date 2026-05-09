#include <algorithm>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/core.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>
// #include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <vector>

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

  int last_left_x_ = -1;
  int last_right_x_ = -1;
  float alpha_ = 0.1f;

  void image_callback(const std::shared_ptr<sensor_msgs::msg::Image> msg) {
    try {
      // Access the frame data from shared memory
      cv::Mat frame = cv_bridge::toCvShare(msg, "bgr8")->image;
      int w = frame.cols;
      int h = frame.rows;

      // =======================================================================
      // DISCLAIMER: CAMERA CALIBRATION
      // TODO: Currently, the 4 source points for perspective warping are manually
      // tuned based on a standard forward-facing dashcam perspective.
      // This will be replaced in the future with more precise algorithms such as Auto-Calibration
      // or Exact Extrinsic Camera Matrices to apply to any camera angle
      // =======================================================================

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
      cv::Mat minv = cv::getPerspectiveTransform(dest_pts, src_pts); // Inverse matrix
      cv::Mat warped_frame;
      cv::warpPerspective(frame, warped_frame, mat, cv::Size(w, h)); // Birds eye view angle

      cv::Mat hls_frame;
      cv::cvtColor(warped_frame, hls_frame, cv::COLOR_BGR2HLS); // Hue-Light-Saturation for warped frame

      cv::Mat s_channel;
      cv::extractChannel(hls_frame, s_channel, 2); // Saturation only, blacks and whites

      cv::Mat binary;
      cv::threshold(s_channel, binary, 100, 255, cv::THRESH_BINARY); // Binary black and white

      cv::Mat bottom_half = binary(
        cv::Range(binary.rows/2, binary.rows), // Halving the rows to get more accurate data
        cv::Range(0, binary.cols)
      );

      std::vector<int> histogram(binary.cols, 0);
      for(int x = 0; x < bottom_half.cols; x++){
        for(int y = 0; y < bottom_half.rows; y++){
          if(bottom_half.at<uchar>(y,x) == 255){
            histogram[x]++;
          }
        }
      }
      int mid = histogram.size()/2;
      // Finds peak on left half, returns iterator
      auto max_left_half = std::max_element(histogram.begin(), histogram.begin() + mid);
      // Finds peak on right half, returns iterator
      auto max_right_half = std::max_element(histogram.begin() + mid, histogram.end());

      int left = std::distance(histogram.begin(), max_left_half);
      int right = std::distance(histogram.begin(), max_right_half);

      // Temporal Smoothing (Persistence)
      if (last_left_x_ == -1) {
        // Very first frame if it happens to be empty
        last_left_x_ = (histogram[left] > 10) ? left : w / 4;
        last_right_x_ = (histogram[right] > 10) ? right : (w * 3) / 4;
      } 
      else {
        // Only update if we actually found a peak, otherwise coast on memory
        if (histogram[left] > 10) {
            last_left_x_ = (int)((1.0f - alpha_) * last_left_x_ + alpha_ * left);
        }
        if (histogram[right] > 10) {
            last_right_x_ = (int)((1.0f - alpha_) * last_right_x_ + alpha_ * right);
        }
      }

      int curr_left_lane_x = last_left_x_;
      int curr_right_lane_x = last_right_x_;

      // Sliding Window Pixel Search
      std::vector<int> left_x, left_y, right_x, right_y;
      find_lane_pixels(binary, curr_left_lane_x, curr_right_lane_x, left_x, left_y, right_x, right_y);

      // Polynomial Curve Fitting
      cv::Mat left_coeffs = fit_poly(left_x, left_y);
      cv::Mat right_coeffs = fit_poly(right_x, right_y);

      if (!left_coeffs.empty() && !right_coeffs.empty()) {
        float la = left_coeffs.at<float>(0,0);
        float lb = left_coeffs.at<float>(1,0);
        float lc = left_coeffs.at<float>(2,0);
        RCLCPP_INFO(this->get_logger(), "Left Lane: x = %.5fy^2 + %.3fy + %.1f", la, lb, lc);
      }

      // cv::Mat vis_frame = draw_trapezoid_frame(frame, src_pts);
      cv::Mat vis_frame = frame.clone();

      if (!left_coeffs.empty() && !right_coeffs.empty()) {
        vis_frame = draw_lane_area(vis_frame, left_coeffs, right_coeffs, minv);
      }

      // Display Results
      cv::imshow("Lane Perception", vis_frame);
      cv::waitKey(1);
    }
    catch (cv_bridge::Exception &e) {
      RCLCPP_ERROR(this->get_logger(), "Could not convert '%s' to 'bgr8'.",
      msg->encoding.c_str());
    }
  }

  cv::Mat draw_lane_area(cv::Mat &original_frame, cv::Mat &left_coeffs, 
                         cv::Mat &right_coeffs, cv::Mat &inverse_mat) {
    int h = original_frame.rows;
    int w = original_frame.cols;

    // Create a blank image to draw the BEV polygon on
    cv::Mat color_warp = cv::Mat::zeros(h, w, CV_8UC3);

    std::vector<cv::Point> pts_left;
    std::vector<cv::Point> pts_right;

    float la = left_coeffs.at<float>(0,0);
    float lb = left_coeffs.at<float>(1,0);
    float lc = left_coeffs.at<float>(2,0);

    float ra = right_coeffs.at<float>(0,0);
    float rb = right_coeffs.at<float>(1,0);
    float rc = right_coeffs.at<float>(2,0);

    // Generate x and y values for plotting the curves
    for (int y = 0; y < h; y++) {
        float f_y = (float)y;
        int left_x = (int)(la * f_y * f_y + lb * f_y + lc);
        int right_x = (int)(ra * f_y * f_y + rb * f_y + rc);
        pts_left.push_back(cv::Point(left_x, y));
        pts_right.push_back(cv::Point(right_x, y));
    }

    // Combine points to make a polygon (Right side must be reversed!)
    std::vector<cv::Point> pts;
    pts.insert(pts.end(), pts_left.begin(), pts_left.end());
    pts.insert(pts.end(), pts_right.rbegin(), pts_right.rend());

    // Draw the polygon in green
    std::vector<std::vector<cv::Point>> pts_arr = {pts};
    cv::fillPoly(color_warp, pts_arr, cv::Scalar(0, 255, 0));

    // Warp the blank back to original image space
    cv::Mat newwarp;
    cv::warpPerspective(color_warp, newwarp, inverse_mat, cv::Size(w, h));

    // Blend the result with the original image (0.3 transparency)
    cv::Mat result;
    cv::addWeighted(original_frame, 1.0, newwarp, 0.3, 0, result);
    return result;
  }

  // Finds all of the pixels belonging to the left lane and right lane and inserts them into the vectors.
  void find_lane_pixels(const cv::Mat &binary, int left_base, int right_base,
                        std::vector<int> &left_x, std::vector<int> &left_y,
                        std::vector<int> &right_x, std::vector<int> &right_y) {
    int h = binary.rows;
    int w = binary.cols;
    const int n_windows = 9;
    const int window_height = h / n_windows;
    const int margin = 50;
    const int min_pix = 25;

    int curr_left_x = left_base;
    int curr_right_x = right_base;

    cv::Mat vis_binary;
    cv::cvtColor(binary, vis_binary, cv::COLOR_GRAY2BGR);

    for (int window = 0; window < n_windows; window++) {
      int win_y_low = h - (window + 1) * window_height;
      int win_y_high = h - window * window_height;
      int win_xleft_low = curr_left_x - margin;
      int win_xleft_high = curr_left_x + margin;
      int win_xright_low = curr_right_x - margin;
      int win_xright_high = curr_right_x + margin;

      cv::rectangle(vis_binary, cv::Point(win_xleft_low, win_y_low),
                    cv::Point(win_xleft_high, win_y_high),
                    cv::Scalar(0, 255, 0), 2);
      cv::rectangle(vis_binary, cv::Point(win_xright_low, win_y_low),
                    cv::Point(win_xright_high, win_y_high),
                    cv::Scalar(0, 255, 0), 2);

      int left_sum_x = 0, left_count = 0;
      int right_sum_x = 0, right_count = 0;

      // Safe bounds to prevent scanning the entire image width
      int left_start = std::max(0, win_xleft_low);
      int left_end = std::min(w, win_xleft_high);
      int right_start = std::max(0, win_xright_low);
      int right_end = std::min(w, win_xright_high);

      for (int y = win_y_low; y < win_y_high; y++) {
        // Only scan pixels strictly inside the left box
        for (int x = left_start; x < left_end; x++) {
          if (binary.at<uchar>(y, x) == 255) {
            left_x.push_back(x);
            left_y.push_back(y);
            left_sum_x += x;
            left_count++;
          }
        }
        // Only scan pixels strictly inside the right box
        for (int x = right_start; x < right_end; x++) {
          if (binary.at<uchar>(y, x) == 255) {
            right_x.push_back(x);
            right_y.push_back(y);
            right_sum_x += x;
            right_count++;
          }
        }
      }

      if (left_count > min_pix) {
        curr_left_x = left_sum_x / left_count;
      }
      if (right_count > min_pix) {
        curr_right_x = right_sum_x / right_count;
      }
    }

    cv::imshow("Sliding Windows", vis_binary);
  }

  
  cv::Mat fit_poly(const std::vector<int>& x_coords, const std::vector<int>& y_coords) {
    if (x_coords.size() < 3) return cv::Mat(); // Need at least 3 points for a parabola

    // Create the Matrix M [y^2, y, 1] and Vector X [x]
    cv::Mat M(x_coords.size(), 3, CV_32F);
    cv::Mat X(x_coords.size(), 1, CV_32F);

    for (size_t i = 0; i < x_coords.size(); i++) {
        float y = (float)y_coords[i];
        M.at<float>(i, 0) = y * y;
        M.at<float>(i, 1) = y;
        M.at<float>(i, 2) = 1.0f;
        X.at<float>(i, 0) = (float)x_coords[i];
    }

    cv::Mat coeffs;
    
    cv::solve(M, X, coeffs, cv::DECOMP_SVD);
    return coeffs;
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


