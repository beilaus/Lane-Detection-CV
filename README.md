







# ROS2 Lane Detection
Building a fast lane detection engine from scratch. The goal is to process high-speed highway and F1 footage efficiently using C++20 and ROS2.

### Demonstration
Watch the system in action:

https://github.com/user-attachments/assets/142e93e0-926b-4803-8bed-b53dd02af528

### The Approach
- **Clean Split**: Keeping ROS2 process separate from the actual math logic.
- **Speed**: Focusing on C++ performance to keep latency low.
- **Math**: Doing the actual calculations for lane positions and curvature manually.

### The Pipeline Architecture
1. **Camera Calibration & IPM**: `cv::getPerspectiveTransform` to convert the dashcam perspective into a 2D "Bird's Eye View".
2. **Feature Extraction**: Using the HLS color space (focusing on the saturation channel) combined with Binary Thresholding to isolate road lines.
3. **Histogram Anchor Detection**: Summing columns in the bottom half of the image to find the starting bases of the left and right lanes.
4. **Temporal Smoothing (Persistence)**: Low-pass filter (`alpha = 0.1`) on the anchors to ensure the lane tracking survives "Empty Road" sections and dashed-line gaps without snapping.
5. **Sliding Window Search**: 9-window vertical climb to extract dense `(x, y)` coordinate vectors for both lanes.
6. **SVD Polynomial Fitting**: Using OpenCV's `cv::solve` to calculate the Least Squares 2nd-degree polynomials ($x = Ay^2 + By + C$).
7. **Overlay & Inverse Warp**: Generating the green drivable area and warping it back into standard 3D camera space using the Inverse Matrix.

### The Roadmap
- [x] High-speed video publishing.
- [x] Perspective warping (Bird's Eye View).
- [x] Sliding window lane tracking & Polynomial Fitting.
- [ ] Advanced Feature Extraction (Sobel Edge Detection & L-Channel).
- [ ] Real-world telemetry output.
