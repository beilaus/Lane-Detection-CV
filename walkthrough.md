# Lane Detection CV: Project Roadmap & Walkthrough

This document provides a step-by-step guide for the development of the high-performance lane detection perception engine. The project is divided into four distinct phases.

---

## Phase 1: Infrastructure & Data Ingestion
The goal is to establish a reliable data pipeline to feed our perception engine.

1.  **Environment Setup**: Install ROS2, OpenCV, and build dependencies.
2.  **Video Publisher Node**:
    *   Implement `video_publisher.cpp` to read mp4 files using OpenCV.
    *   Integrate `cv_bridge` to convert OpenCV matrices to ROS2 `Image` messages.
    *   Configure `CMakeLists.txt` for compilation and target installation.
3.  **Verification**: Confirm that the video is successfully broadcasting over the `/video_frames` topic using `ros2 topic echo` and `rviz2`.

---

## Phase 2: Image Processing & Geometric Normalization
This phase focuses on isolating the lane markings and transforming the perspective for mathematical analysis.

1.  **Lane Perception Node (Skeleton)**: Create the main perception node that subscribes to `/video_frames`.
2.  **Color Space & Thresholding**:
    *   Convert frames to HLS/Grayscale.
    *   Implement custom thresholding logic to isolate white and yellow lane lines.
3.  **Inverse Perspective Mapping (IPM)**:
    *   Define source and destination points for warping.
    *   Implement `cv::warpPerspective` to create the top-down Bird's Eye View (BEV).
4.  **Verification**: View the BEV binary image in `rviz2` to ensure lane lines appear parallel and noise is minimized.

---

## Phase 3: The Perception Engine (Manual C++ Math)
The core of the project where we extract the mathematical model of the lanes.

1.  **Histogram-based Base Detection**: Implement a histogram of the lower half of the BEV image to find the x-coordinates where lanes begin.
2.  **Sliding Window Algorithm**:
    *   Write a custom C++ algorithm to march windows up the image.
    *   Efficiently extract pixel indices for both left and right lanes.
3.  **Polynomial Curve Fitting**:
    *   Implement a Least Squares solver to fit a 2nd-degree polynomial ($ax^2 + bx + c$) to the extracted pixels.
4.  **Verification**: Overlay the fitted polynomials onto the BEV image for visual confirmation.

---

## Phase 4: Telemetry & Real-World Translation
Converting pixel data into actionable physics for the vehicle.

1.  **Curvature Derivation**: Implement the math to calculate the radius of curvature in meters.
2.  **Vehicle Offset Calculation**: Determine the distance from the vehicle center to the lane center.
3.  **Telemetry Publisher**: Create a custom ROS2 message and publish the final telemetry data.
4.  **Final Visualization**: Project the detected lane back onto the original un-warped video feed for a "finished product" view.
5.  **Performance Optimization**: Profile the code to ensure the entire pipeline runs in <10ms.
