# ROS2 Lane Detection
Building a fast lane detection engine from scratch. The goal is to process high-speed highway and F1 footage in under 10ms using C++20 and ROS2.
### The Approach
- **Clean Split**: Keeping ROS2 process separate from the actual math logic.
- **Speed**: Focusing on C++ performance to keep latency low.
- **Math**: Doing the actual calculations for lane positions and curvature manually.
### The Roadmap
- [ ] High-speed video publishing.
- [ ] Perspective warping (Bird's Eye View).
- [ ] Sliding window lane tracking.
- [ ] Real-world telemetry output.