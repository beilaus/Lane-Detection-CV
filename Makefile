# --- Lane-Detection-CV Makefile ---

.PHONY: build clean run hz launch

# Build the workspace
build:
	bash -c "source /opt/ros/jazzy/setup.bash && colcon build --symlink-install"

# Cleans the build install log history
clean:
	rm -rf build/ install/ log/

# Run the video publisher node
run:
	bash -c "source install/setup.bash && ros2 run lane_perception video_publisher"

# Launch both nodes together
launch:
	bash -c "source install/setup.bash && ros2 launch lane_perception lane_detection.launch.py"

# Check the frequency of the video frames topic
hz:
	bash -c "source /opt/ros/jazzy/setup.bash && ros2 topic hz /video_frames"
