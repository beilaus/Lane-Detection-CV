# --- Lane-Detection-CV Makefile ---

.PHONY: build clean run hz

# Build the workspace
build:
	bash -c "source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select lane_perception"

# Cleans the build install log history
clean:
	rm -rf build/ install/ log/

# Run the video publisher node
run:
	bash -c "source install/setup.bash && ros2 run lane_perception video_publisher"

# Check the frequency of the video frames topic
hz:
	bash -c "source /opt/ros/jazzy/setup.bash && ros2 topic hz /video_frames"
