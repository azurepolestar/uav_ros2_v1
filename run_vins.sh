#!/bin/bash
source install/setup.bash

gnome-terminal -t "rviz2" -x bash -c "ros2 launch vins visualization_rviz.launch.xml;exec bash;"
sleep 2
gnome-terminal -t "VINS" -x bash -c "ros2 run vins vins_node ./src/VINS-Fusion-ROS2/config/ACMRGB/realsense_stereo_imu_config.yaml;exec bash;"
gnome-terminal -t "LOOP" -x bash -c "ros2 run loop_fusion loop_fusion_node ./src/VINS-Fusion-ROS2/config/ACMRGB/realsense_stereo_imu_config.yaml;exec bash;"
sleep 2
ros2 bag play ./rosbags/IN2



