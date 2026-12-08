#!/bin/bash
source install/setup.bash

gnome-terminal -t "RECORD" -x bash -c "ros2 bag play ./rosbags/A6;exec bash;"
sleep 2
gnome-terminal -t "VINS" -x bash -c "ros2 run vins vins_node ./src/VINS-Fusion-ROS2/config/ACM0/realsense_stereo_imu_config.yaml;exec bash;"
# gnome-terminal -t "LOOP" -x bash -c "ros2 run loop_fusion loop_fusion_node ./src/VINS-Fusion-ROS2/config/ACMRGB/realsense_stereo_imu_config.yaml;exec bash;"
sleep 2
gnome-terminal -t "lv2" -x bash -c "ulimit -c unlimited; ros2 run lv2 lv2_node;exec bash;"


