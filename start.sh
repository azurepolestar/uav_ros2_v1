#!/bin/bash
source install/setup.bash
screen -dmS vins bash -c "ros2 run vins vins_node ./src/VINS-Fusion-ROS2/config/ACM0/realsense_stereo_imu_config.yaml"
sleep 8
screen -dmS lv2 bash -c "ros2 run lv2 lv2_node"
sleep 2
screen -dmS lv1 bash -c "ros2 run lv1 lv1"
screen -r lv1
