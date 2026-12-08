#!/bin/bash

source install/setup.bash
gnome-terminal -t "launch" -x bash -c "ros2 launch vins visualization_rviz.launch.xml;exec bash;"
sleep 2
gnome-terminal -t "vis" -x bash -c "ros2 run lv2 vis_node $1;exec bash;"

