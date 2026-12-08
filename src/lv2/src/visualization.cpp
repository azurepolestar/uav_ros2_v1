#include <chrono>
#include <iostream>
#include <map>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>

#include "parameters.h"
#include "visualization.h"

using namespace std;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("lv2");
    std::string file_name = "./show/";
    // std::string file_name = "./rosbags/E4/";
    // std::string file_name = "./show/uav_stored/0/";

    /*int a;
    cin >> a;
    sleep(5);*/

    if (argc == 1)
    {
        show(node, 0, file_name);
        rclcpp::spin(node);
    }
    else
    {
        string str(argv[1]);
        show(node, atoi(str.c_str()), file_name);
        rclcpp::spin(node);
    }

    rclcpp::shutdown();
    return 0;
}