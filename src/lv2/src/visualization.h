#include "parameters.h"
#include <random>
#include <visualization_msgs/msg/marker.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <fstream>
#include <vector>
#include <string>
#include <iostream>
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>

using namespace std;
using namespace Eigen;

double random_color_list[5000][3];

char whole_map[100][100][100];
vector<point> path_data_vector;
vector<point> opt_path_data_vector;
vector<point> sample_data_vector;
vector<point> center_data_vector;
vector<point> linkage_data_vector;
vector<point> path_cluster_data_vector;

vector<int> sample_cluster_id_vector;
point visual_base_point(0, 0, 0);
point visual_T_wi(0, 0, 0);
Quaterniond visual_Q_wi;

double cut_plane_z_max = 4.0;
double cut_plane_z_min = -2.0;

void readEnvData(std::string env_filename) {
    double data[10];
    ifstream infile(env_filename.c_str(), ios::binary);
    infile.read((char*)&data[0], sizeof(data));
    infile.read((char*)&whole_map[0][0][0], sizeof(whole_map));

    visual_T_wi.x = data[0];
    visual_T_wi.y = data[1];
    visual_T_wi.z = data[2];

    visual_base_point.x = data[3];
    visual_base_point.y = data[4];
    visual_base_point.z = data[5];

    Quaterniond _visual_Q_wi(data[9], data[6], data[7], data[8]);
    visual_Q_wi = _visual_Q_wi;

    AngleAxisd rotation_z(M_PI / 2, Eigen::Vector3d(0, 0, 1)); // Rotate around Z-axis
    Quaterniond Q_rotation(rotation_z);
    visual_Q_wi = visual_Q_wi * Q_rotation;
}

void readPathData(std::string path_filename) {
    ifstream infile(path_filename.c_str(), ios::binary);
    int path_point_num[6];
    double path_data[500][3];
    double opt_path_data[500][3];
    double sample_data[50000][4];
    double center_data[5000][3];
    double linkage_data[50000][3] = {0};
    double cluster_path_data[500][3];

    infile.read((char*)&path_point_num[0], sizeof(path_point_num));
    infile.read((char*)&path_data[0][0], sizeof(path_data));
    infile.read((char*)&opt_path_data[0][0], sizeof(opt_path_data));
    infile.read((char*)&sample_data[0][0], sizeof(sample_data));
    infile.read((char*)&center_data[0][0], sizeof(center_data));
    infile.read((char*)&linkage_data[0][0], sizeof(linkage_data));
    infile.read((char*)&cluster_path_data[0][0], sizeof(cluster_path_data));

    path_data_vector.clear();
    opt_path_data_vector.clear();
    sample_data_vector.clear();
    sample_cluster_id_vector.clear();
    center_data_vector.clear();
    linkage_data_vector.clear();
    path_cluster_data_vector.clear();

    int max_id = -1;

    for (int i = 0; i < path_point_num[0] - 1; i++) {
        path_data_vector.push_back(point(path_data[i][0], path_data[i][1], path_data[i][2]));
        path_data_vector.push_back(point(path_data[i + 1][0], path_data[i + 1][1], path_data[i + 1][2]));
    }

    for (int i = 0; i < path_point_num[1] - 1; i++) {
        opt_path_data_vector.push_back(point(opt_path_data[i][0], opt_path_data[i][1], opt_path_data[i][2]));
        opt_path_data_vector.push_back(point(opt_path_data[i + 1][0], opt_path_data[i + 1][1], opt_path_data[i + 1][2]));
    }

    for (int i = 0; i < path_point_num[2]; i++) {
        sample_data_vector.push_back(point(sample_data[i][0], sample_data[i][1], sample_data[i][2]));
        sample_cluster_id_vector.push_back(int(sample_data[i][3]));
        max_id = max(int(sample_data[i][3]), max_id);
    }

    for (int i = 0; i < path_point_num[3]; i++) {
        center_data_vector.push_back(point(center_data[i][0], center_data[i][1], center_data[i][2]));
    }
    for (int i = 0; i < path_point_num[4]; i+=2) {
        if (point(linkage_data[i][0], linkage_data[i][1], linkage_data[i][2])
             - point(linkage_data[i+1][0], linkage_data[i+1][1], linkage_data[i+1][2]) > 3.0)
            continue;
        linkage_data_vector.push_back(point(linkage_data[i][0], linkage_data[i][1], linkage_data[i][2]));
        linkage_data_vector.push_back(point(linkage_data[i+1][0], linkage_data[i+1][1], linkage_data[i+1][2]));
    }
    for (int i = 0; i < path_point_num[5] - 1; i++) {
        if (point(cluster_path_data[i][0], cluster_path_data[i][1], cluster_path_data[i][2]) 
            - point(cluster_path_data[i + 1][0], cluster_path_data[i + 1][1], cluster_path_data[i + 1][2]) > 5.0)
            continue;
        path_cluster_data_vector.push_back(point(cluster_path_data[i][0], cluster_path_data[i][1], cluster_path_data[i][2]));
        path_cluster_data_vector.push_back(point(cluster_path_data[i + 1][0], cluster_path_data[i + 1][1], cluster_path_data[i + 1][2]));
    }

    visual_T_wi = opt_path_data_vector[0];
    cout << "NUM: " << path_point_num[0] << ", " << path_point_num[1] << ", " << path_point_num[2] 
                    << ", " << path_point_num[3] << ", " << path_point_num[4] << ", " << path_point_num[5] << ", " << max_id << endl;
}

void ImagePublisher(std::string img_filename, rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub, int index) {
    // Load the image from a file
    std::string image_path = img_filename;
    cv::Mat image = cv::imread(image_path, cv::IMREAD_COLOR);

    if (image.empty()) {
        RCLCPP_ERROR(rclcpp::get_logger("ImagePublisher"), "Could not open or find the image at %s", image_path.c_str());
        return;
    }

    // Convert the OpenCV image to a ROS image message
    auto cv_image = cv_bridge::CvImage();
    cv_image.header.stamp = rclcpp::Clock().now();
    cv_image.header.frame_id = "camera_frame"; // Set the frame ID
    cv_image.encoding = sensor_msgs::image_encodings::BGR8; // Set the encoding
    cv_image.image = image;

    // Create a shared pointer for the image message
    auto image_msg = cv_image.toImageMsg();
    auto image_msg_shared = std::make_shared<sensor_msgs::msg::Image>(*image_msg); // Create a shared pointer

    // Publish the image
    image_pub->publish(*image_msg_shared); // Dereference the shared pointer to get the message
}

void show_pose(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "world";
    marker.header.stamp = rclcpp::Clock().now();

    marker.ns = "arrow";
    marker.id = 0;

    marker.type = visualization_msgs::msg::Marker::ARROW;
    marker.action = visualization_msgs::msg::Marker::MODIFY;

    marker.pose.orientation.x = visual_Q_wi.x();
    marker.pose.orientation.y = visual_Q_wi.y();
    marker.pose.orientation.z = visual_Q_wi.z();
    marker.pose.orientation.w = visual_Q_wi.w();

    marker.pose.position.x = visual_T_wi.x;
    marker.pose.position.y = visual_T_wi.y;
    marker.pose.position.z = visual_T_wi.z;

    marker.scale.x = 0.25;
    marker.scale.y = 0.05;
    marker.scale.z = 0.05;

    marker.color.r = 1.0f;
    marker.color.g = 0.0f;
    marker.color.b = 0.0f;
    marker.color.a = 1.0;

    marker.lifetime = rclcpp::Duration(0, 0);

    marker_pub->publish(marker);
}

void show_grids(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "world";
    marker.header.stamp = rclcpp::Clock().now();

    marker.ns = "grids";
    marker.id = 0;

    marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
    marker.action = visualization_msgs::msg::Marker::MODIFY;

    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 1.0;

    marker.scale.x = 0.1;
    marker.scale.y = 0.1;
    marker.scale.z = 0.1;

    marker.color.r = 0.0f;
    marker.color.g = 1.0f;
    marker.color.b = 0.0f;
    marker.color.a = 0.5;

    marker.lifetime = rclcpp::Duration(0, 0);

    for (int i = 0; i < 100; i++) {
        for (int j = 0; j < 100; j++) {
            for (int k = 0; k < 100; k++) {
                if (whole_map[i][j][k] == 0) {
                    if (marker.pose.position.z > cut_plane_z_max || marker.pose.position.z < cut_plane_z_min)
                        continue;
                    geometry_msgs::msg::Point p;
                    p.x = 0.1 * double(i) + visual_base_point.x + 0.05;
                    p.y = 0.1 * double(j) + visual_base_point.y + 0.05;
                    p.z = 0.1 * double(k) + visual_base_point.z + 0.05;
                    marker.points.push_back(p);
                }
            }
        }
    }
    //marker_pub->publish(marker);
    if (!marker.points.empty()) { // 确保有点被添加
        marker_pub->publish(marker);
        RCLCPP_INFO(rclcpp::get_logger("show_grids"), "Published %zu points.", marker.points.size());
    } else {
        RCLCPP_WARN(rclcpp::get_logger("show_grids"), "No points to publish.");
    }
}

void draw_cube(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub, std::string str, point start_point, point dp) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "world";
    marker.header.stamp = rclcpp::Clock().now();

    marker.ns = "draw_cubes";
    marker.id = 0;

    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::MODIFY;

    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 1.0;

    marker.pose.position.x = start_point.x;
    marker.pose.position.y = start_point.y;
    marker.pose.position.z = start_point.z;

    marker.scale.x = dp.x;
    marker.scale.y = dp.y;
    marker.scale.z = dp.z;

    marker.color.r = 1.0f;
    marker.color.g = 0.5f;
    marker.color.b = 0.5f;
    marker.color.a = 0.3;

    marker.lifetime = rclcpp::Duration(0, 0);
    marker_pub->publish(marker);
}

void show_lines(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub, vector<point> point_array, double color_b, double color_g, double color_r, double a, double size, std::string str) {
    visualization_msgs::msg::Marker line_list;
    line_list.header.frame_id = "world";
    line_list.header.stamp = rclcpp::Clock().now();
    line_list.ns = str;
    line_list.action = visualization_msgs::msg::Marker::MODIFY;
    line_list.pose.orientation.w = 1.0;
    line_list.id = 999999;
    line_list.type = visualization_msgs::msg::Marker::LINE_LIST;
    line_list.scale.x = size;
    line_list.color.r = color_r;
    line_list.color.g = color_g;
    line_list.color.b = color_b;
    line_list.color.a = a;

    for (int i = 0; i < point_array.size(); i++) {
        geometry_msgs::msg::Point p;
        p.x = point_array[i].x;
        p.y = point_array[i].y;
        p.z = point_array[i].z;
        line_list.points.push_back(p);
    }
    marker_pub->publish(line_list);
}

void generate_random_color_list() {
    random_device rd;
    mt19937 gen{rd()};
    uniform_real_distribution<float> rd_result;

    for (int i = 0; i < 1000; i++) {
        random_color_list[i][0] = rd_result(gen) * 0.8 + 0.1;
        random_color_list[i][1] = rd_result(gen) * 0.8 + 0.1;
        random_color_list[i][2] = rd_result(gen) * 0.8 + 0.1;
    }
    random_color_list[0][0] = 0.8;
    random_color_list[0][1] = 0.8;
    random_color_list[0][2] = 0.0;
    random_color_list[1][0] = 0.0;
    random_color_list[1][1] = 0.0;
    random_color_list[1][2] = 0.8;
}

void show_sample_points(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub) {
    visualization_msgs::msg::Marker sample_points;
    sample_points.header.frame_id = "world";
    sample_points.header.stamp = rclcpp::Clock().now();
    sample_points.ns = "sample_points";
    sample_points.action = visualization_msgs::msg::Marker::MODIFY;
    sample_points.pose.orientation.w = 1.0;
    sample_points.id = 999999;
    sample_points.type = visualization_msgs::msg::Marker::POINTS;
    sample_points.scale.x = 0.02;
    sample_points.scale.y = 0.02;

    for (int i = 0; i < sample_data_vector.size(); i++) {
        geometry_msgs::msg::Point p;
        std_msgs::msg::ColorRGBA color;
        p.x = sample_data_vector[i].x;
        p.y = sample_data_vector[i].y;
        p.z = sample_data_vector[i].z;
        int cluster_id = sample_cluster_id_vector[i];
        color.r = random_color_list[cluster_id][0];
        color.g = random_color_list[cluster_id][1];
        color.b = random_color_list[cluster_id][2];
        color.a = 0.5;

        sample_points.points.push_back(p);
        sample_points.colors.push_back(color);
    }
    marker_pub->publish(sample_points);
}

void show_cluster_centers(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub) {
    visualization_msgs::msg::Marker sample_points;
    sample_points.header.frame_id = "world";
    sample_points.header.stamp = rclcpp::Clock().now();
    sample_points.ns = "cluster_centers";
    sample_points.action = visualization_msgs::msg::Marker::MODIFY;
    sample_points.pose.orientation.w = 1.0;
    sample_points.id = 999999;
    sample_points.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    sample_points.scale.x = 0.08;
    sample_points.scale.y = 0.08;
    sample_points.pose.orientation.x = 0.0;
    sample_points.pose.orientation.y = 0.0;
    sample_points.pose.orientation.z = 0.0;
    sample_points.pose.orientation.w = 1.0;

    for (int i = 0; i < center_data_vector.size(); i++) {
        geometry_msgs::msg::Point p;
        std_msgs::msg::ColorRGBA color;
        p.x = center_data_vector[i].x;
        p.y = center_data_vector[i].y;
        p.z = center_data_vector[i].z;
        int cluster_id = i;
        color.r = random_color_list[cluster_id][0];
        color.g = random_color_list[cluster_id][1];
        color.b = random_color_list[cluster_id][2];
        color.a = 0.3;

        sample_points.points.push_back(p);
        sample_points.colors.push_back(color);
    }
    marker_pub->publish(sample_points);
}

void clearMarkers(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub) {
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header.frame_id = "world"; // or your coordinate system
    clear_marker.header.stamp = rclcpp::Clock().now();
    clear_marker.ns = "basic_shapes"; // your namespace
    clear_marker.id = 0; // ID can be any value
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;

    marker_pub->publish(clear_marker);
}

void show_video(rclcpp::Node::SharedPtr node, int index, std::string file_path) {
    auto marker_pub_1 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_1", 10);
    auto marker_pub_2 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_2", 10);
    auto marker_pub_3 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_3", 10);
    auto marker_pub_4 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_4", 10);
    auto marker_pub_5 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_5", 10);
    auto marker_pub_6 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_6", 10);
    auto marker_pub_7 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_7", 10);
    auto marker_pub_8 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_8", 10);
    auto image_pub = node->create_publisher<sensor_msgs::msg::Image>("image_topic", 10);
    rclcpp::Rate r(10);
    generate_random_color_list();

    int rounds = 0;
    while (rclcpp::ok()) {
        cout << " INDEX: " << index << endl;
        readEnvData(file_path + "env_files/" + to_string(index) + ".dat");
        readPathData(file_path + "path_files/" + to_string(index) + ".dat");
        ImagePublisher(file_path + "img_files/" + to_string(index) + ".png", image_pub, index);
        
        show_lines(marker_pub_1, linkage_data_vector, 0, 1, 1, 0.5, 0.01, "cluster_linkages");
        show_lines(marker_pub_2, path_cluster_data_vector, 1, 0, 1, 0.85, 0.02, "clu_path_points");
        show_lines(marker_pub_3, path_data_vector, 0, 0, 1, 1, 0.01, "path_points");
        show_lines(marker_pub_4, opt_path_data_vector, 1, 0, 0, 1, 0.02, "opt_path_points");

        show_sample_points(marker_pub_5);
        show_cluster_centers(marker_pub_6);

        show_pose(marker_pub_7);
        show_grids(marker_pub_8);

        r.sleep();
        if (rounds > 5) {
            /*char putin;
            cin >> putin;
            if (putin == 'a') index--;
            if (putin == 'd') index++;
            */
           sleep(1);
           index++;
        }
        rounds++;
    }
}

void show(rclcpp::Node::SharedPtr node, int index, std::string file_path) {
    auto marker_pub_1 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_1", 10);
    auto marker_pub_2 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_2", 10);
    auto marker_pub_3 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_3", 10);
    auto marker_pub_4 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_4", 10);
    auto marker_pub_5 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_5", 10);
    auto marker_pub_6 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_6", 10);
    auto marker_pub_7 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_7", 10);
    auto marker_pub_8 = node->create_publisher<visualization_msgs::msg::Marker>("visualization_marker_8", 10);
    auto image_pub = node->create_publisher<sensor_msgs::msg::Image>("image_topic", 10);
    generate_random_color_list();

    int rounds = 0;
    while (1) {
        cout << " INDEX: " << index << endl;
        readEnvData(file_path + "env_files/" + to_string(index) + ".dat");
        readPathData(file_path + "path_files/" + to_string(index) + ".dat");
        ImagePublisher(file_path + "img_files/" + to_string(index) + ".png", image_pub, index);
        
        show_lines(marker_pub_1, linkage_data_vector, 0, 0.5, 0.7, 0.5, 0.005, "cluster_linkages");
        show_lines(marker_pub_2, path_cluster_data_vector, 1, 0, 0, 0.85, 0.01, "clu_path_points");
        show_lines(marker_pub_3, path_data_vector, 1, 0, 0, 1, 0.01, "path_points_Del");
        show_lines(marker_pub_4, opt_path_data_vector, 0, 0, 1, 1, 0.02, "opt_path_points");

        show_sample_points(marker_pub_5);
        show_cluster_centers(marker_pub_6);

        show_pose(marker_pub_7);
        show_grids(marker_pub_8);

        if (rounds > 5) {
            char putin;
            cin >> putin;
            if (putin == 'a') index--;
            if (putin == 'd') index++;
        }
        rounds++;
    }
}

