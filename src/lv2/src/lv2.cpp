#include <chrono>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>
#include <string>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud.hpp"
#include "sensor_msgs/msg/channel_float32.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "opencv2/opencv.hpp"

#include "parameters.h"
#include "mapping.h"
#include "path_planning.h"
#include "trajectory_planning.h"


using namespace std;

class LV2Node : public rclcpp::Node
{
public:
    LV2Node() : Node("lv2")
    {
        pub_path_msg = this->create_publisher<sensor_msgs::msg::PointCloud>("paths_msg", 1);
        sub_pose = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odometry", 1, std::bind(&LV2Node::pose_callback, this, std::placeholders::_1));
        sub_depth_msg = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/depth/image_rect_raw", 1, std::bind(&LV2Node::depth_msg_callback, this, std::placeholders::_1));
        sub_rgb_msg = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/color/image_raw", 10, std::bind(&LV2Node::rgb_msg_callback, this, std::placeholders::_1));

        lv2_loop_thread = std::thread(&LV2Node::lv2_loop, this);
    }

    ~LV2Node()
    {
        if (lv2_loop_thread.joinable())
        {
            lv2_loop_thread.join();
        }
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_path_msg;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_pose;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_msg;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_rgb_msg;

    std::thread lv2_loop_thread;

    bool LOAD_POSE_COMPLETE = false;
    bool LOAD_DEPTH_COMPLETE = false;
    double last_stamp;

    bool new_pointcloud = false;

    std::vector<sensor_msgs::msg::Image::SharedPtr> rgb_img_buf;
    std::vector<sensor_msgs::msg::Image::SharedPtr> depth_img_buf;
    std::mutex m_buf;
    std::mutex d_buf;

    void getEularAngle()
    {
        Euler_Angle = R_wi.eulerAngles(0,1,2);
        if (Euler_Angle[0] > pi/2 || Euler_Angle[0] < -pi/2)
        {
            if (Euler_Angle[0] > 0) Euler_Angle[0] -= pi;
            else Euler_Angle[0] += pi;
            if (Euler_Angle[1] > 0) Euler_Angle[1] -= pi;
            else Euler_Angle[1] += pi;
            if (Euler_Angle[2] > 0) Euler_Angle[2] -= pi;
            else Euler_Angle[2] += pi;
        }
    }

    double yawDisdtinct(Matrix3d R1, Matrix3d R2)
    {
        Matrix3d dR = R1.inverse()*R2;
        Vector3d euler_angle = dR.eulerAngles(0,1,2);
        double pitch = euler_angle[0];
        double yaw = euler_angle[2];
        if (pitch > pi/2 || pitch < -pi/2)
        {
            if (yaw > 0) yaw -= pi;
            else yaw += pi;
        }
        return abs(yaw);
    }

    double distDistinct(Vector3d T1, Vector3d T2)
    {
        return sqrt(pow(T1[0] - T2[0], 2) + pow(T1[1] - T2[1], 2) + pow(T1[2] - T2[2], 2));
    }

    cv::Mat getImageFromMsg(const sensor_msgs::msg::Image::SharedPtr &img_msg)
    {
        cv_bridge::CvImagePtr ptr;
        if (img_msg->encoding == "8UC1")
        {
            sensor_msgs::msg::Image img;
            img.header = img_msg->header;
            img.height = img_msg->height;
            img.width = img_msg->width;
            img.is_bigendian = img_msg->is_bigendian;
            img.step = img_msg->step;
            img.data = img_msg->data;
            img.encoding = "mono8";
            ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
        }
        else if (img_msg->encoding == "16UC1")
        {
            sensor_msgs::msg::Image img;
            img.header = img_msg->header;
            img.height = img_msg->height;
            img.width = img_msg->width;
            img.is_bigendian = img_msg->is_bigendian;
            img.step = img_msg->step;
            img.data = img_msg->data;
            img.encoding = "mono16";
            ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO16);
            cv::Mat img_16bit = ptr->image.clone();
            cv::Mat img_8bit;
            img_16bit.convertTo(img_8bit, CV_8U, 1.0 / 256.0);
            return img_8bit;
        }
        else
        {
            ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::BGR8);
        }

        cv::Mat img = ptr->image.clone();
        return img;
    }

    void pose_callback(const nav_msgs::msg::Odometry::SharedPtr pose_msg)
    {
        static int init_finished = 0;
        double _stamp = pose_msg->header.stamp.sec + pose_msg->header.stamp.nanosec * 1e-9;
        double px = pose_msg->pose.pose.position.x;
        double py = pose_msg->pose.pose.position.y;
        double pz = pose_msg->pose.pose.position.z;
        double qx = pose_msg->pose.pose.orientation.x;
        double qy = pose_msg->pose.pose.orientation.y;
        double qz = pose_msg->pose.pose.orientation.z;
        double qw = pose_msg->pose.pose.orientation.w;
        double vx = pose_msg->twist.twist.linear.x;
        double vy = pose_msg->twist.twist.linear.y;
        double vz = pose_msg->twist.twist.linear.z;
        Quaterniond Q(qw, qx, qy, qz);
        Matrix3d _R_wd;
        Matrix3d _R_wi;
        Vector3d _T_wi;

        _R_wd = Q.matrix();
        _T_wi[0] = px;
        _T_wi[1] = py;
        _T_wi[2] = pz;
        _R_wi = _R_wd * R_id.inverse();

        if (_T_wi[2] > 0.7/* && vx*vx + vy*vy + vz*vz < 0.1*0.1*/)
            init_finished = 1;

        if (new_pointcloud == 0 && init_finished == 1
            && (distDistinct(last_T_wi, _T_wi) > 0.2 || yawDisdtinct(last_R_wi, _R_wi) > pi / 8.0)) //Checking approaching here!!!!!!
        {
            last_R_wi = _R_wi;
            last_T_wi = _T_wi;
            last_stamp = _stamp;
            new_pointcloud = 1;
        }
        
        LOAD_POSE_COMPLETE = 1;
    }

    void rgb_msg_callback(const sensor_msgs::msg::Image::SharedPtr img_msg)
    {
        m_buf.lock();
        rgb_img_buf.push_back(img_msg);
        if (rgb_img_buf.size() > 30)
            rgb_img_buf.erase(rgb_img_buf.begin());
        m_buf.unlock();
    }

    void calculate_depth_info(const sensor_msgs::msg::Image::SharedPtr &img_msg)
    {
        int height = img_msg->height;
        int width = img_msg->width;
        unsigned short *depth_data = (unsigned short*)&img_msg->data[0];


        for (int uy = 0; uy < height; uy++)
        {
            for (int ux = 0; ux < width; ux++)
            {
                double x, y, z;
                z = *(depth_data + uy*width + ux) / 1000.0;
                
                if (z > 0.50 && z < 3.0) //0.35: d435; 0.50: d455
                {
                    x = z*(double(ux) - 318.4213562011719) / 384.7606201171875; // K[2] K[0]
                    y = z*(double(uy) - 241.6482391357422) / 384.7606201171875; // K[5] K[4]
                    Vector3d _point;
                    _point[0] = x;
                    _point[1] = y;
                    _point[2] = z;
                    visual_plane[ux][uy] = point(_point[0], _point[1], _point[2]);
                }
                else
                {
                    visual_plane[ux][uy] = point(0, 0, 0);
                }
            }
        }
    }

    void depth_msg_callback(const sensor_msgs::msg::Image::SharedPtr img_msg)
    {
        d_buf.lock();
        depth_img_buf.push_back(img_msg);
        if (depth_img_buf.size() > 30)
            depth_img_buf.erase(depth_img_buf.begin());
        d_buf.unlock();
        LOAD_DEPTH_COMPLETE = 1;
    }

    void pubPathMsg()
    {
        /*vector<point> opt_path_points;
        opt_path_points.push_back(point(0, 0, 1));
        opt_path_points.push_back(point(0, 1, 1));
        opt_path_points.push_back(point(0, 2, 1));
        opt_path_points.push_back(point(0, 3, 1));
        opt_path_points.push_back(point(0, 4, 1));
        double knots[5] = {1.1, 2.2, 3.3, 4.4, 5.5};*/

        sensor_msgs::msg::PointCloud point_cloud;
        for (const auto& point : opt_path_points)
        {
            geometry_msgs::msg::Point32 p;
            p.x = point.x;
            p.y = point.y;
            p.z = point.z;
            point_cloud.points.push_back(p);
        }

        sensor_msgs::msg::ChannelFloat32 inte, deci;
        inte.name = "inte";
        deci.name = "deci";
        
        for (const auto& knot : knots)
        {
            float integerPart = static_cast<float>(floor(knot));
            float decimalPart = static_cast<float>(knot - integerPart);
            inte.values.push_back(integerPart);
            deci.values.push_back(decimalPart);
        }
        point_cloud.channels.push_back(inte);
        point_cloud.channels.push_back(deci);

        pub_path_msg->publish(point_cloud);
        RCLCPP_INFO(this->get_logger(), "PUBLISHED path");
    }

    void lv2_loop()
    {
        int lv2_loop_times = 0;
        readParameters("./parameters.yaml");

        Mapping mapping;
        mapping.initMap();

        PathPlanning path_planning;

        rclcpp::Rate rate(10); // 10 Hz

        while (rclcpp::ok())
        {
            while (true)
            {
                if (!LOAD_DEPTH_COMPLETE || !LOAD_POSE_COMPLETE)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                else
                {
                    break;
                }
            }

            
            if (new_pointcloud == 1)
            {
                cout << "*****" << lv2_loop_times << "******" << endl;
                cout << R_wi << endl;
                cout << T_wi << endl;

                chrono::steady_clock::time_point t0 = chrono::steady_clock::now();

                R_wi = last_R_wi;
                T_wi = last_T_wi;

                getEularAngle();

                d_buf.lock();
                double min_time_gap = 99999;
                int min_time_gap_index = -1;
                for (int i = 0; i < depth_img_buf.size(); i++)
                {
                    double time_depth = depth_img_buf[i]->header.stamp.sec + depth_img_buf[i]->header.stamp.nanosec * 1e-9;
                    double _time_gap = abs(time_depth - last_stamp);
                    if (_time_gap < min_time_gap)
                    { 
                        min_time_gap = _time_gap;
                        min_time_gap_index = i;
                    }
                }  
                cv::Mat depth_image = getImageFromMsg(depth_img_buf[min_time_gap_index]);
                string str = to_string(lv2_loop_times);
                str = "./show/depth_files/" + str + ".png";
                cv::imwrite(str.c_str(), depth_image);

                calculate_depth_info(depth_img_buf[min_time_gap_index]);

                d_buf.unlock();

                mapping.moveMap();
                double tr0 = this->get_clock()->now().seconds();
                mapping.updateMapFromNewObservation();
                //mapping.mapping_test(); // TEST CODE
                double tr1 = this->get_clock()->now().seconds();
                //mapping.updateMapFromPointCloud();
                mapping.creatDistArray();
                double tr2 = this->get_clock()->now().seconds();
                cout << "MAPPING: " << tr1 - tr0 << " " << tr2 - tr1 << endl;
                chrono::steady_clock::time_point t1 = chrono::steady_clock::now();
                mapping.writeMap();
                cout << "write map" << endl;

                m_buf.lock();
                for (int i = 0; i < rgb_img_buf.size(); i++)
                {
                    double time_rgb = rgb_img_buf[i]->header.stamp.sec + rgb_img_buf[i]->header.stamp.nanosec * 1e-9;
                    if (abs(time_rgb - last_stamp) < 0.1)
                    {
                        cv::Mat rgb_image = getImageFromMsg(rgb_img_buf[i]);
                        string str = to_string(lv2_loop_times);
                        str = "./show/img_files/" + str + ".png";
                        cv::imwrite(str.c_str(), rgb_image);
                        break;
                    }
                }
                m_buf.unlock();
                cout << "write img" << endl;

                lv2_loop_times++;
                new_pointcloud = 0;

                chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
                //PathPlanning path_planning;

                path_planning.mapping = mapping;
                path_planning.initialization();
                cout << "PP init" << endl;

                int replanning_flag = TrajectoryPlanning::replanningCheck(this->get_clock()->now().seconds(), 1); //TEST FLAG = 1
                cout << "replanningCheck" << endl;
                if (opt_path_points.size() != 0 && 
                    (target_point_seq[0] - opt_path_points[3] < 0.01 || target_point_seq[0] - point(T_wi[0], T_wi[1], T_wi[2]) < 0.01))  // Distance to the next target point 1.0
                {
                    target_point_seq.erase(target_point_seq.begin());
                    if (target_point_seq.size() == 0)
                    {
                        goto END;
                    }
                }
                if (replanning_flag == 1)
                {
                    path_planning.startPoint = calculateEndPointbyYaw(point(T_wi[0], T_wi[1], T_wi[2]), Euler_Angle[2], 0.02);
                    path_planning.startNextPoint = calculateEndPointbyYaw(point(T_wi[0], T_wi[1], T_wi[2]), Euler_Angle[2], 0.32);
                    // path_planning.goalPoint = target_point_seq[0];
                    // path_planning.goalNextPoint = point(target_point_seq[0].x, target_point_seq[0].y - 0.3, target_point_seq[0].z);
                    path_planning.goalPoint = point(T_wi[0], T_wi[1] + 10.0, 1.5);
                    path_planning.goalNextPoint = point(T_wi[0], T_wi[1] + 10.3, 1.5); // change the direction of the target pose
                    path_planning.planning();
                    // start point is twi
                    // after pp the second is not changed
                }
                else
                {
                    path_planning.startPoint = opt_path_points[2];
                    path_planning.startNextPoint = opt_path_points[3];
                    path_planning.goalPoint = target_point_seq[0];
                    path_planning.goalNextPoint = point(target_point_seq[0].x, target_point_seq[0].y + 0.3, target_point_seq[0].z);
                    path_planning.planning();
                }

                if (path_points.size() <= 3) {
                    cout << "CANNOT REACH GOAL" << endl;
                    path_planning.write();
                    usleep(200000);
                    continue;
                }

                cout << "PP FINISHED" << endl;
                //segment error if the goalnode is in obstacle grid

                chrono::steady_clock::time_point t3 = chrono::steady_clock::now();
                TrajectoryPlanning TP;
                TP.optimization();
                cout << "TP1" << endl;
                TP.bezierGeneration(replanning_flag);
                cout << "TP2" << endl;
                //path_points = opt_path_points;
                
                path_planning.write();
                cout << "PW" << endl;
                pubPathMsg();
                chrono::steady_clock::time_point t4 = chrono::steady_clock::now();

                chrono::duration<double> time_used_mapping = chrono::duration_cast<chrono::duration<double>>( t1-t0 );
                chrono::duration<double> time_used_path_planning = chrono::duration_cast<chrono::duration<double>>( t3-t2 );
                chrono::duration<double> time_used_trajectory_planning = chrono::duration_cast<chrono::duration<double>>( t4-t3 );
                cout<<"Mapping time cost = "<<time_used_mapping.count()<<" seconds. "<<endl;
                cout<<"Path planning time cost = "<<time_used_path_planning.count()<<" seconds. "<<endl;
                cout<<"Trajectory planning time cost = "<<time_used_trajectory_planning.count()<<" seconds. "<<endl;
            }
            
            
            cout << "Real time: " << rate.sleep() << endl;
        }
        END:;
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LV2Node>());
    rclcpp::shutdown();
    return 0;
}