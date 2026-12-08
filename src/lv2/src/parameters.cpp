#include <vector>
#include "parameters.h"
#include <random>
using namespace std;
using namespace Eigen;

#define pi 3.1415926

int SHOW;
double EXP_V;
double SIGHT_RANGE;
double UAV_Z_MAX;
double UAV_Z_MIN;
double MAP_Z_MAX;
double MAP_Z_MIN;
double SAFE_DIST;

Matrix3d R_wi;
Vector3d T_wi;

Vector3d Euler_Angle;

Matrix3d last_R_wi;
Vector3d last_T_wi;

vector<point> target_point_seq;

vector<Vector3d> landmarks;
vector<point> path_points;
vector<double> knots;
vector<point> opt_path_points;

point visual_plane[640][480];

Matrix3d R_id;
Vector3d T_id;

point LOW_ROOM_BOUNDARY;
point UP_ROOM_BOUNDARY;

double STEP_SIZE = 0.3;  //0.3
double MAX_CLUSTER_RADIUS = 0.5;  //1.0
int MAX_NODE_IN_CLUSTER = 50;  //100

std::mutex lock_fp;

point calculateEndPointbyYaw(point p, double yaw, double u)
{
    double x = u * sin(-yaw) + p.x;
    double y = u * cos(-yaw) + p.y;
    double z = p.z;
    point _point(x, y, z);
    return _point;
}

double calculateAngle(point B, point A, point C) {
    point AB = B + (-A); // 向量 AB
    point AC = C + (-A); // 向量 AC

    double dotProduct = AB.dot(AC);
    double magnitudeAB = AB.magnitude();
    double magnitudeAC = AC.magnitude();

    double angle = acos(dotProduct / (magnitudeAB * magnitudeAC + 1e-9));

    return angle;
}

void readParameters(std::string config_file)
{
    R_id << 1, 0, 0,
        0, 0, 1,
        0, -1, 0;
    T_id << 0, 0.136, 0.00;
    //T_id << 0, 0, 0;

    last_R_wi << 1, 0, 0,
        0, 1, 0,
        0, 0, 1;
    last_T_wi << 999, 999, 999;

    FILE *fh = fopen(config_file.c_str(),"r");
    if(fh == NULL){
        cout << "Cannot find the file" << endl;;
        return;          
    }
    fclose(fh);
    cv::FileStorage fsSettings(config_file, 0);
    if(!fsSettings.isOpened())
    {
        std::cerr << "ERROR: Wrong path to settings" << std::endl;
    }

    SHOW = fsSettings["show"];
    EXP_V = fsSettings["exp_v"];
    SIGHT_RANGE = fsSettings["sight_range"];
    UAV_Z_MAX = fsSettings["uav_z_max"];
    UAV_Z_MIN = fsSettings["uav_z_min"];
    MAP_Z_MAX = fsSettings["map_z_max"];
    MAP_Z_MIN = fsSettings["map_z_min"];
    SAFE_DIST = fsSettings["safe_dist"];

    cv::FileNode pointsNode = fsSettings["points"];
    
    for (const auto& pointNode : pointsNode) {
        double x = (double)pointNode[0];
        double y = (double)pointNode[1];
        double z = (double)pointNode[2];
        target_point_seq.emplace_back(x, y, z); // 将点添加到 vector 中
    }

    fsSettings.release(); 
    cout << "*****************************************" << endl;
    cout << "LV2 load parameters complete" << endl;
    cout << "SHOW: " << SHOW << endl;
    cout << "EXP_V: " << EXP_V << endl;
    cout << "SIGHT_RANGE: " << SIGHT_RANGE << endl;
    cout << "UAV_Z_MAX: " << UAV_Z_MAX << endl;
    cout << "UAV_Z_MIN: " << UAV_Z_MIN << endl;
    cout << "SAFE_DIST: " << SAFE_DIST << endl;

    cout << "TARGETS:" << endl;
    for (auto& p : target_point_seq)
        p.print();
    cout << "*****************************************" << endl;
}

