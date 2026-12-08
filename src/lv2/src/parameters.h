#pragma once

#include <vector>
#include <math.h>
#include <unistd.h>
#include <iostream>
#include <sstream>
#include <fstream>
#include <mutex>
#include <eigen3/Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui/highgui_c.h>
#include <opencv2/core/eigen.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <chrono>
#include <string>

#define pi 3.1415926

using namespace std;
using namespace Eigen;

extern int SHOW;
extern double EXP_V;
extern double SIGHT_RANGE;
extern double UAV_Z_MAX;
extern double UAV_Z_MIN;
extern double MAP_Z_MAX;
extern double MAP_Z_MIN;
extern double SAFE_DIST;

extern Matrix3d R_wi;
extern Vector3d T_wi;

extern Vector3d Euler_Angle;

extern Matrix3d last_R_wi;
extern Vector3d last_T_wi;

extern vector<Vector3d> landmarks;

extern Matrix3d R_id;
extern Vector3d T_id;

extern double STEP_SIZE;
extern double MAX_CLUSTER_RADIUS;
extern int MAX_NODE_IN_CLUSTER;

extern std::mutex lock_fp;

class point
{
    public:
    double x, y, z;
    double *vec[3];

    point operator-()
    {
        return point(-x, -y, -z);
    }

    double operator-(const point &b)
    {
        double dx = this->x - b.x;
        double dy = this->y - b.y;
        double dz = this->z - b.z;
        return sqrt(dx*dx + dy*dy + dz*dz);
    }

    point operator+(const point &b)
    {
        double new_x = this->x + b.x;
        double new_y = this->y + b.y;
        double new_z = this->z + b.z;
        return point(new_x, new_y, new_z);
    }

    point operator*(double scalar) const {
        return {x * scalar, y * scalar, z * scalar};
    }

    point(double _x = 0, double _y = 0, double _z = 0) : x(_x), y(_y), z(_z)
    {
        vec[0] = &x;
        vec[1] = &y;
        vec[2] = &z;
    }
    //usage example: *a.vec[0] += 1; <-> a.x += 1;

    point(double P[3])
    {
        x = P[0]; 
        y = P[1]; 
        z = P[2]; 
    }

    void print()
    {
        cout << "(" << x << ", " << y << ", " << z << ")" << endl;
    }

    Vector3d toVector3d()
    {
        Vector3d vp;
        vp << x, y, z;
        return vp;
    }

    double dot(const point other) const {
        return x * other.x + y * other.y + z * other.z;
    }

    double magnitude() const {
        return sqrt(x * x + y * y + z * z);
    }

    point normalize() const {
        double len = magnitude();
        if (len == 0) return {0, 0, 0}; // 防止除以零
        return {x / len, y / len, z / len};
    }
};

extern vector<point> target_point_seq;

extern vector<point> path_points;
extern vector<point> opt_path_points;
extern vector<double> knots;
extern point visual_plane[640][480];

point calculateEndPointbyYaw(point p, double yaw, double u);
double calculateAngle(point A, point B, point C);
void readParameters(std::string config_file);
