#pragma once

#include <iostream>
#include <random>
#include "parameters.h"

extern mt19937 gen;
extern uniform_real_distribution<float> rd_result;

extern double uniformSample(double min, double max);

class cluster;

class node : public point
{
public:
    node* parent;
    double cost = 0;
    int cluster_id;
    cluster* clu;
    char observe_state = 1;
    node(double _x, double _y, double _z) : point(_x, _y, _z), parent(nullptr) {}
};

class rrt_point : public point
{
    public:
    int id_line = -1;
    double distance = -1;
    rrt_point(double _x, double _y, double _z) : point(_x, _y, _z) {}
};

class cluster
{
public:
    cluster* parent;
    int id;
    int success_times = 0;
    int failure_times = 0;
    double sample_weight = 0.5;
    double cost = 0;

    point center;
    bool fixed_center = 0;
    bool activate = 1;
    bool obed = 0;
    int type = 0; //0: ordinary; 1: start; 2: goal; 3: goal in sight

    vector<node*> nodes;
    //vector<point> edge_points; // store lingered edge points, delete some of them in each initilization, lingered ones can link to the outside world

    vector<tuple<cluster*, double, point>> linkage;  //original: vector<cluster*>

    bool edge_cluster = 0;
    bool new_edge_cluster = 0;
    int edge_node_num = 0;

    point samplePoint();
    point checkNewCenter(point new_point);
    void updateParam(bool state, point);
    void updateBayes();
    void init();

    cluster(node* p)
    {
        center = *p;
        nodes.push_back(p);
    }
};