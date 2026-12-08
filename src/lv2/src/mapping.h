#pragma once

#include <iostream>
#include <random>
#include "parameters.h"

class sub_map
{
public:
    int OCCPUPAED = 0;
    point based_point;
    char ob[10][10][10] = {0};
    char dist2obj[10][10][10] = {0};
    char obing[10][10][10] = {0};
    sub_map* link[3][2] = {{NULL, NULL}, {NULL, NULL}, {NULL, NULL}};
    sub_map* X_prev();
    sub_map* X_next();
    sub_map* Y_prev();
    sub_map* Y_next();
    sub_map* Z_prev();
    sub_map* Z_next();

    sub_map()
    {
        std::fill(dist2obj[0][0], dist2obj[0][0] + 1000, 127);
    }
};

class Mapping {
public:
    Matrix3d R_wi_inv;
    Matrix3d R_id_inv;

    sub_map* base_sub_maps;
    point base_coordinate;

    sub_map* createLayer(int);
    sub_map* getSubMap(int, int, int);
    sub_map* getSubMapLayer(int, int, int, int, sub_map*);
    void linkLayer(int, int, int, sub_map*);
    void deleteLayer(int, int);
    void updateMap(int, int);
    void moveMap();
    void initMap();
    void mapping_test();

    tuple<sub_map*, int, int, int> point2Grid(point);
    char readGridInfoByPoint(point, int);
    bool inMap(point);
    point toDepthSystem(point);
    int inSight(point);
    int worldinSight(point p);
    int gridinSight(point base, double size, int in_sight_required);
    void updateMapFromNewObservation();

    void createObstacle(point, double, double, double, bool);
    void creatDistArray();
    void erasingNoiseGrids(sub_map*, int, int, int);
    void changeNeighbourGrids(sub_map*, int, int, int);
    void writeMap();
};