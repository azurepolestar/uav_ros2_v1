#include <iostream>
#include <random>
#include <ceres/ceres.h>
#include "parameters.h"
#include "mapping.h"
#include "cluster.h"

class TrajectoryPlanning
{
public:
    double path_points_array[100][100][3];
    int path_points_each_size[100];
    int path_points_array_size;

    vector<point> local_opt_path_points;

    void vector2array();
    void array2vector();
    void optimization();
    void adjustLength();

    static int replanningCheck(double current_time, int test_flag);
    void bezierGeneration(int replanning_flag);
};