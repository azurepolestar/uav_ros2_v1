#include "cluster.h"

using namespace std;

random_device rd;
mt19937 gen{rd()};
uniform_real_distribution<float> rd_result;

double uniformSample(double min, double max)
{
    double random_val = rd_result(gen);
    return random_val * (max - min) + min;
}

void cluster::updateBayes()
{
    double bayes_decrease_rate;
    sample_weight = (success_times + 1)/(success_times + failure_times + 2);
    if (failure_times < 10)
        bayes_decrease_rate = 3.0;
    else
        bayes_decrease_rate = 1.0;
    sample_weight = sample_weight * bayes_decrease_rate;
    sample_weight = sample_weight * (MAX_NODE_IN_CLUSTER - double(success_times)) / MAX_NODE_IN_CLUSTER;
    sample_weight = 0.5 * double(success_times + 10) / double(failure_times + success_times + 10) 
                            * (MAX_NODE_IN_CLUSTER - double(success_times)) / MAX_NODE_IN_CLUSTER;
}

point cluster::checkNewCenter(point new_point)
{
    double x = ((nodes.size() - 1) * center.x + new_point.x) / nodes.size();
    double y = ((nodes.size() - 1) * center.y + new_point.y) / nodes.size();
    double z = ((nodes.size() - 1) * center.z + new_point.z) / nodes.size();
    return point(x, y, z);
}

void cluster::updateParam(bool state, point new_point)
{
    if (state == 0)
    {
        failure_times ++;
    }
    else
    {
        success_times ++;

        if (fixed_center == 0)
        {
            center.x = ((nodes.size() - 1) * center.x + new_point.x) / nodes.size();
            center.y = ((nodes.size() - 1) * center.y + new_point.y) / nodes.size();
            center.z = ((nodes.size() - 1) * center.z + new_point.z) / nodes.size();
        }
    }
    updateBayes();
}

point cluster::samplePoint()
{
    /*double a_xy = uniformSample(0, pi*2);
    double a_z = uniformSample(0, pi*2);

    double z = sin(a_z);
    double xy = cos(a_z);
    double x = sin(xy);
    double y = cos(xy); //???????????*/

    double x = uniformSample(-1, 1);
    double y = uniformSample(-1, 1);
    double z = uniformSample(-1, 1);
    double total_length = sqrt(x*x + y*y + z*z);
    x = x / total_length;
    y = y / total_length;
    z = z / total_length;

    double sample_r = MAX_CLUSTER_RADIUS;
    double length = uniformSample(sample_r + STEP_SIZE, sample_r + STEP_SIZE * 2.0);

    return point(x * length, y * length, z * length);
}

void cluster::init()
{
    vector<node*>().swap(nodes);
    vector<tuple<cluster*, double, point>>().swap(linkage);
    activate = 1; //?????????????????
    success_times = 0;
    failure_times = 0;
    edge_cluster = 0;
    new_edge_cluster = 0;
    edge_node_num = 0;
    sample_weight = 0.5;
}

