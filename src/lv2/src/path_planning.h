#include <iostream>
#include <random>
#include "parameters.h"
#include "mapping.h"
#include "cluster.h"

class PathPlanning
{
public:
    vector<cluster*> clusterList;
    vector<cluster*> historicalClusterList;
    vector<cluster*> allClusterList;
    node *startNode, *goalNode;        // 起始节点和目标节点
    vector<node*> nodeList;

    vector<point> cluster_path_points;

    int global_node_id = 0;

    int FULL_EXTENDED = 0;

    point prev_edge_cluster_point;
    vector<point> prev_cluster_path;

    Mapping mapping;

    point startPoint;
    point startNextPoint;
    point goalPoint;
    point goalNextPoint;

    cluster* goalCluster_copy;

    cluster* sampleCluster();
    node* getNearestNode(point);
    cluster* getNearestCluster(point random_point);
    double collisionTest(point, point, double);
    int passedGrids(point p1, point p2, int type);
    void buildingClusterNet();
    void initClusterNet();
    vector<point> searchClusterNet(cluster*, cluster*);
    void generateBeizerCurvePath(int);
    cluster* addEndCluster(node*, int);
    void planning();
    void initialization();
    vector<point> showLinkage();
    void write();

    PathPlanning()
    {
        prev_edge_cluster_point = point(999, 999, 999);
    }

};