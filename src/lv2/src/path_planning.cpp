#include "path_planning.h"

using namespace std;

void PathPlanning::initClusterNet()
{
    for (auto it = historicalClusterList.begin(); it != historicalClusterList.end();)
    {
        // OR the last two (the added s and g nodes)************************
        if (collisionTest((*it)->center, (*it)->center, 0.2) == 0
            || (*it)->type > 0) 
        //**************************************************************** */
        {
            // Erase its all linkages from two sides and delete this if collide
            // May also remove unlinkabe linkages (optional)
            for (int i = 0; i < (*it)->linkage.size(); i++)
            {
                cluster* target_clu = get<0>((*it)->linkage[i]);
                for (auto _it = target_clu->linkage.begin(); _it != target_clu->linkage.end(); )
                {
                    if ((*it) == get<0>(*_it))
                    {
                        _it = target_clu->linkage.erase(_it);
                        //break;
                    }
                    else {
                        _it++;
                    }
                }
            }
            it = historicalClusterList.erase(it);
        }
        
        else if (mapping.readGridInfoByPoint((*it)->center, 2) == 1) 
        {
            // reactive this cluster if re-in the observable region
            for (int i = 0; i < (*it)->linkage.size(); i++)
            {
                cluster* target_clu = get<0>((*it)->linkage[i]);
                for (auto _it = target_clu->linkage.begin(); _it != target_clu->linkage.end(); )
                {
                    if (*(it) == get<0>(*_it))
                    {
                        _it = target_clu->linkage.erase(_it);
                        //break;
                    }
                    else {
                        _it++;
                    }
                }
            }
            (*it)->init();
            node* centerNode = new node((*it)->center.x, (*it)->center.y, (*it)->center.z);
            centerNode->clu = *it;
            nodeList.push_back(centerNode);
            (*it)->nodes.push_back(centerNode);
            (*it)->updateParam(1, *centerNode);
            (*it)->fixed_center = 1;
            clusterList.push_back(*it);

            it = historicalClusterList.erase(it);
        }
        else
        {
            // erase all linkage to exist active clusters
            
            for (auto _it = (*it)->linkage.begin(); _it != (*it)->linkage.end();)
            {
                if (get<0>(*_it)->activate == 1) // this cluster is in active cluster
                {
                    _it = (*it)->linkage.erase(_it);
                }
                else {
                    _it++;
                }
            }
            it++;
        }
    }
}

void PathPlanning::initialization()
{
    for (auto it = nodeList.begin(); it != nodeList.end(); it++)
    {
        if (mapping.readGridInfoByPoint(**it, 2) == 1) //?????????????
        {
            (*it)->clu->new_edge_cluster = 1;
        }
        delete *it;
    } 
    vector<node*>().swap(nodeList); //here can be deleted

    for (auto it = clusterList.begin(); it != clusterList.end(); it++)
    {
        if (mapping.readGridInfoByPoint((*it)->center, 0) == 1) //new added 
            (*it)->obed = 1;
        if ((*it)->new_edge_cluster == 0)
        {
            (*it)->activate = 0;
            historicalClusterList.push_back(*it);
            clusterList.erase(it);
            it--;
            continue;
        }
        else if ((*it)->nodes.size() < 0) //30
        {
            (*it)->fixed_center = 0;
        }
        else
        {
            (*it)->fixed_center = 1;
        }
        (*it)->init();
        node* centerNode = new node((*it)->center.x, (*it)->center.y, (*it)->center.z);
        centerNode->clu = *it;
        nodeList.push_back(centerNode);
        (*it)->nodes.push_back(centerNode);
        (*it)->updateParam(1, *centerNode);
    } //move unobservable clusters to his and pre-create nodes for clusters in observable region

    initClusterNet();

    vector<cluster*>().swap(allClusterList);
    allClusterList.insert(allClusterList.end(), historicalClusterList.begin(), historicalClusterList.end());
    vector<point>().swap(path_points); //relocad allClusterList after initilaizion and before the next GM, can be removed
}

cluster* PathPlanning::sampleCluster()
{
    double total_weights = 0;
    std::vector<double> weight_space;
    weight_space.reserve(clusterList.size());

    for (const auto& cluster : clusterList)
    {
        total_weights += cluster->sample_weight;
        weight_space.push_back(total_weights);
    }

    if (total_weights < 0.05)
        return nullptr;

    double sample = rd_result(gen) * total_weights;

    auto it = std::lower_bound(weight_space.begin(), weight_space.end(), sample);
    if (it != weight_space.end())
    {
        size_t index = std::distance(weight_space.begin(), it);
        return clusterList[index];
    }

    return nullptr; // 如果没有找到，返回 NULL
}

node* PathPlanning::getNearestNode(point random_point)
{
    cluster* nearest_clu;
    double nearest_clu_dist = 99999;
    for (auto it = clusterList.begin(); it != clusterList.end(); it++)
    {
        double _dist = (*it)->center - random_point;
        if (_dist < nearest_clu_dist) //add collision test here
        {
            nearest_clu = *it;
            nearest_clu_dist = _dist;
        }
    }

    node* nearest_node = NULL;
    float min_distance = numeric_limits<float>::max();
    for (int i = 0; i < nearest_clu->nodes.size(); i++) 
    {
        float distance = *(nearest_clu->nodes[i]) - random_point;
        if (distance < min_distance && distance > STEP_SIZE * 0.5)
        {
            min_distance = distance;
            nearest_node = nearest_clu->nodes[i];    
        }
        
    }

    return nearest_node;
}

cluster* PathPlanning::getNearestCluster(point random_point) {
    cluster* nearest_clu;
    double nearest_clu_dist = 99999;
    for (auto it = allClusterList.begin(); it != allClusterList.end(); it++)
    {
        double _dist = (*it)->center - random_point;
        if (_dist < nearest_clu_dist) //add collision test here
        {
            nearest_clu = *it;
            nearest_clu_dist = _dist;
        }
    }
    return nearest_clu;
}

double PathPlanning::collisionTest(point p1, point p2, double safe_dist) {
    char min_dist = 127;
    p1 = p1 + point(1e-9, 1e-9, 1e-9);
    double total_length = p2 - p1;
    int segments = int(total_length/0.05) + 1;
    point dist_per_seg((p2.x - p1.x)/segments, (p2.y - p1.y)/segments, (p2.z - p1.z)/segments);
    for (int i = 0; i <= segments; i++)
    {
        point p(p1.x + dist_per_seg.x*i, p1.y + dist_per_seg.y*i, p1.z + dist_per_seg.z*i);
        int dist = mapping.readGridInfoByPoint(p, 1);
        if (dist < min_dist && dist >= 0)
        {
            //cout << "COLLISION" << endl;
            min_dist = dist;
        }
    }

    if (p1.z < UAV_Z_MIN || p1.z > UAV_Z_MAX || p2.z < UAV_Z_MIN || p2.z > UAV_Z_MAX)
        return 0;
    if (safe_dist < 0)
        return double(min_dist) * 0.01;
    else if (min_dist > safe_dist * 100)
        return 1;
    else
        return 0;
}

int PathPlanning::passedGrids(point p1, point p2, int type = 0)
{
    int number = 0;
    double total_length = p2 - p1;
    int segments = int(total_length/0.1) + 1;
    point dist_per_seg((p2.x - p1.x)/segments, (p2.y - p1.y)/segments, (p2.z - p1.z)/segments);
    for (int i = 0; i <= segments; i++) {
        point p(p1.x + dist_per_seg.x*i, p1.y + dist_per_seg.y*i, p1.z + dist_per_seg.z*i);
        if (mapping.readGridInfoByPoint(p, type) == 1) {
            number ++;
        }
    }
    return number;
}

void PathPlanning::buildingClusterNet() 
{
    chrono::steady_clock::time_point t0 = chrono::steady_clock::now();

    double start_point_dist2obj = double(mapping.readGridInfoByPoint(startPoint, 1)) * 0.01;

    for (int i = 0; i < clusterList.size(); i++)
    {
        for (int j = i + 1; j < allClusterList.size(); j++)
        {
            //if (min(clusterList[i]->nodes.size(), clusterList[j]->nodes.size()) < 5)
            //    continue;
            double dist = 0;
            point extended_point1 = allClusterList[j]->center + (goalPoint + (-allClusterList[j]->center)).normalize() * 0.6; //add thsi node
            point extended_point2 = allClusterList[j]->center + (allClusterList[j]->center + (-startPoint)).normalize() * 0.6;
            
            if ((clusterList[i]->center - allClusterList[j]->center < MAX_CLUSTER_RADIUS * 2.5 + 0.25 && clusterList[i]->type <= 1)
                || (clusterList[i]->center - allClusterList[j]->center < MAX_CLUSTER_RADIUS * 2.5 + 1.0 && clusterList[i]->type == 3)
                            || (clusterList[i]->type == 2 && passedGrids(allClusterList[j]->center, clusterList[i]->center) < 10
                                && ((mapping.readGridInfoByPoint(extended_point1, 0) == 0 && mapping.readGridInfoByPoint(extended_point1, 1) > 30)
                                || (mapping.readGridInfoByPoint(extended_point2, 0) == 0 && mapping.readGridInfoByPoint(extended_point2, 1) > 30)))) 
            {
                point intersection_point(0, 0, 0);

                if (collisionTest(clusterList[i]->center, allClusterList[j]->center, 
                        clusterList[i]->type == 1 ? min(start_point_dist2obj - 1e-1, SAFE_DIST) : SAFE_DIST) == 0)
                {
                    // Get the mean center of node in which can link to the both clusters
                    point intersection_points_sum(0, 0, 0);
                    int intersection_points_num = 0;
                    vector<node*> candidate_nodes;
                    candidate_nodes.insert(candidate_nodes.end(), clusterList[i]->nodes.begin(), clusterList[i]->nodes.end());
                    candidate_nodes.insert(candidate_nodes.end(), allClusterList[j]->nodes.begin(), allClusterList[j]->nodes.end());
                    for (auto it = candidate_nodes.begin(); it != candidate_nodes.end(); it++)
                    {
                        if (collisionTest(**it, clusterList[i]->center, SAFE_DIST - 0.1) == 1 && 
                                collisionTest(**it, allClusterList[j]->center, SAFE_DIST - 0.1) == 1)
                        {
                            intersection_points_sum = intersection_points_sum + **it;
                            intersection_points_num ++;
                        }
                    }
                    if (intersection_points_num > 0)
                    {
                        intersection_point.x = intersection_points_sum.x / intersection_points_num; 
                        intersection_point.y = intersection_points_sum.y / intersection_points_num;
                        intersection_point.z = intersection_points_sum.z / intersection_points_num;
                    }
                    else if (clusterList[i]->parent == allClusterList[j] || allClusterList[j]->parent == clusterList[i])
                    {
                        dist += 100.0;
                    }
                    else
                    {
                        // Skip this step if the corridor is wide
                        continue;
                    }
                    dist += (clusterList[i]->center - intersection_point)
                             + (intersection_point - allClusterList[j]->center); //!!!!!!!!!!!!!
                }
                /*if (collisionTest(clusterList[i]->center, allClusterList[j]->center, SAFE_DIST - 0.1) == 0) {
                    continue;
                }*/
                else
                {
                    dist += clusterList[i]->center - allClusterList[j]->center; //!!!!!!!!!!!!!!!!!
                }
                clusterList[i]->linkage.push_back(make_tuple(allClusterList[j], dist, intersection_point));
                allClusterList[j]->linkage.push_back(make_tuple(clusterList[i], dist, intersection_point));
            }
        }
    }

    /*if (clusterList[1]->type == 2)
    {
        cluster* goalCluster = clusterList[1];
        cout << "goal_link_num: " << goalCluster->linkage.size() << endl;
        double min_grid_num = 999999;
        for (auto& cl : goalCluster->linkage){
            int cur_grid_num = passedGrids(get<0>(cl)->center, goalPoint);
            if (cur_grid_num < min_grid_num)  min_grid_num = cur_grid_num;
        }
    
        for (auto it = goalCluster->linkage.begin(); it != goalCluster->linkage.end(); it++)
        {
            if (passedGrids(get<0>(*it)->center, goalCluster->center) > min_grid_num + 5)
            {
                cluster* target_clu = get<0>(*it);
                target_clu->linkage.erase(remove_if(target_clu->linkage.begin(), target_clu->linkage.end(),
                [it_copy=*it](tuple<cluster*, double, point>& item) {
                    return (get<1>(item) - get<1>(it_copy)) < 1e-6; // 比较条件
                }), target_clu->linkage.end());
                goalCluster->linkage.erase(it);
                it--;
            }
        }
    }*/
    

    chrono::steady_clock::time_point t1 = chrono::steady_clock::now();
    chrono::duration<double> THIRD_POINT_TIME = chrono::duration_cast<chrono::duration<double>>( t1-t0 );
    cout<<"Build cluster net time = "<<THIRD_POINT_TIME.count()<<" seconds. "<<endl;
}

vector<point> PathPlanning::searchClusterNet(cluster* c1, cluster* c2)
{
    chrono::steady_clock::time_point t0 = chrono::steady_clock::now();
    // Search the shortest cluster path in the cluster net
    cluster* start = c1;
    cluster* end = c2;
    std::unordered_map<cluster*, double> distances;
    std::unordered_map<cluster*, cluster*> predecessors;
    for (auto cl : allClusterList) {
        distances[cl] = std::numeric_limits<double>::infinity();
        predecessors[cl] = nullptr;
    }
    distances[start] = 0.0;

    auto compare = [](std::pair<cluster*, double> a, std::pair<cluster*, double> b) {
        return a.second > b.second;
    };
    std::priority_queue<std::pair<cluster*, double>, std::vector<std::pair<cluster*, double>>, decltype(compare)> pq(compare);
    pq.push({start, 0.0});
    cout << "sc1" << endl;

    while (!pq.empty()) {
        auto [current, currentDist] = pq.top();
        pq.pop();

        if (current == end) {
            break;
        }

        for (auto& [neighbor, weight, p] : current->linkage) {
            double newDist = currentDist + weight;
            newDist -= 0.10 * (std::count_if(prev_cluster_path.begin(), prev_cluster_path.end(), [&](const point & cp) 
                        { return current->center - cp < 1e-6; }) && 
                                std::count_if(prev_cluster_path.begin(), prev_cluster_path.end(), [&](const point & cp) 
                        { return neighbor->center - cp < 1e-6; }));
            newDist += 0.10;
            if (newDist < distances[neighbor]) {
                distances[neighbor] = newDist;
                predecessors[neighbor] = current;
                pq.push({neighbor, newDist});
            }
        }
    }
    cout << "sc2" << endl;

    // Reconstruct the shortest path
    std::vector<cluster*> path;
    for (cluster* at = end; at != nullptr; at = predecessors[at]) {
        path.push_back(at);
    }

    vector<point> _cluster_path_points;
    for (int i = 0; i < path.size(); i++)
    {
        _cluster_path_points.push_back(path[i]->center);
        if (i == path.size()-1) break;
        for (int j = 0; j < path[i]->linkage.size(); j++)
        {
            if (get<0>(path[i]->linkage[j]) == path[i + 1])
            {
                point _p = get<2>(path[i]->linkage[j]);
                if (_p - point(0, 0, 0) > 1e-6)
                    _cluster_path_points.push_back(_p);
                break;
            }
        }
    }
    prev_cluster_path = _cluster_path_points;

    chrono::steady_clock::time_point t1 = chrono::steady_clock::now();
    chrono::duration<double> time_used = chrono::duration_cast<chrono::duration<double>>( t1-t0 );
    cout<<"Search net cost = "<<time_used.count()<<" seconds. "<<endl;

    return _cluster_path_points;
}

void PathPlanning::generateBeizerCurvePath(int STATE)
{
    chrono::steady_clock::time_point t0 = chrono::steady_clock::now();

    // !!!!!!!!!!!!!!!!!!!!!!!! ADDITIONAL TEST FAKE CODE !!!!!!!!!!!!!!!!!!!!!!
    cluster* goalCluster = addEndCluster(goalNode, STATE == 0 ? 2 : 3); //getNearestCluster(goalPoint); // Change in real_flight !!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    cluster* startCluster = addEndCluster(startNode, 1);
    goalNode->clu = goalCluster;
    
    cout << "START AND GOAL CLUS: " << endl;
    startCluster->center.print();
    goalCluster->center.print();
    cout << "GOAL_STATE: " << (STATE == 0 ? 2 : 3) << endl;

    allClusterList.insert(allClusterList.begin(), clusterList.begin(), clusterList.end());

    cout << "BBB" << endl;
    buildingClusterNet();
    //write();

    cout << "LINK SIZE" << endl;
    cout << startCluster->linkage.size() << endl;
    cout << goalCluster->linkage.size() << endl;
    /*for (auto i = 0; i < goalCluster->linkage.size(); i++)
    {
        get<0>(goalCluster->linkage[i])->center.print();
        get<2>(goalCluster->linkage[i]).print();
        cout << "~" << endl;
    }*/

   cluster_path_points = searchClusterNet(startCluster, goalCluster);
   //cluster_path_points.push_back(*startNode);

    cout << "START_POINT";
    startNode->print();

    cout << "S2" << endl;

    std::reverse(cluster_path_points.begin(), cluster_path_points.end());

    cout << "S3" << endl;

    cluster_path_points.insert(cluster_path_points.begin()+1, startNextPoint);
    cluster_path_points.insert(cluster_path_points.end()-1, point(goalNode->x, goalNode->y - 0.3, goalNode->z));

    cout << "CLUSTER_PATH_SIZE: " << cluster_path_points.size() << endl;
    /*for (int i = 0; i < cluster_path_points.size(); i++)
    {
        cluster_path_points[i].print();
    }
    cout << "---" << endl;*/
    //write();

    vector<point> initial_path_points = cluster_path_points;
    
    // Partical filter
    double sample_range = 0.8;
    for (int round = 0; round < 6; round++)
    {
        if (round != 0 && initial_path_points.size() >= 5) // contain found faulure case
        {
            for (auto it = initial_path_points.begin()+2; it != initial_path_points.end()-2; it++)
            {
                point _p_prev = *(it-2);
                point _p0 = *(it-1);
                point _p1 = *it;
                point _p2 = *(it+1);
                point _p_next = *(it+2);

                double min_dist = collisionTest(_p0, _p2, -1);
                if (collisionTest(_p0, _p2, 0.7) == 1 && 
                        abs(pi - calculateAngle(_p_prev, _p0, _p2)) < pi/4.0 && abs(pi - calculateAngle(_p0, _p2, _p_next)) < pi/4.0)
                {
                    initial_path_points.erase(it);
                    it--;
                }
            }
        }

        for (int i = 2; i < initial_path_points.size()-2; i++)
        {
            vector<point> sampled_points;
            for (int n = 0; n < 100; n++)
            {
                point dp(uniformSample(-sample_range, sample_range), 
                        uniformSample(-sample_range, sample_range),
                        uniformSample(-sample_range, sample_range));
                point _p = initial_path_points[i] + dp;
                sampled_points.push_back(_p);
            }

            double min_PF_penalty = 99999999;
            point min_PF_penalty_point;
            for (int n = 0; n < 100; n++)
            {
                cluster* min_actual_dist_clu = NULL;
                point p0 = initial_path_points[i-1];
                point p1 = sampled_points[n];
                point p2 = initial_path_points[i+1];

                double extend_length_a = min(0.5, (p0 - p1) * 0.3);
                double extend_length_b = min(0.5, (p2 - p1) * 0.3);

                double l = (p2 - p0 + 1e-9);
                double dx = (p2.x - p0.x) / l;
                double dy = (p2.y - p0.y) / l;
                double dz = (p2.z - p0.z) / l;
                point pa(p1.x - dx * extend_length_a, p1.y - dy * extend_length_a, p1.z - dz * extend_length_a);
                point pb(p1.x + dx * extend_length_b, p1.y + dy * extend_length_b, p1.z + dz * extend_length_b);

                double pa_d_min = collisionTest(p0, p1, -1);
                double pb_d_min = collisionTest(p1, p2, -1);
                
                if (pa_d_min > 0.1 && pb_d_min > 0.1) //0.3
                {
                    double _dist = 1.0*((point(p0.x, p0.y) - point(p1.x, p1.y)) + (point(p2.x, p2.y) - point(p1.x, p1.y))) + 
                                    10.0 * (abs(p0.z - p1.z) + abs(p2.z - p1.z));

                    double p1_d = double(mapping.readGridInfoByPoint(p1, 1)) * 0.01;
                    double pa_d = double(mapping.readGridInfoByPoint(pa, 1)) * 0.01;
                    double pb_d = double(mapping.readGridInfoByPoint(pb, 1)) * 0.01;

                    double penlty_p1 = (mapping.readGridInfoByPoint(p1, 1) > 80) * 2.0;
                    double penlty_p_min = 1.0 / (max(min(pa_d_min, 0.7) - 0.2, 1e-9)) * 2.0 + (pa_d_min < 0.30) * 1000.0
                                         + 1.0 / (max(min(pb_d_min, 0.7) - 0.2, 1e-9)) * 2.0 + (pb_d_min < 0.30) * 1000.0; 
                    double penlty_length = (p0 - p1 < 1.0 || p1 - p2 < 1.0) * 100.0 * 0.0;
                    double penlty_angle = (pow(pi - calculateAngle(p0, p1, p2), 2)) * 10.0;

                    double PF_penalty = _dist + penlty_p1 + penlty_p_min + penlty_length + penlty_angle; 
            
                    if (PF_penalty < min_PF_penalty)
                    {
                        min_PF_penalty = PF_penalty;
                        min_PF_penalty_point = p1;
                    }
                }
                
            }

            initial_path_points[i] = min_PF_penalty_point;
        }
        sample_range *= 0.7;
    }

    path_points = initial_path_points;
    
    /*cout << "Path Points" << endl;
    for (auto& p : path_points)
    {
        p.print();
    }*/

    chrono::steady_clock::time_point t1 = chrono::steady_clock::now();
    chrono::duration<double> time_used = chrono::duration_cast<chrono::duration<double>>( t1-t0 );
    cout << "Bezier path time = "<<time_used.count()<<" seconds. "<<endl;
}

cluster* PathPlanning::addEndCluster(node* added_node, int type)
{
    cluster* added_cluster = new cluster(added_node);
    added_cluster->id = global_node_id++;
    clusterList.insert(clusterList.begin(), added_cluster);
    added_cluster->nodes.push_back(added_node);
    added_cluster->type = type;
    if (type == 2)
    {
        point added_point = *added_node;
        added_cluster->nodes.push_back(new node(added_point.x + 0.6 * (added_point + (-goalPoint)).normalize().y, 
                                                added_point.y - 0.6 * (added_point + (-goalPoint)).normalize().x,
                                                added_point.z));
        added_cluster->nodes.push_back(new node(added_point.x - 0.6 * (added_point + (-goalPoint)).normalize().y, 
                                                added_point.y + 0.6 * (added_point + (-goalPoint)).normalize().x,
                                                added_point.z));
    }
    return added_cluster;
}
//***************************************** */

void PathPlanning::planning()
{
    startNode = new node(startPoint.x, startPoint.y, startPoint.z);
    goalNode = new node(goalPoint.x, goalPoint.y, goalPoint.z);
    //vector<node*>().swap(nodeList);
    if (clusterList.size() == 0)
    {
        node* startNextNode = new node(startNextPoint.x, startNextPoint.y, startNextPoint.z);
        nodeList.push_back(startNextNode);

        cluster* first_cluster = new cluster(startNextNode);
        first_cluster->id = global_node_id++;
        clusterList.push_back(first_cluster);
        startNextNode->clu = first_cluster;
        first_cluster->nodes.push_back(startNextNode);
    }
    
    int FIND_GOAL_STATE = 0;
    int sample_times = 0;

    while(1)
    {
        sample_times ++;
        if (sample_times > 50000)
        {
            cout << "error stop (total samples)" << endl;
            cout << "node list size:" << nodeList.size() << endl;
            for (int i = 0; i < nodeList.size(); i++)
            {
                nodeList[i]->print();
            }
            buildingClusterNet();
            write();
            cout << "sample points has been written" << endl;
            sleep(100000);
        }

        cluster* clu = sampleCluster();
        if (clu == NULL)
        {
            cout << "The space is well extended!" << endl;
            cout << "Total sample points: " << sample_times << endl;
            cout << "Total nodes: " << nodeList.size() << endl;
            cout << "Total clusters: " << clusterList.size() << endl;
            generateBeizerCurvePath(FIND_GOAL_STATE);
            break;
        }
        point random_point = clu->samplePoint() + clu->center;
        node* nearestNode = getNearestNode(random_point);

        if (nearestNode == NULL)
            continue;

        double rate_factor = STEP_SIZE / (random_point - *nearestNode);
        double dx = (random_point.x - nearestNode->x) * rate_factor;
        double dy = (random_point.y - nearestNode->y) * rate_factor;
        double dz = (random_point.z - nearestNode->z) * rate_factor;
    
        node* newNode = new node(nearestNode->x + dx, nearestNode->y + dy, nearestNode->z + dz);
        newNode->parent = nearestNode;

        if (collisionTest(*newNode, *nearestNode, SAFE_DIST) == 0 || 
            collisionTest(*newNode, nearestNode->clu->center, SAFE_DIST) == 0) 
        {
            clu->updateParam(0, *newNode);
            //delete newNode;
            continue;
        }

        newNode->observe_state = mapping.readGridInfoByPoint(*newNode, 0) || *newNode - point(T_wi[0], T_wi[1], T_wi[2]) < 1.0;  // dist2obj < 50 will also be accounted as obed area

        bool center_in_obing  = mapping.readGridInfoByPoint(clu->center, 2) || *newNode - point(T_wi[0], T_wi[1], T_wi[2]) < 1.0;

        if (center_in_obing == 0 && *newNode - clu->center < MAX_CLUSTER_RADIUS)
        {
            clu->updateParam(0, *newNode);
            continue;
        }

        if (nearestNode->clu == clu)
        {
            if (*newNode - clu->center < MAX_CLUSTER_RADIUS)
            {
                newNode->clu = clu;
                clu->nodes.push_back(newNode);
                clu->updateParam(1, *newNode);
                //clu->center.print();
            }
            else
            {
                if (newNode->observe_state != 1) 
                {
                    newNode->clu = clu;
                    clu->nodes.push_back(newNode);
                    clu->updateParam(0, *newNode);
                }
                else
                {
                    clu->updateParam(0, *newNode);
                    if (mapping.readGridInfoByPoint(*newNode, 2) == 1)
                    // deltete the "if" in simulation
                    {
                        cluster* newCluster = new cluster(newNode);
                        newCluster->id = global_node_id++;
                        newCluster->parent = clu;
                        clusterList.push_back(newCluster);
                        newNode->clu = newCluster;
                        newCluster->nodes.push_back(newNode);
                    }
                    else
                    {
                        continue;
                    }
                }   
            }
        } 
        else
        {
            clu->updateParam(0, *newNode);
            newNode->clu = nearestNode->clu;
            nearestNode->clu->nodes.push_back(newNode);
            nearestNode->clu->updateParam(1, *newNode);
        }

        newNode->cost = newNode->parent->cost + (*newNode - *(newNode->parent));
        nodeList.push_back(newNode);
        //cout << "NODE_TO_GOAL: " << *newNode - *goalNode << endl;
        if (FIND_GOAL_STATE == 0 && *newNode - *goalNode <= STEP_SIZE * 1.5 && collisionTest(*newNode, *goalNode, SAFE_DIST) == 1) //3.0
        {
            cout << "The path has been found!";
            newNode->print();
            cout << "Total sample points: " << sample_times << endl;
            cout << "Total nodes: " << nodeList.size() << endl;
            cout << "Total clusters: " << clusterList.size() << endl;
            FIND_GOAL_STATE = 1;
            //goalNode->parent = newNode;
            //goalNode->clu = newNode->clu;
        }
    }

    // !!!!!!!!!!!!!!!!!!!!!!!! ADDITIONAL TEST FAKE CODE !!!!!!!!!!!!!!!!!!!!!!
    /*if (point(T_wi[0], T_wi[1], T_wi[2]) - point(0, 0, 1.0) > 5.0) {
        vector<point> fake_path = searchClusterNet(getNearestCluster(goalPoint), getNearestCluster(point(0, 0, 1.0)));
        cout << "----------------------------" << endl;
        cout << "FACK_PATH: " << endl;
        getNearestCluster(goalPoint)->center.print();
        getNearestCluster(point(0, 0.0, 1.0))->center.print();
        cout << "----------------------------" << endl;
        cluster_path_points.insert(cluster_path_points.begin(), fake_path.begin(), fake_path.end());
    }*/
}

vector<point> PathPlanning::showLinkage()
{
    vector<point> linkage_vector;
    for (int i = 0; i < allClusterList.size(); i++)
    {
        for (int j = 0; j < allClusterList[i]->linkage.size(); j++)
        {
            linkage_vector.push_back(allClusterList[i]->center);
            linkage_vector.push_back(get<0>(allClusterList[i]->linkage[j])->center);
        }
    }
    for (auto it = allClusterList.begin(); it != allClusterList.end(); it++)
    {
        for (int i = 0; i < (*it)->linkage.size(); i++)
        {
            cluster* target_clu = get<0>((*it)->linkage[i]);
            for (auto _it = target_clu->linkage.begin(); _it != target_clu->linkage.end(); _it++)
            {
                if (*(it) == get<0>(*_it))
                {
                    //cout << "PASS IN TEST" << endl;
                    goto TEST;
                }
            }
            cout << "ERROR IN TEST" << endl;
            TEST:;
        }
    }
    
    return linkage_vector;
}

void PathPlanning::write()
{
    static int times = 0;
    string str = to_string(times);
    str = "./show/path_files/" + str + ".dat";
    ofstream outfile(str.c_str(), ios::out | ios::binary);

    vector<point> linkage_vector = showLinkage();
    
    int path_point_num[6];
    double path_data[500][3] = {0};
    double opt_path_data[500][3] = {0};
    double sample_date[50000][4] = {0};
    double center_date[5000][3] = {0};
    double linkage_data[50000][3] = {0};
    double clu_path_data[500][3] = {0};

    path_point_num[0] = path_points.size();
    path_point_num[1] = opt_path_points.size();
    path_point_num[2] = nodeList.size();
    path_point_num[3] = clusterList.size();
    path_point_num[4] = linkage_vector.size();
    path_point_num[5] = cluster_path_points.size();

    cout << "Write 1" << endl;
    for (int i = 0; i < path_points.size(); i++)
    {
        path_data[i][0] = path_points[i].x;
        path_data[i][1] = path_points[i].y;
        path_data[i][2] = path_points[i].z;
    }
    cout << "Write 2" << endl;
    for (int i = 0; i < opt_path_points.size(); i++)
    {
        opt_path_data[i][0] = opt_path_points[i].x;
        opt_path_data[i][1] = opt_path_points[i].y;
        opt_path_data[i][2] = opt_path_points[i].z;
    }
    cout << "Write 3" << endl;
    for (int i = 0; i < nodeList.size(); i++)
    {
        //if (nodeList[i]->observe_state == 1)
        //    continue;
        sample_date[i][0] = nodeList[i]->x;
        sample_date[i][1] = nodeList[i]->y;
        sample_date[i][2] = nodeList[i]->z;
        sample_date[i][3] = nodeList[i]->clu->id;
    }
    cout << "Write 4" << endl;
    for (int i = 0; i < clusterList.size(); i++)
    {
        center_date[i][0] = clusterList[i]->center.x;
        center_date[i][1] = clusterList[i]->center.y;
        center_date[i][2] = clusterList[i]->center.z;
    }
    cout << "Write 5" << endl;
    for (int i = 0; i < linkage_vector.size(); i++)
    {
        linkage_data[i][0] = linkage_vector[i].x;
        linkage_data[i][1] = linkage_vector[i].y;
        linkage_data[i][2] = linkage_vector[i].z;
    }
    cout << "Write 6" << endl;
    for (int i = 0; i < cluster_path_points.size(); i++)
    {
        clu_path_data[i][0] = cluster_path_points[i].x;
        clu_path_data[i][1] = cluster_path_points[i].y;
        clu_path_data[i][2] = cluster_path_points[i].z;
    }
    cout << "Write 7" << endl;
    outfile.write((char*)&path_point_num, sizeof(path_point_num));
    outfile.write((char*)&path_data, sizeof(path_data));
    outfile.write((char*)&opt_path_data, sizeof(opt_path_data));
    outfile.write((char*)&sample_date, sizeof(sample_date));
    outfile.write((char*)&center_date, sizeof(center_date));
    outfile.write((char*)&linkage_data, sizeof(linkage_data));
    outfile.write((char*)&clu_path_data, sizeof(clu_path_data));

    times++;
}