// Coordinate system: based on (0, 0, 0) of the whole map
#include "mapping.h"

#define pi 3.1415926

using namespace std;

// Get adjacent sub map from the current sub_map
sub_map* sub_map::X_prev() {return link[0][0];}
sub_map* sub_map::X_next() {return link[0][1];}
sub_map* sub_map::Y_prev() {return link[1][0];}
sub_map* sub_map::Y_next() {return link[1][1];}
sub_map* sub_map::Z_prev() {return link[2][0];}
sub_map* sub_map::Z_next() {return link[2][1];}

// Create a layer 
// Input: coordinate_flat the direction of the flat
// 0: XY, 1: XZ, 2: YZ
// Output: the base ([0, 0]) of the created layer
sub_map* Mapping::createLayer(int coordinate_flat)
{
    const int activate_axes[3][2] = { {0, 1}, {0, 2}, {1, 2} };
    auto activate_axis = activate_axes[coordinate_flat];

    vector<vector<sub_map*>> sub_maps(10, vector<sub_map*>(10, nullptr));
    sub_map* base_sub_map = nullptr;
    
    for (int i = 0; i < 10; i++)
    {
        for (int j = 0; j < 10; j++)
        {
            sub_map* new_sub_map = new sub_map;
            if (i == 0 && j == 0)
            {
                base_sub_map = new_sub_map;
            }
            if (i != 0) 
            {
                new_sub_map->link[activate_axis[0]][0] = sub_maps[i-1][j];
                sub_maps[i-1][j]->link[activate_axis[0]][1] = new_sub_map;
            }
            if (j != 0) 
            {
                new_sub_map->link[activate_axis[1]][0] = sub_maps[i][j-1];
                sub_maps[i][j-1]->link[activate_axis[1]][1] = new_sub_map;
            }
            sub_maps[i][j] = new_sub_map;
        }
    }
    return base_sub_map;
}


// Get the specified sub_map with index [x, y, z]
sub_map* Mapping::getSubMap(int x, int y, int z)
{
    sub_map* target_sub_map = base_sub_maps;
    for (int i = 0; i < x; i++) target_sub_map = target_sub_map->X_next();
    for (int j = 0; j < y; j++) target_sub_map = target_sub_map->Y_next();
    for (int k = 0; k < z; k++) target_sub_map = target_sub_map->Z_next();
    return target_sub_map;
}

// Get the specified sub_map with index [c1, c2] at flat direction coordinate_flat
// Input: coordinate_flat -> the flat direction (0: XY, 1: XZ, 2: YZ)
//        layer -> the index of the third dimension
//        target_sub_map -> the based sub_map
// Output: the specified sub_map
sub_map* Mapping::getSubMapLayer(int coordinate_flat, int layer, int c1, int c2, sub_map* target_sub_map)
{
    int moves[3][3] = { {c1, c2, layer}, {c1, layer, c2}, {layer, c1, c2} };
    sub_map* (sub_map::*move_funcs[3])() = { &sub_map::X_next, &sub_map::Y_next, &sub_map::Z_next };

    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < moves[coordinate_flat][i]; j++)
        {
            target_sub_map = (target_sub_map->*move_funcs[i])();
        }
    }
    return target_sub_map;
}

// Link layers into a 3D map
// Input: coordinate_flat -> the flat direction (0: XY, 1: XZ, 2: YZ)
//        link_direction -> the link direction of layer the top (1) or down (0) side
//        add_layer -> the index to add layer (the order of the new added layer, this can be the total layers of the cuurent whole map)
//        created_layer_base -> the base of the new added layer
// Output: None
void Mapping::linkLayer(int coordinate_flat, int link_direction, int add_layer, sub_map* created_layer_base)
{ 
    int layer = link_direction ? add_layer : 0;

    for (int i = 0; i < 10; i++)
    {
        for (int j = 0; j < 10; j++)
        {
            sub_map* current_base = getSubMapLayer(coordinate_flat, layer, i, j, base_sub_maps);
            sub_map* current_created_layer_base = getSubMapLayer(coordinate_flat, 0, i, j, created_layer_base);
            current_created_layer_base->link[2-coordinate_flat][1-link_direction] = current_base;
            current_base->link[2-coordinate_flat][link_direction] = current_created_layer_base;
        }
    }

    if (link_direction == 0)
    {
        base_sub_maps = created_layer_base;
    }
}

// Delete the top or the bottom layer at the specified flat
// Input: coordinate_flat -> the flat direction (0: XY, 1: XZ, 2: YZ)
//        link_direction -> the link direction of layer the top (1) or down (0) side
// OutPut: None
void Mapping::deleteLayer(int coordinate_flat, int link_direction)
{
    link_direction = (link_direction == 0) ? 1 : 0;

    if (link_direction == 0) {
        base_sub_maps = getSubMapLayer(coordinate_flat, 1, 0, 0, base_sub_maps);
    }

    int layer = link_direction ? 8 : 0;

    for (int i = 0; i < 10; i++)
    {
        for (int j = 0; j < 10; j++)
        {
            sub_map* current_base = getSubMapLayer(coordinate_flat, layer, i, j, base_sub_maps);
            delete current_base->link[2-coordinate_flat][link_direction];
            current_base->link[2-coordinate_flat][link_direction] = NULL;
        }
    }
}

// Update the whole map
// Input: coordinate_flat -> the flat direction (0: XY, 1: XZ, 2: YZ)
//        link_direction -> the link direction of layer the top (1) or down (0) side
// Action: delete the outer layer and create a new one at the near side, then update the base_coordinate 
// Output: None
void Mapping::updateMap(int coordinate_flat, int link_direction)
{
    deleteLayer(coordinate_flat, link_direction);
    sub_map* added_sub_map_base = createLayer(coordinate_flat);
    linkLayer(coordinate_flat, link_direction, 8, added_sub_map_base);

    if (link_direction == 1)
        *base_coordinate.vec[2-coordinate_flat] += 1.0;
    else if (link_direction == 0)
        *base_coordinate.vec[2-coordinate_flat] -= 1.0;
}

// Update associated parmenters and the whole map
// Input: T_wi[0], T_wi[1], T_wi[2] -> the new base_coordinate
// Action: modify the whole map and the base_coordinate
// Output: base_coordinate -> the base of the whole map
void Mapping::moveMap()
{
    point cur_coordinate(T_wi[0], T_wi[1], T_wi[2]);
    point d_coordinate = (cur_coordinate + point(-5.0, -5.0, -5.0) + (-base_coordinate));
    if (d_coordinate.x < -1.0)
    {
        updateMap(2, 0);
        base_coordinate.x -= 1.0;
    } 
    else if (d_coordinate.x > 1.0)
    {
        updateMap(2, 1);
        base_coordinate.x += 1.0;
    }
    if (d_coordinate.y < -1.0)
    {
        updateMap(1, 0);
        base_coordinate.y -= 1.0;
    }
    else if (d_coordinate.y > 1.0)
    {
        updateMap(1, 1);
        base_coordinate.y += 1.0;
    }
    if (d_coordinate.z < -1.0)
    {
        updateMap(0, 0);
        base_coordinate.z -= 1.0;
    }
    else if (d_coordinate.z > 1.0) 
    {
        updateMap(0, 1);
        base_coordinate.z += 1.0;
    }
}

// Initialize the whole map
// Action: Create the whole map layer by layer
void Mapping::initMap()
{
    base_coordinate = point(-5.0, -5.0, -5.0);

    base_sub_maps = createLayer(0);
    sub_map* current_sub_map_base;
    for (int i = 0; i < 9; i++)
    {
        cout << "-layer-" << endl;
        current_sub_map_base = createLayer(0);
        linkLayer(0, 1, i, current_sub_map_base);
    }
}

// Get the corresponding grid from the point
// Input: p -> the point based on the origin point of the whole local map
// Output: cur_sub_map -> the sub_map the point in
//         x, y, z -> the specified grid the point in
tuple<sub_map*, int, int, int> Mapping::point2Grid(point p)
{
    int X = floor(p.x);
    int Y = floor(p.y);
    int Z = floor(p.z);
    sub_map* cur_sub_map = getSubMap(X, Y, Z);
    return {cur_sub_map, int((p.x - X) / 0.1), int((p.y - Y) / 0.1), int((p.z - Z) / 0.1)};
}

// Check whether a point is in the local map
bool Mapping::inMap(point p)
{
    if (p.x >= 10 || p.x < 0 || p.y >= 10 || p.y < 0 || p.z >= 10 || p.z < 0)
        return false;
    else
        return true;
}

// Read the specified data by point
// Input: p -> the point in the world coordinate system
//        state -> data_type: 0, ob; 1, dist2obj, 2, obing;
// Output: the data stored
char Mapping::readGridInfoByPoint(point p, int state = 0) // 
{
    if (inMap(p + (-base_coordinate)) == 0) 
        return -1;
    auto [_sub_map, x, y, z] = point2Grid(p + (-base_coordinate));

    char info_arrays[] = {
        _sub_map->ob[x][y][z],
        _sub_map->dist2obj[x][y][z],
        _sub_map->obing[x][y][z]
    };
    return info_arrays[state];
}

// Transform a point to the world coordinate system to the depth system
point Mapping::toDepthSystem(point p)
{
    Vector3d p_world, p_imu, p_depth;
    p_world << p.x, p.y, p.z;
    p_imu = R_wi_inv*(p_world - T_wi);
    p_depth = R_id_inv*(p_imu - T_id);
    return point(p_depth[0], p_depth[1], p_depth[2]);
}

// Check whether a point in depth system is in the sight of the depth camera
int Mapping::inSight(point p)
{
    return (p.x > -0.827583021 * p.z && p.x < 0.833189851 * p.z &&
            p.y > -0.619480655 * p.z && p.y < 0.628048263 * p.z &&
            p.z > 0 && p.z < SIGHT_RANGE) ? 1 : 0;
}

int Mapping::worldinSight(point p)
{
    p = toDepthSystem(p);
    return (p.x > -0.827583021 * p.z && p.x < 0.833189851 * p.z &&
            p.y > -0.5 * p.z && p.y < 0.5 * p.z &&
            p.z > 0 && p.z < SIGHT_RANGE) ? 1 : 0;
}

// Get the sub_map type
// Input: base -> the left, front, low corner of the specified grid
//        size -> the size of the grid (1.0: the sub map; 0.1, the grid in the sub map)
//        in_sight_required -> the requirement of a corner point accounting to the requirement
// Action: counting the number of points among the 8 corner points in which state is highter than the required 
// Output: the type of the grid
int Mapping::gridinSight(point base, double size, int in_sight_required)
{
    point corner_points[8] = {
        {base.x, base.y, base.z},
        {base.x + size, base.y, base.z},
        {base.x, base.y + size, base.z},
        {base.x, base.y, base.z + size},
        {base.x + size, base.y + size, base.z},
        {base.x, base.y + size, base.z + size},
        {base.x + size, base.y, base.z + size},
        {base.x + size, base.y + size, base.z + size}
    };

    int in_sight_num_list[4] = {0};

    for (const auto& corner : corner_points) {
        int _state = inSight(toDepthSystem(corner));
        for (int j = _state; j >= 0; --j)
            in_sight_num_list[j]++;
    }

    for (int j = 3; j >= 0; --j) {
        if (in_sight_num_list[j] >= in_sight_required)
            return j;
    }
    return -1;
}

// Update the local map from the depth camera data 
void Mapping::updateMapFromNewObservation()
{
    R_wi_inv = R_wi.inverse();
    R_id_inv = R_id.inverse();

    for (int i = 0; i < 10; i++){
        for (int j = 0; j < 10; j++){
            for (int k = 0; k < 10; k++){
                sub_map* cur_sub_map = getSubMap(i, j, k);
                point base_in_world(base_coordinate.x + double(i), base_coordinate.y + double(j), base_coordinate.z + double(k));
                
                int sub_map_state = gridinSight(base_in_world, 1.0, 1); // change to depth system

                if (sub_map_state == 1)
                    cur_sub_map->OCCPUPAED = 1;
                else
                {
                    cur_sub_map->OCCPUPAED = 0;
                    std::fill(getSubMap(i, j, k)->obing[0][0], getSubMap(i, j, k)->obing[0][0] + 1000, 0);
                    continue;
                }                  

                for (int x = 0; x < 10; x++){
                    for (int y = 0; y < 10; y++){
                        for (int z = 0; z < 10; z++){
                            point grid_base_in_world = base_in_world + point(double(x)*0.1, double(y)*0.1, double(z)*0.1);
                            int in_sight_state = gridinSight(grid_base_in_world, 0.1, 7);
                            if (grid_base_in_world.z < MAP_Z_MIN || grid_base_in_world.z > MAP_Z_MAX || in_sight_state == 0) 
                            {
                                cur_sub_map->obing[x][y][z] = 0;
                                continue;
                            }

                            point center_point_in_world = grid_base_in_world + point(0.05, 0.05, 0.05);
                            point center_point_in_depth = toDepthSystem(center_point_in_world);
                            
                            int ux = round(center_point_in_depth.x * 384.7606201171875) / center_point_in_depth.z + 318.4213562011719;
                            int uy = round(center_point_in_depth.y * 384.7606201171875) / center_point_in_depth.z + 241.6482391357422;

                            if (ux < 0 || ux >= 640 || uy < 0 || uy >= 480) 
                            {
                                cur_sub_map->obing[x][y][z] = 0;
                                continue;
                            }
                            point point_c = visual_plane[ux][uy]; // Depth image
                            double dz_depth2grid = center_point_in_depth.z - point_c.z; // >0: grid after wall; <0: grid brfore the wall
                            // max_point_c.z, min_point_c.z (use min)

                            if (point_c.z == 0)
                            {
                                cur_sub_map->ob[x][y][z] = 1;
                                cur_sub_map->obing[x][y][z] = 1;
                                /*if (cur_sub_map->dist2obj[x][y][z] == 0) cur_sub_map->dist2obj[x][y][z] = 10; //for dynamic obstacles
                                continue;*/
                            }

                            if (dz_depth2grid < 0.1 && dz_depth2grid > -0.1)
                            {
                                cur_sub_map->ob[x][y][z] = 1;
                                cur_sub_map->obing[x][y][z] = 1;
                                // Remove edge noise (ghost noise)
                                int step_size = 5;
                                if (((ux - 5 >= 0 && abs(visual_plane[ux-5][uy].z - visual_plane[ux][uy].z) < 0.10) + 
                                    (ux + 5 < 640 && abs(visual_plane[ux+5][uy].z - visual_plane[ux][uy].z) < 0.10) +
                                    (uy - 5 >= 0 && abs(visual_plane[ux][uy-5].z - visual_plane[ux][uy].z) < 0.10) +
                                    (uy + 5 < 480 && abs(visual_plane[ux][uy+5].z - visual_plane[ux][uy].z) < 0.10)) <= 1)
                                {
                                    continue;
                                }
                                cur_sub_map->dist2obj[x][y][z] = 0;
                            }
                            else if (dz_depth2grid < 0) 
                            {
                                cur_sub_map->obing[x][y][z] = 1;
                                cur_sub_map->ob[x][y][z] = 1;
                                if (cur_sub_map->dist2obj[x][y][z] == 0) cur_sub_map->dist2obj[x][y][z] = 10;
                            }

                            /*if (worldinSight(grid_base_in_world + point(0.05, 0.05, 0.05)) == 0) { // add for narrow up-down sight angle
                                cur_sub_map->obing[x][y][z] = 0;
                            }*/
                        }
                    }
                }
            }
        }
    }
}

// Erase gird in which adjacent grids are not occupied
// Input: sub_map0 -> sub_map
//        x0, y0, z0 -> grid
void Mapping::erasingNoiseGrids(sub_map* sub_map0, int x0, int y0, int z0)
{
    int occupied_adjacent_grid_num = -1;
    for (int x = x0 - 1; x <= x0 + 1; x ++){
        for (int y = y0 - 1; y <= y0 + 1; y ++){
            for (int z = z0 - 1; z <= z0 + 1; z ++){
                sub_map* cur_sub_map = sub_map0;
                int cur_x, cur_y, cur_z;
                if (x == -1) {if (cur_sub_map->X_prev() == NULL) continue; cur_sub_map = cur_sub_map->X_prev(); cur_x = 9;}
                else if (x == 10) {if (cur_sub_map->X_next() == NULL) continue; cur_sub_map = cur_sub_map->X_next(); cur_x = 0;}
                else {cur_x = x;}

                if (y == -1) {if (cur_sub_map->Y_prev() == NULL) continue; cur_sub_map = cur_sub_map->Y_prev(); cur_y = 9;}
                else if (y == 10) {if (cur_sub_map->Y_next() == NULL) continue; cur_sub_map = cur_sub_map->Y_next(); cur_y = 0;}
                else {cur_y = y;}

                if (z == -1) {if (cur_sub_map->Z_prev() == NULL) continue; cur_sub_map = cur_sub_map->Z_prev(); cur_z = 9;}
                else if (z == 10) {if (cur_sub_map->Z_next() == NULL) continue; cur_sub_map = cur_sub_map->Z_next(); cur_z = 0;}
                else {cur_z = z;}

                if (cur_sub_map->dist2obj[cur_x][cur_y][cur_z] == 0)
                {
                    occupied_adjacent_grid_num ++;
                }
            }
        }
    }

    if (occupied_adjacent_grid_num <= 1)
        sub_map0->dist2obj[x0][y0][z0] = 127;
}


// Change dist2obj of each grid
// Input: sub_map0 -> sub_map
//        x0, y0, z0 -> grid
// Action: change dist2obj of each grid adjacent to it
void Mapping::changeNeighbourGrids(sub_map* sub_map0, int x0, int y0, int z0)
{
    char dist_0 = sub_map0->dist2obj[x0][y0][z0];
    for (int x = x0 - 1; x <= x0 + 1; x ++){
        for (int y = y0 - 1; y <= y0 + 1; y ++){
            for (int z = z0 - 1; z <= z0 + 1; z ++){
                int neighbour_type = 0;
                if (abs(x - x0) == 1) neighbour_type+=2;
                if (abs(y - y0) == 1) neighbour_type+=2;
                if (abs(z - z0) == 1) neighbour_type+=1;

                char additional_dist;
                if (neighbour_type == 0) additional_dist = 0;
                else if (neighbour_type == 1) additional_dist = 5;
                else if (neighbour_type == 2) additional_dist = 10;
                else if (neighbour_type == 3) additional_dist = 11;
                else if (neighbour_type == 4) additional_dist = 14;
                else if (neighbour_type == 5) additional_dist = 15;
                else if (neighbour_type == 6) additional_dist = 17;

                sub_map* cur_sub_map = sub_map0;
                int cur_x, cur_y, cur_z;
                if (x == -1) {if (cur_sub_map->X_prev() == NULL) continue; cur_sub_map = cur_sub_map->X_prev(); cur_x = 9;}
                else if (x == 10) {if (cur_sub_map->X_next() == NULL) continue; cur_sub_map = cur_sub_map->X_next(); cur_x = 0;}
                else {cur_x = x;}

                if (y == -1) {if (cur_sub_map->Y_prev() == NULL) continue; cur_sub_map = cur_sub_map->Y_prev(); cur_y = 9;}
                else if (y == 10) {if (cur_sub_map->Y_next() == NULL) continue; cur_sub_map = cur_sub_map->Y_next(); cur_y = 0;}
                else {cur_y = y;}

                if (z == -1) {if (cur_sub_map->Z_prev() == NULL) continue; cur_sub_map = cur_sub_map->Z_prev(); cur_z = 9;}
                else if (z == 10) {if (cur_sub_map->Z_next() == NULL) continue; cur_sub_map = cur_sub_map->Z_next(); cur_z = 0;}
                else {cur_z = z;}

                if (cur_sub_map->dist2obj[cur_x][cur_y][cur_z] > dist_0 + additional_dist && dist_0 + additional_dist <= 70)
                {
                    cur_sub_map->dist2obj[cur_x][cur_y][cur_z] = dist_0 + additional_dist;
                }
            }
        }
    }
}

// Update obj2dist of all grids
void Mapping::creatDistArray()
{
    for (int rounds = 0; rounds < 7; rounds++){
        for (int X = 0; X < 10; X++){
            for (int Y = 0; Y < 10; Y++){
                for (int Z = 0; Z < 10; Z++){
                    sub_map* cur_sub_map = getSubMap(X, Y, Z);
                    if (cur_sub_map->OCCPUPAED == 0) //delete this in simulation
                        continue;
                    for (int x = 0; x < 10; x++){
                        for (int y = 0; y < 10; y++){
                            for (int z = 0; z < 10; z++){
                                // REMOVE NOISE GRIDS
                                if (rounds == 0 && cur_sub_map->dist2obj[x][y][z] == 0)
                                    erasingNoiseGrids(cur_sub_map, x, y, z);
                                else if (rounds > 0 && cur_sub_map->dist2obj[x][y][z] < 100)
                                    changeNeighbourGrids(cur_sub_map, x, y, z);
                                
                                /*if (rounds > 0 && cur_sub_map->dist2obj[x][y][z] < 100)
                                    changeNeighbourGrids(cur_sub_map, x, y, z);*/
                            }
                        }
                    }
                }
            }
        }
    }
}

// Write the map to files
void Mapping::writeMap()
{
    static int times = 0;
    string str = to_string(times);
    str = "./show/env_files/" + str + ".dat";
    ofstream outfile(str.c_str(), ios::out | ios::binary);
    
    //outfile << T_wi[0] << " " << T_wi[1] << " " << center_point.x << " " << center_point.y << endl;
    Quaterniond Q = Quaterniond(R_wi);
    double data[10] = {T_wi[0], T_wi[1], T_wi[2], base_coordinate.x, base_coordinate.y, base_coordinate.z, 
                        Q.x(), Q.y(), Q.z(), Q.w()};
    char map_dist2obj[100][100][100];
    char map_ob[100][100][100];
    char map_obing[100][100][100];
    sub_map* cur_sub_map = base_sub_maps;
    for (int X = 0; X < 10; X++){
        for (int Y = 0; Y < 10; Y++){
            for (int Z = 0; Z < 10; Z++){
                cur_sub_map = getSubMap(X, Y, Z);
                for (int x = 0; x < 10; x++){
                    for (int y = 0; y < 10; y++){
                        for (int z = 0; z < 10; z++){
                            map_dist2obj[X*10 + x][Y*10 + y][Z*10 + z] = cur_sub_map->dist2obj[x][y][z];
                            map_ob[X*10 + x][Y*10 + y][Z*10 + z] = cur_sub_map->ob[x][y][z];
                            map_obing[X*10 + x][Y*10 + y][Z*10 + z] = cur_sub_map->obing[x][y][z];
                        }
                    }
                }
            }
        }
    }

    outfile.write((char*)&data, sizeof(data));
    outfile.write((char*)&map_dist2obj, sizeof(map_dist2obj));
    outfile.write((char*)&map_ob, sizeof(map_ob));
    outfile.write((char*)&map_obing, sizeof(map_obing));
    times++;
}

// Evalution Codes
// Create a cube obstacle
// Input: p -> the point in the world coordinate system
//        dx, dy, dz: size of the cube
//        state -> data_type: 0, dist2obj; 1, ob && obing;

void Mapping::createObstacle(point p, double dx, double dy, double dz, bool state = 0) //state: 0, obstacle; 1. observe; 
{
    int x = int(p.x - int(p.x) / 0.1);
    int y = int(p.y - int(p.y) / 0.1);
    int z = int(p.z - int(p.z) / 0.1);

    for (int X = int(p.x); X <=int(p.x) + int(dx); X++){
        for (int Y = int(p.y); Y <=int(p.y) + int(dy); Y++){
            for (int Z = int(p.z); Z <=int(p.z) + int(dz); Z++){
                sub_map* cur_sub_map = getSubMap(X, Y, Z);
                //cout << X << " " << Y << " " << Z << endl;
                for (int i = 0; i < 10; i++){
                    for (int j = 0; j < 10; j++){
                        for (int k = 0; k < 10; k++){
                            double x = double(i)*0.1 + X;
                            double y = double(j)*0.1 + Y;
                            double z = double(k)*0.1 + Z;
                            if (x > p.x && x < p.x + dx && y > p.y && y < p.y + dy && z > p.z && z < p.z + dz)
                            {
                                cur_sub_map->OCCPUPAED = 1;

                                if (state == 0)
                                {
                                    cur_sub_map->dist2obj[i][j][k] = 0;
                                }
                                else if (state == 1)
                                {
                                    cur_sub_map->ob[i][j][k] = 1;
                                    cur_sub_map->obing[i][j][k] = 1;
                                }  
                            }
                        }
                    }
                }
            }
        }
    }
}

void Mapping::mapping_test()
{
    /*createObstacle(point(3.5,6.8,3.5), 3, 0.2, 3, 0);
    createObstacle(point(3.5,6.0,3.5), 3, 0.2, 3, 0);

    createObstacle(point(3.5,5.0,3.5), 3, 1, 0.2, 0);
    createObstacle(point(3.5,5.0,6.4), 3, 1, 0.2, 0);

    createObstacle(point(3.5,5.0,3.5), 0.2, 1, 3, 0);
    createObstacle(point(6.5,5.0,3.5), 0.2, 1, 3, 0);

    createObstacle(point(3,3,3), 4, 4, 4, 1);*/

    /*createObstacle(point(5,6.8,3.5), 1.5, 0.2, 3, 0);
    createObstacle(point(3.5,6.0,3.5), 1.5, 0.2, 3, 0);

    createObstacle(point(5,6.0,3.5), 0.2, 0.8, 1, 0);
    createObstacle(point(5,6.0,5.5), 0.2, 0.8, 1, 0);*/

    //createObstacle(point(5,6.0,3.5), 0.2, 0.8, 3, 0);
    createObstacle(point(5,6.8,5), 0.2, 1.4, 2, 0); //real

    //createObstacle(point(3,3,3), 4, 4, 4, 1);
    

    /*createObstacle(point(3.5,6.0,3.5), 3, 0.2, 3, 0);
    createObstacle(point(3,3,3), 4, 4, 4, 1);
    */

    creatDistArray();
}