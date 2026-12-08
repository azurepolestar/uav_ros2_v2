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

class grid
{
public:
    sub_map* sub_map_ptr;
    point center;
    int x, y, z;
    int dist2obj;
    bool is_unobing_grid;
    grid(sub_map* _sub_map_ptr, int _x = 0, int _y = 0, int _z = 0, bool _is_unobing_grid = 0) : 
            sub_map_ptr(_sub_map_ptr), x(_x), y(_y), z(_z), is_unobing_grid(_is_unobing_grid)
    {
        dist2obj = sub_map_ptr->dist2obj[x][y][z];
        center.x = sub_map_ptr->based_point.x + double(x) * 0.1 + 0.05;
        center.y = sub_map_ptr->based_point.y + double(y) * 0.1 + 0.05;
        center.z = sub_map_ptr->based_point.z + double(z) * 0.1 + 0.05;
    }
};

class Mapping {
public:
    Matrix3d R_wi_inv;
    Matrix3d R_id_inv;

    sub_map* base_sub_maps;
    point base_coordinate;

    vector<grid> current_dist2objs;
    vector<grid> next_dist2objs;
    vector<grid> sampled_grids;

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
    int pointinSight(point p);
    int gridinSight(point base, double size);
    void updateMapFromNewObservation();

    void createObstacle(point, double, double, double, bool);
    void creatDistArray();
    void erasingNoiseGrids(sub_map*, int, int, int);
    void changeNeighbourGrids(sub_map*, int, int, int);
    void writeMap();
};