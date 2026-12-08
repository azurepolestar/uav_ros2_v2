#pragma once

#include <iostream>
#include <random>
#include <queue>
#include <cmath>
#include <limits>
#include <algorithm>
#include "parameters.h"
#include "mapping.h"
#include "a_star.h"

class EdgeMapping {
public:
    Mapping &grid_map;
    AStar edge_map;

    vector<point> end_points;

    random_device rd;
    mt19937 gen{rd()};
    uniform_real_distribution<float> rd_result;

    vector<point> sample_points;
    vector<point> insight_space_points;
    vector<point> local_path;

    vector<pair<point, point>> connect_pairs;
    vector<pair<point, point>> disconnect_pairs;

    bool collisionTest(point p1, point p2, int);

    double uniformSample(double min, double max);

    void initEdgeMap(point base);

    void samplePoints(vector<grid>);

    void spaceCheck();
    
    void updateEdgeMap();

    vector<vector<point>> write();

    point findLocalGoal(vector<point> global_path);

    void findLocalPath(point start_point, point goal_point);

    EdgeMapping(Mapping &_grid_map) : grid_map(_grid_map) {edge_map.grid_map = &grid_map;}
};