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

class SpaceMapping {
public:
    Mapping &grid_map;
    AStar space_map;

    vector<point> end_points;

    point local_start;
    point local_goal; // set as global goal after changing waypoints
    point prev_global_goal;
    vector<point> prev_remain_path;

    vector<point> global_path;

    vector<pair<point, point>> blocked_edges;

    void initSpaceMap();

    void updateLocalMap();

    void updateSpaceMap(vector<pair<point, point>>, vector<pair<point, point>>);

    void findSpacePath(point start_point, point goal_point);
    
    void findLocalGoal();

    vector<vector<point>> write();

    SpaceMapping(Mapping &_grid_map) : grid_map(_grid_map) {space_map.grid_map = &grid_map;}
};