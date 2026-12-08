#pragma once

#include <iostream>
#include <vector>
#include <queue>
#include <cmath>
#include <limits>
#include <utility>
#include <algorithm>
#include <chrono>

#include "parameters.h"
#include "mapping.h"

class node {
public:
    point p;
    std::vector<std::pair<point, double>> edges;
    node(point _p) : p(_p) {}
};

class AStar {
public:
    std::unordered_map<point, shared_ptr<node>> graph;
    std::vector<shared_ptr<node>> nodeList;

    Mapping *grid_map;

    void addNode(const point& p);

    void removeNode(const point& p);

    void removeNodeLinkages(const point& p);

    void addEdge(const point& from, const point& to, double cost); 

    void addSpaceEdge(const point& from, const point& to, double cost);

    void removeEdge(const point& from, const point& to);

    void addNodewithLinkages(const point& p);

    double collisionTest(point p1, point p2, double safe_dist);

    double collisionTestSM(point p1, point p2, double safe_dist);

    std::vector<point> findShortestPath(const point& start, const point& goal);

    std::vector<point> findShortestPathSM(const point& start, const point& goal);

    std::vector<point> findShortestSecondaryPath(const point& start, const point& goal, const point& local_goal);

    bool connectionCheck(const point& start, const point& end, int n);
};