#include <iostream>
#include <random>
#include "parameters.h"
#include "mapping.h"

class PathPlanning
{
public:
    vector<point> initial_path_points;

    Mapping &grid_map;

    point startPoint;
    point startNextPoint;
    point goalPoint;
    point goalNextPoint;

    double collisionTest(point, point, double);

    vector<point> interpolateSegment(point start, point end, double targetDistance);

    vector<point> interpolatePath(vector<point> originalPath, double targetDistance);

    point getBestPosition(point p0, point p1, point p2);

    void refinePath(vector<point>);

    void planning(vector<point>);

    vector<vector<point>> write();

    PathPlanning(Mapping &_grid_map) : grid_map(_grid_map) {}
};