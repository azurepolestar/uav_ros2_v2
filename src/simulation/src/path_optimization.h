#include <iostream>
#include <random>
#include <ceres/ceres.h>
#include "../../lv2/src/parameters.h"
#include "../../lv2/src/mapping.h"
#include "../../lv2/src/file_IO.h"

class PathOptimization {
public:
    void vector2array();
    void array2vector();
    std::vector<point> interpolateSegment(point start, point end, double targetDistance);
    std::vector<point> interpolatePath(std::vector<point> originalPath, double targetDistance);
    void optimization();

    double path_points_array[100][3];
    int path_points_array_size;
};