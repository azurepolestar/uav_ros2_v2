#include <iostream>
#include <random>
#include <ceres/ceres.h>
#include "parameters.h"
#include "mapping.h"

class TrajectoryPlanning
{
public:
    double path_points_array[100][3];
    int path_points_array_size;

    vector<point> local_opt_path_points;
    vector<double> local_azimuths;

    void vector2array();
    void array2vector();

    void optimization();

    static int replanningCheck(double current_time, int test_flag);
    void bezierGeneration(int replanning_flag);

    void anglesGeneration(int replanning_flag);

    vector<vector<point>> write();
};