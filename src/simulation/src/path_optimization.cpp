#include "path_optimization.h"

using namespace std;
using namespace ceres;

class F {
public: 

    F()
    {}
    
    template <typename T> bool operator()(const T* const p0, const T* const p1, const T* const p2, T* residual) const {

        T V0[3], V1[3];
        V0[0] = p1[0] - p0[0];
        V0[1] = p1[1] - p0[1];
        V0[2] = p1[2] - p0[2];

        V1[0] = p2[0] - p1[0];
        V1[1] = p2[1] - p1[1];
        V1[2] = p2[2] - p1[2];
        
        residual[0] = ceres::abs(pow(V1[0] - V0[0], 2) + pow(V1[1] - V0[1], 2) + pow(V1[2] - V0[2], 2) + T(1e-9));
        residual[1] = T(0.0);

        return true;
    }
};

void PathOptimization::vector2array() //the startNode in path planning should be the end node of the last point of the first b-spline 
{
    path_points_array_size = path_points.size();
    for (int i = 0; i < path_points_array_size; i++)
    {
        path_points_array[i][0] = path_points[i].x;
        path_points_array[i][1] = path_points[i].y;
        path_points_array[i][2] = path_points[i].z;
    }
}

void PathOptimization::array2vector() //Should be modified
{
    vector<point>().swap(opt_path_points);
    for (int i = 0; i < path_points_array_size; i++)
    {
        opt_path_points.push_back(point(path_points_array[i][0], path_points_array[i][1], path_points_array[i][2]));
    }   

}

std::vector<point> PathOptimization::interpolateSegment(point start, point end, double targetDistance = 0.31) {
    std::vector<point> newPoints;
    double totalDistance = start - end;
    
    if (totalDistance <= targetDistance) {
        newPoints.push_back(end);
        return newPoints;
    }
    
    int numPointsToInsert = static_cast<int>(totalDistance / targetDistance);
    
    double actualDistance = totalDistance / (numPointsToInsert + 1);
    
    for (int i = 1; i <= numPointsToInsert; ++i) {
        double ratio = i * actualDistance / totalDistance;
        point newPoint;
        newPoint.x = start.x + ratio * (end.x - start.x);
        newPoint.y = start.y + ratio * (end.y - start.y);
        newPoint.z = start.z + ratio * (end.z - start.z);
        newPoints.push_back(newPoint);
    }
    
    newPoints.push_back(end);
    
    return newPoints;
}

std::vector<point> PathOptimization::interpolatePath(std::vector<point> originalPath, double targetDistance = 0.31) {
    if (originalPath.empty()) return {};
    
    std::vector<point> newPath;
    newPath.push_back(originalPath[0]);
    
    for (size_t i = 1; i < originalPath.size(); ++i) {
        const point& current = originalPath[i];
        const point& last = newPath.back();

        if (current - last < 0.30)
            continue;
        
        auto interpolatedPoints = interpolateSegment(last, current, targetDistance);
        
        newPath.insert(newPath.end(), interpolatedPoints.begin(), interpolatedPoints.end());
    }
    
    return newPath;
}

void PathOptimization::optimization()
{
    vector<point> original_path_points = path_points;
    path_points = interpolatePath(path_points);

    vector2array();

    Problem problem;
    for (int i = 1; i < path_points_array_size-1; i++)
    {
            problem.AddResidualBlock(
            new AutoDiffCostFunction<F, 2, 3, 3, 3>(
                new F()),
            NULL,//new CauchyLoss(0.5),
            path_points_array[i-1], path_points_array[i], path_points_array[i+1]);
        
    }

    problem.SetParameterBlockConstant(path_points_array[0]);
    //problem.SetParameterBlockConstant(path_points_array[1]);
    //problem.SetParameterBlockConstant(path_points_array[path_points_array_size-2]);
    problem.SetParameterBlockConstant(path_points_array[path_points_array_size-1]);

    Solver::Options options;
    options.max_num_iterations = 30;
    options.linear_solver_type = ceres::DENSE_QR;
    options.minimizer_progress_to_stdout = true;
    options.initial_trust_region_radius = 0.005;
    options.max_trust_region_radius = 0.05;
    options.trust_region_strategy_type = DOGLEG;
    //options.dogleg_type = SUBSPACE_DOGLEG;
    //options.minimizer_type = LINE_SEARCH;
    Solver::Summary summary;
    ceres::Solve ( options, &problem, &summary );
    std::cout << summary.BriefReport() << "\n";

    array2vector();

    path_points = original_path_points;
}