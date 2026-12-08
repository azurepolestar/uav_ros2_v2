#include "trajectory_planning.h"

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

int TrajectoryPlanning::replanningCheck(double current_time, int test_flag = 0)
{
    int replanning_flag;
    point ptwi = uav_position;

    if (test_flag == 1 ||
        opt_path_points.size() == 0 || 
        min({ptwi - opt_path_points[1], ptwi - opt_path_points[2]}) > 0.5)
    {
        cout << "11" << endl;
        replanning_flag = 1;
        vector<double>().swap(knots);
        vector<point>().swap(opt_path_points);
        vector<double>().swap(azimuths);
        opt_path_points.push_back(ptwi);
        opt_path_points.push_back(ptwi);
        azimuths.push_back(uav_euler_angle[2]);
        azimuths.push_back(uav_euler_angle[2]);
        knots.push_back(current_time);
        knots.push_back(current_time);
        knots.push_back(current_time);
        knots.push_back(current_time);
        knots.push_back(knots.back() + std::sqrt(2 * 0.3 / MAX_ACCELERATE));
        knots.push_back(knots.back() + std::sqrt(2 * 0.3 / MAX_ACCELERATE));
    }
    else
    {
        cout << "21" << endl;
        replanning_flag = 0;
        int remove_index;
        for (int i = 0; i < knots.size(); i++)
        {
            if (knots[i] > current_time)
            {
                remove_index = i - 4;
                cout << "REMOVE_INDEX: " << remove_index << endl;
                cout << "CURRENT_TIME: " << current_time << endl;
                break;
            }
        }
        cout << "22" << endl; //bug here follow (MAY OVER SPEED)

        opt_path_points.erase(opt_path_points.begin(), opt_path_points.begin() + remove_index);
        azimuths.erase(azimuths.begin(), azimuths.begin() + remove_index);
        knots.erase(knots.begin(), knots.begin() + remove_index);

        opt_path_points.erase(opt_path_points.begin() + 4, opt_path_points.end());
        azimuths.erase(azimuths.begin() + 4, azimuths.end());
        knots.erase(knots.begin() + 6, knots.end());
    }
    cout << "3" << endl;

    /*cout << "---------------------------" << endl;
    cout << "knots: ";
    for (int i = 0; i < knots.size(); i++)
    {
        cout << std::fixed << knots[i] << " ";
    }
    cout << endl;
    for (int i = 0; i < opt_path_points.size(); i++)
    {
        opt_path_points[i].print();
    }
    cout << "---------------------------" << endl;*/
    cout << "REPLAN_FLAG: " << replanning_flag << endl;

    return replanning_flag;
}

double calculateFinalVelocity(double v0, double l, double a) {
    double t_max = (std::sqrt(v0 * v0 + 2 * a * l) - v0) / a;
    double v1_max = v0 + a * t_max;

    return v1_max;
}

void TrajectoryPlanning::bezierGeneration(int replanning_flag)
{
    vector<double> exp_vs;
    vector<double> exp_ls;
    vector<double> exp_cs; ///////////////////////

    int start_index = replanning_flag == 1 ? 0 : 2;
    for (int i = start_index; i < local_opt_path_points.size(); i++)
    {
        opt_path_points.push_back(local_opt_path_points[i]);
    }
    for (int i = start_index; i < local_azimuths.size(); i++)
    {
        azimuths.push_back(local_azimuths[i]);
    }

    double offset = 0.0;
    double previous = azimuths[0];
    for (size_t i = 1; i < azimuths.size(); i++) {
        double diff = azimuths[i] - previous;
        if (diff > pi) {
            offset -= 2.0 * pi;
        } else if (diff < -pi) {
            offset += 2.0 * pi;
        }
        azimuths[i] += offset;
        previous = azimuths[i] - offset;
    }

    if (replanning_flag == 0)
    {
        for (int i = 4; i < opt_path_points.size()-2; i++)
        {
            double l1 = opt_path_points[i-1] - opt_path_points[i];
            double l2 = opt_path_points[i] - opt_path_points[i+1];
            double d_angle = std::abs(pi - opt_path_points[i].angle(opt_path_points[i-1], opt_path_points[i+1]));
            double curvature = d_angle /*/ (l1 + l2) * 2.0*/;
            double length = (l1 + l2) / 2.0;
            exp_vs.push_back(min(length / (curvature / (MAX_ANGLE_VEL)), EXP_VEL));
            exp_ls.push_back(length);
            exp_cs.push_back(curvature); ///////////////////
        }

        exp_vs.insert(exp_vs.begin(), (opt_path_points[3] - opt_path_points[2])/(knots[5] - knots[4]));
        exp_ls.insert(exp_ls.begin(), opt_path_points[3] - opt_path_points[2]);
        exp_vs.push_back(0.0);
        exp_ls.push_back(0.3);
        exp_cs.insert(exp_cs.begin(), 0);///////////
        exp_cs.insert(exp_cs.end(), 0);////////////////

        for (int round = 0; round < int(EXP_VEL / MAX_ACCELERATE /0.3) + 1; round++)
        {
            for (int i = 1; i < exp_vs.size()-1; i++)
            {
                exp_vs[i] = min({exp_vs[i], calculateFinalVelocity(exp_vs[i-1], exp_ls[i-1], MAX_ACCELERATE),
                                             calculateFinalVelocity(exp_vs[i+1], exp_ls[i+1], MAX_ACCELERATE)});
                if (round == int(EXP_VEL / MAX_ACCELERATE /0.3))
                {
                    knots.push_back(knots.back() + exp_ls[i] / exp_vs[i]);
                }
            }
        }
        knots.push_back(knots.back() + exp_ls.back() / (exp_ls[exp_ls.size()-2] * 0.5 + 1e-9));
        knots.push_back(knots.back());
        knots.push_back(knots.back());
        knots.push_back(knots.back());
    }

    else
    {
        for (int i = 4; i < opt_path_points.size()-2; i++)
        {
            double l1 = opt_path_points[i-1] - opt_path_points[i];
            double l2 = opt_path_points[i] - opt_path_points[i+1];
            double d_angle = std::abs(pi - opt_path_points[i].angle(opt_path_points[i-1], opt_path_points[i+1]));
            double curvature = d_angle /*/ (l1 + l2 + 1e-9) * 2.0*/;
            double length = (l1 + l2) / 2.0;
            exp_vs.push_back(min(length / (curvature / (MAX_ANGLE_VEL) + 1e-9), EXP_VEL));
            exp_ls.push_back(length);
            exp_cs.push_back(curvature); ///////////////////
        }
        exp_vs.insert(exp_vs.begin(), 0.0);
        exp_ls.insert(exp_ls.begin(), 0.3);
        exp_vs.push_back(0.0);
        exp_ls.push_back(0.3);
        exp_cs.insert(exp_cs.begin(), 0);///////////
        exp_cs.insert(exp_cs.end(), 0);/////////////

        for (int round = 0; round < int(EXP_VEL / MAX_ACCELERATE /0.2) + 1; round++)
        {
            for (int i = 1; i < exp_vs.size()-1; i++)
            {
                exp_vs[i] = min({exp_vs[i], calculateFinalVelocity(exp_vs[i-1], exp_ls[i-1], MAX_ACCELERATE),
                                             calculateFinalVelocity(exp_vs[i+1], exp_ls[i+1], MAX_ACCELERATE)});
                if (round == int(EXP_VEL / MAX_ACCELERATE /0.2))
                {
                    knots.push_back(knots.back() + exp_ls[i] / exp_vs[i]);
                }
            }
        }
        knots.push_back(knots.back() + exp_ls.back() / (exp_ls[exp_ls.size()-2] * 0.5 + 1e-9));
        knots.push_back(knots.back());
        knots.push_back(knots.back());
        knots.push_back(knots.back());
    }

    cout << "---------------------------" << endl;
    cout << "knots: ";
    for (int i = 0; i < knots.size(); i++)
    {
        cout << std::fixed << knots[i] << " " << endl;
    }
    cout << endl;
    for (int i = 0; i < opt_path_points.size(); i++)
    {
        cout << azimuths[i] << " ";
        opt_path_points[i].print();
    }
    cout << "---------------------------" << endl;
    cout << "Control points: " << opt_path_points.size() << " " << "Knots: " << knots.size() << endl;
    cout << "---------------------------" << endl;
    for (int i = 0; i < exp_vs.size(); i++)
    {
        cout<< "v: " << exp_vs[i] << " c: " << exp_cs[i] << endl;
    }
    cout << "---------------------------" << endl;
}

void TrajectoryPlanning::vector2array() //the startNode in path planning should be the end node of the last point of the first b-spline 
{
    path_points_array_size = path_points.size();
    for (int i = 0; i < path_points_array_size; i++)
    {
        path_points_array[i][0] = path_points[i].x;
        path_points_array[i][1] = path_points[i].y;
        path_points_array[i][2] = path_points[i].z;
    }
}

void TrajectoryPlanning::array2vector() //Should be modified
{
    vector<point>().swap(local_opt_path_points);
    for (int i = 0; i < path_points_array_size; i++)
    {
        local_opt_path_points.push_back(point(path_points_array[i][0], path_points_array[i][1], path_points_array[i][2]));
    }   

}

void TrajectoryPlanning::optimization()
{
    chrono::steady_clock::time_point t0 = chrono::steady_clock::now();
    vector2array();
    chrono::steady_clock::time_point t1 = chrono::steady_clock::now();
    chrono::duration<double> v2a_time_used = chrono::duration_cast<chrono::duration<double>>( t1-t0 );
    cout << "V2A = "<<v2a_time_used.count()<<" seconds. "<<endl;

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
    problem.SetParameterBlockConstant(path_points_array[1]);
    problem.SetParameterBlockConstant(path_points_array[path_points_array_size-2]);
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
    /*for (int i = 0; i < 10; i++)
    {
        adjustLength();
        ceres::Solve ( options, &problem, &summary );
    }*/
    ceres::Solve ( options, &problem, &summary );
    std::cout << summary.BriefReport() << "\n";

    chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
    chrono::duration<double> opt_time_used = chrono::duration_cast<chrono::duration<double>>( t2-t1 );
    cout << "OPT = "<<opt_time_used.count()<<" seconds. "<<endl;

    array2vector();

    chrono::steady_clock::time_point t3 = chrono::steady_clock::now();
    chrono::duration<double> a2v_time_used = chrono::duration_cast<chrono::duration<double>>( t3-t2 );
    cout << "A2V = "<<a2v_time_used.count()<<" seconds. "<<endl;
}

double calculateAzimuth(point start, point end)
{
    return atan2(end.y - start.y, end.x - start.x);
}

double azimuthDiff(double a, double b) {
    double diff = fmod(fmod(b, 2*M_PI) + 2*M_PI, 2*M_PI) - fmod(fmod(a, 2*M_PI) + 2*M_PI, 2*M_PI);
    return diff - (diff > M_PI ? 2*M_PI : 0) + (diff < -M_PI ? 2*M_PI : 0);
}

void TrajectoryPlanning::anglesGeneration(int replanning_flag)
{
    local_azimuths.clear();
    vector<double> azimuth_array;
    double prev_angle = azimuths.back();
    for (int i = 0; i < local_opt_path_points.size()-1; i++) {

        if (std::abs(local_opt_path_points[i+1].z - local_opt_path_points[i].z) > 
            std::sqrt(std::pow(local_opt_path_points[i+1].x, 2) - std::pow(local_opt_path_points[i].x, 2) 
                    + std::pow(local_opt_path_points[i+1].y, 2) - std::pow(local_opt_path_points[i].y, 2))) {
            local_azimuths.push_back(prev_angle);
            continue;
        }

        point p_cur = local_opt_path_points[i];
        double azimuth_cur = calculateAzimuth(local_opt_path_points[i], local_opt_path_points[i+1]);
        double left_azimuth_diff = 0, right_azimuth_diff = 0;

        for (int j = i+1; j < local_opt_path_points.size() && local_opt_path_points[j] - local_opt_path_points[i] < 2.0; j++) {
            double az = calculateAzimuth(local_opt_path_points[i], local_opt_path_points[j]);
            double az_diff = azimuthDiff(azimuth_cur, az);
            if (az_diff > left_azimuth_diff) left_azimuth_diff = az_diff;
            if (az_diff < right_azimuth_diff) right_azimuth_diff = az_diff;
        }

        local_azimuths.push_back(azimuth_cur + left_azimuth_diff + right_azimuth_diff);
        cout << azimuth_cur << " ** " << left_azimuth_diff << " ** " << right_azimuth_diff << endl;
    }
    local_azimuths.push_back(local_azimuths.back());
    prev_angle = local_azimuths.back();
}


vector<vector<point>> TrajectoryPlanning::write()
{
    vector<vector<point>> output_data;

    output_data.push_back(opt_path_points);

    return output_data;
}