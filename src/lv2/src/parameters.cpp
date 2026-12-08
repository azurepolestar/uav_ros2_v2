#include <vector>
#include "parameters.h"
#include <random>
using namespace std;
using namespace Eigen;

#define pi 3.1415926

int SHOW;
double EXP_VEL;
double MAX_ACCELERATE;
double MAX_ANGLE_VEL;
double SIGHT_RANGE;
double UAV_Z_MAX;
double UAV_Z_MIN;
double MAP_Z_MAX;
double MAP_Z_MIN;

double stamp;

Matrix3d R_wi;
Vector3d T_wi;

vector<point> target_point_seq;

vector<Vector3d> landmarks;
vector<point> path_points;
vector<double> azimuths;
vector<double> knots;
vector<point> opt_path_points;

point visual_plane[640][480];

Matrix3d R_id;
Vector3d T_id;

point uav_position(999, 999, 999);
Vector3d uav_euler_angle(0, 0, 0);

std::mutex lock_fp;

double angleDifference(double from, double to) {
    double diff = std::fmod(to - from, 2 * M_PI);
    if (diff > M_PI) return diff - 2 * M_PI;
    if (diff < -M_PI) return diff + 2 * M_PI;
    return diff;
}

void readParameters(std::string config_file)
{
    R_id << 0, 0, 1,
            -1, 0, 0,
            0, -1, 0;
    T_id << 0.136, 0, -0.02;

    FILE *fh = fopen(config_file.c_str(),"r");
    if(fh == NULL){
        cout << "Cannot find the file" << endl;;
        return;          
    }
    fclose(fh);
    cv::FileStorage fsSettings(config_file, 0);
    if(!fsSettings.isOpened())
    {
        std::cerr << "ERROR: Wrong path to settings" << std::endl;
    }

    SHOW = fsSettings["show"];
    EXP_VEL = fsSettings["exp_vel"];
    MAX_ACCELERATE = fsSettings["max_accelerate"];
    MAX_ANGLE_VEL = double(fsSettings["max_angle_vel"]) / 180.0 * pi;
    SIGHT_RANGE = fsSettings["sight_range"];
    UAV_Z_MAX = fsSettings["uav_z_max"];
    UAV_Z_MIN = fsSettings["uav_z_min"];
    MAP_Z_MAX = fsSettings["map_z_max"];
    MAP_Z_MIN = fsSettings["map_z_min"];

    cv::FileNode pointsNode = fsSettings["points"];
    
    for (const auto& pointNode : pointsNode) {
        double x = (double)pointNode[0];
        double y = (double)pointNode[1];
        double z = (double)pointNode[2];
        target_point_seq.emplace_back(x, y, z); // 将点添加到 vector 中
    }

    fsSettings.release(); 
    cout << "*****************************************" << endl;
    cout << "LV2 load parameters complete" << endl;
    cout << "SHOW: " << SHOW << endl;
    cout << "EXP_VEL: " << EXP_VEL << endl;
    cout << "MAX_ACCELERATE: " << MAX_ACCELERATE << endl;
    cout << "MAX_ANGLE_VEL: " << MAX_ANGLE_VEL << endl;
    cout << "SIGHT_RANGE: " << SIGHT_RANGE << endl;
    cout << "UAV_Z_MAX: " << UAV_Z_MAX << endl;
    cout << "UAV_Z_MIN: " << UAV_Z_MIN << endl;
    cout << "TARGETS:" << endl;
    for (auto& p : target_point_seq)
        p.print();
    cout << "*****************************************" << endl;
}

