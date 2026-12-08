#pragma once

#include <vector>
#include <math.h>
#include <unistd.h>
#include <iostream>
#include <sstream>
#include <fstream>
#include <mutex>
#include <eigen3/Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <opencv2/highgui/highgui_c.h>
#include <opencv2/core/eigen.hpp>
#include "cv_bridge/cv_bridge.hpp"
#include <chrono>
#include <string>
#include <memory>

#include <unordered_map>
#include <unordered_set>

#define pi 3.1415926

using namespace std;
using namespace Eigen;

extern int SHOW;
extern double EXP_VEL;
extern double MAX_ACCELERATE;
extern double MAX_ANGLE_VEL;
extern double SIGHT_RANGE;
extern double UAV_Z_MAX;
extern double UAV_Z_MIN;
extern double MAP_Z_MAX;
extern double MAP_Z_MIN;

extern double stamp;

extern Matrix3d R_wi;
extern Vector3d T_wi;

extern vector<Vector3d> landmarks;

extern Matrix3d R_id;
extern Vector3d T_id;

extern std::mutex lock_fp;

class TimeConsumption {
private:
    string tag;
    chrono::steady_clock::time_point start_time;
    ostream& output_stream;
    
public:
    TimeConsumption(const string& t = "", ostream& os = cout) 
        : tag(t), output_stream(os) {
        start_time = chrono::steady_clock::now();
    }
    
    ~TimeConsumption() {
        auto end_time = chrono::steady_clock::now();
        auto duration = chrono::duration_cast<chrono::duration<double>>(
            end_time - start_time).count();
            
        if(!tag.empty()) {
            output_stream << "[" << tag << "] ";
        }
        output_stream << "Time: " << duration << " s" << endl;
    }
};

class point
{
    public:
    double x, y, z;
    double *vec[3];

    bool operator==(const point& other) const {
        return x == other.x && y == other.y && z == other.z;
    }

    bool operator!=(const point& other) const {
        return !(*this == other);
    }

    bool operator<(const point& other) const {
        if (x != other.x) return x < other.x;
        if (y != other.y) return y < other.y;
        return z < other.z;
    }

    point operator-() const {
        return point(-x, -y, -z);
    }

    double distTo(const point& other) const {
        return std::hypot(x - other.x, y - other.y, z - other.z);
    }

    double operator-(const point &b) const {
        double dx = this->x - b.x;
        double dy = this->y - b.y;
        double dz = this->z - b.z;
        return sqrt(dx*dx + dy*dy + dz*dz);
    }

    point operator+(const point &b) const {
        double new_x = this->x + b.x;
        double new_y = this->y + b.y;
        double new_z = this->z + b.z;
        return point(new_x, new_y, new_z);
    }

    point operator*(double scalar) const {
        return {x * scalar, y * scalar, z * scalar};
    }

    point(double _x = 0, double _y = 0, double _z = 0) : x(_x), y(_y), z(_z)
    {
        vec[0] = &x;
        vec[1] = &y;
        vec[2] = &z;
    }
    //usage example: *a.vec[0] += 1; <-> a.x += 1;

    point(double P[3])
    {
        x = P[0]; 
        y = P[1]; 
        z = P[2]; 
    }

    void print()
    {
        cout << "(" << x << ", " << y << ", " << z << ")" << endl;
    }

    Vector3d toVector3d()
    {
        Vector3d vp;
        vp << x, y, z;
        return vp;
    }

    double dot(const point other) const {
        return x * other.x + y * other.y + z * other.z;
    }

    double magnitude() const {
        return sqrt(x * x + y * y + z * z);
    }

    point normalize() const {
        double len = magnitude();
        if (len == 0) return {0, 0, 0}; // 防止除以零
        return {x / len, y / len, z / len};
    }

    double angle(const point& B, const point& C) const {
        point AB = B + (-(*this));
        point AC = C + (-(*this));
        
        return acos(AB.dot(AC) / (AB.magnitude() * AC.magnitude() + 1e-9));
    }

    point toSpacePoint() const {
        return {round(x*2.0)*0.5, round(y*2.0)*0.5, round(z*2.0)*0.5};
    }
};

// Hash function for point
namespace std {
    template <>
    struct hash<point> {
        std::size_t operator()(const point& p) const {
            return ((std::hash<double>()(p.x) ^ (std::hash<double>()(p.y) << 1)) >> 1) ^ (std::hash<double>()(p.z) << 1);
        }
    };
}

extern point uav_position;
extern Vector3d uav_euler_angle;

extern vector<point> target_point_seq;

extern vector<point> path_points;
extern vector<point> opt_path_points;
extern vector<double> knots;
extern vector<double> azimuths;
extern point visual_plane[640][480];

double angleDifference(double from, double to);
void readParameters(std::string config_file);