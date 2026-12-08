#include <iostream>
#include <chrono>
#include "thetastar.h"
#include "path_optimization.h"
#include "load_scenario.h"
using namespace std;

int main()
{
    readParameters("./parameters.yaml");
    point target_point = target_point_seq[0];

    R_wi << 1, 0, 0, 
            0, 1, 0,
            0, 0, 1;
    T_wi << 0, 0, 0;

    Mapping mapping = loadScenario(5);
    mapping.writeMap();
    cout << "MAPPING COMPLETE" << endl;

    chrono::steady_clock::time_point t0 = chrono::steady_clock::now();
    ThetaStar thetastar;
    thetastar.mapping = mapping;
 
    Point start(int(T_wi[0]*10),int(T_wi[1]*10),int(T_wi[2]*10));
    Point end(int(target_point.x*10), int(target_point.y*10), int(target_point.z*10));
    list<Point *> path = thetastar.GetPath(start, end, false);
    for(auto &p:path)
    {
        point _p(double(p->x) * 0.1, double(p->y) * 0.1, double(p->z) * 0.1);
        _p.print();
        path_points.push_back(_p);
    }

    chrono::steady_clock::time_point t1 = chrono::steady_clock::now();

    PathOptimization PO;
    PO.optimization();

    thetastar.write();

    chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
    chrono::duration<double> time_used_path_planning = chrono::duration_cast<chrono::duration<double>>(t1 - t0);
    chrono::duration<double> time_used_path_optimization = chrono::duration_cast<chrono::duration<double>>(t2 - t1);
    chrono::duration<double> time_used_all = chrono::duration_cast<chrono::duration<double>>(t2 - t0);
    cout << "Path planning time cost = " << time_used_path_planning.count() << " seconds. " << endl;
    cout << "Path optimization time cost = " << time_used_path_optimization.count() << " seconds. " << endl;
    cout << "time cost = " << time_used_all.count() << " seconds. " << endl;

    return 0;
}