#include <iostream>
#include <chrono>
#include "prm.h"
#include "path_optimization.h"
#include "load_scenario.h"


// Cannot identify the path through center as the nearest one even find it, because sparse; increase density time increase dramaticlly
int main() {

    readParameters("./parameters.yaml");
    point target_point = target_point_seq[0];

    R_wi << 1, 0, 0, 
            0, 1, 0,
            0, 0, 1;
    T_wi << 0, 0, 0;

    //Mapping mapping; mapping.initMap(); mapping.mapping_test(); mapping.writeMap();
    Mapping mapping = loadScenario(5);
    cout << "MAPPING COMPLETE" << endl;

    chrono::steady_clock::time_point t0 = chrono::steady_clock::now();
    PRM prm(100, 1.0, point(1, 1, 4), point(8, 8, 2.5)); // 100个样本，最大步长为1.0 sample start sample range
    prm.mapping = mapping;
    point start(T_wi[0], T_wi[1], T_wi[2]);
    point goal = target_point;
    
    path_points = prm.findPath(start, goal);

    chrono::steady_clock::time_point t1 = chrono::steady_clock::now();
    
    PathOptimization PO;
	PO.optimization();

    std::cout << "Path from start to goal:" << std::endl;
    for (const auto& p : path_points) {
        std::cout << "(" << p.x << ", " << p.y << ", " << p.z << ")" << std::endl;
    }
    
    prm.write();

    chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
	chrono::duration<double> time_used_path_planning = chrono::duration_cast<chrono::duration<double>>( t1-t0 );
	chrono::duration<double> time_used_path_optimization = chrono::duration_cast<chrono::duration<double>>( t2-t1 );
	chrono::duration<double> time_used_all = chrono::duration_cast<chrono::duration<double>>( t2-t0 );
    cout<<"Path planning time cost = "<<time_used_path_planning.count()<<" seconds. "<<endl;
	cout<<"Path optimization time cost = "<<time_used_path_optimization.count()<<" seconds. "<<endl;
	cout<<"time cost = "<<time_used_all.count()<<" seconds. "<<endl;

    return 0;
}