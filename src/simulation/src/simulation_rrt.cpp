#include <stdio.h>
#include <queue>
#include <map>
#include <thread>
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>
#include "rrt.h"
#include "path_optimization.h"
#include "load_scenario.h"

#include <iostream>
#include <chrono>

using namespace std;


int main(int argc, char **argv)
{	
    readParameters("./parameters.yaml");
    point target_point = target_point_seq[0];

    R_wi << 1, 0, 0, 
            0, 1, 0,
            0, 0, 1;
    T_wi << 0, 0, 0;

    //Mapping mapping; mapping.initMap(); mapping.mapping_test();
    Mapping mapping = loadScenario(5);
    mapping.writeMap();
    cout << "MAPPING COMPLETE" << endl;

    chrono::steady_clock::time_point t0 = chrono::steady_clock::now();
    
    RRT rrt(0.3, 10);
    rrt.mapping = mapping;

    rrt.R_x = 0;
    rrt.R_z = 0;
    rrt.R_x_min = -1;
    rrt.R_x_max = 1;
    rrt.R_z_min = 0;
    rrt.R_z_max = 2;
    /*rrt.R_x_min = -1.5;
    rrt.R_x_max = 1.5;
    rrt.R_z_min = -1.5;
    rrt.R_z_max = 1.5;*/

    rrt.getInitialPath(new node(T_wi[0], T_wi[1], T_wi[2]), new node(target_point.x, target_point.y, target_point.z));

    chrono::steady_clock::time_point t1 = chrono::steady_clock::now();

    PathOptimization PO;
	PO.optimization();

    rrt.write();
    
    chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
	chrono::duration<double> time_used_path_planning = chrono::duration_cast<chrono::duration<double>>( t1-t0 );
	chrono::duration<double> time_used_path_optimization = chrono::duration_cast<chrono::duration<double>>( t2-t1 );
	chrono::duration<double> time_used_all = chrono::duration_cast<chrono::duration<double>>( t2-t0 );
    cout<<"Path planning time cost = "<<time_used_path_planning.count()<<" seconds. "<<endl;
	cout<<"Path optimization time cost = "<<time_used_path_optimization.count()<<" seconds. "<<endl;
	cout<<"time cost = "<<time_used_all.count()<<" seconds. "<<endl;
	return 0;
}
