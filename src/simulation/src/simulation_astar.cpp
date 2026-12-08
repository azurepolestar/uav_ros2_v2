#include <iostream>
#include <chrono>
#include "astar.h"
#include "path_optimization.h"
#include "load_scenario.h"
using namespace std;

// compared to 2D alg, the 3D astar need to check adjacent 26 grids, and the time cost will increase when meeting the trap.
int main()
{
    readParameters("./parameters.yaml");
	point target_point = target_point_seq[0];

    R_wi << 1, 0, 0, 
            0, 1, 0,
            0, 0, 1;
    T_wi << 0, 0, 0;

    // Mapping mapping; mapping.initMap(); mapping.mapping_test();
	Mapping mapping = loadScenario(5);
	//mapping.mapping_test();
    mapping.writeMap();
    cout << "MAPPING COMPLETE" << endl;

	//初始化地图，用二维矩阵代表地图，1表示障碍物，0表示可通
	chrono::steady_clock::time_point t0 = chrono::steady_clock::now();
	Astar astar;
	astar.mapping = mapping;
 
	//设置起始和结束点
	Point start(int(T_wi[0]*10),int(T_wi[1]*10),int(T_wi[2]*10));
	Point end(int(target_point.x*10), int(target_point.y*10), int(target_point.z*10));
	//A*算法找寻路径
	list<Point *> path=astar.GetPath(start,end,false);
	//打印
	for(auto &p:path)
	{
		point _p(double(p->x) * 0.1, double(p->y) * 0.1, double(p->z) * 0.1);
		_p.print();
		path_points.push_back(_p);
	}

	chrono::steady_clock::time_point t1 = chrono::steady_clock::now();

	PathOptimization PO;
	PO.optimization();

	astar.write();

	chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
	chrono::duration<double> time_used_path_planning = chrono::duration_cast<chrono::duration<double>>( t1-t0 );
	chrono::duration<double> time_used_path_optimization = chrono::duration_cast<chrono::duration<double>>( t2-t1 );
	chrono::duration<double> time_used_all = chrono::duration_cast<chrono::duration<double>>( t2-t0 );
    cout<<"Path planning time cost = "<<time_used_path_planning.count()<<" seconds. "<<endl;
	cout<<"Path optimization time cost = "<<time_used_path_optimization.count()<<" seconds. "<<endl;
	cout<<"time cost = "<<time_used_all.count()<<" seconds. "<<endl;

 
	return 0;
}