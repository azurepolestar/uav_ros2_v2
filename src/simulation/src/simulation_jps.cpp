#include <iostream>
#include <chrono>
#include <vector>
#include "jps.h"
#include "path_optimization.h"
#include "load_scenario.h"
using namespace std;

// LazyTheta*算法：延迟视线检查的Theta*变体
int main()
{
    try {
        cout << "Starting LazyThetaStar path planning..." << endl;
        
        readParameters("./parameters.yaml");
        cout << "Parameters loaded successfully." << endl;
        
        point target_point = target_point_seq[0];
        cout << "Target point: (" << target_point.x << ", " << target_point.y << ", " << target_point.z << ")" << endl;

        R_wi << 1, 0, 0, 
                0, 1, 0,
                0, 0, 1;
        T_wi << 0, 0, 0;

        cout << "Loading scenario..." << endl;
        Mapping mapping = loadScenario(5);
        mapping.writeMap();
        cout << "MAPPING COMPLETE" << endl;

        // 初始化计时
        chrono::steady_clock::time_point t0 = chrono::steady_clock::now();
        LazyThetaStar lazytetastar;
        lazytetastar.mapping = mapping;
 
        // 设置起始和结束点
        Point start(int(0), int(0), int(T_wi[2]*50));
        Point end(int(target_point.x*10), int(target_point.y*10), int(target_point.z*10));
        
        cout << "Start point (grid): (" << start.x << ", " << start.y << ", " << start.z << ")" << endl;
        cout << "End point (grid): (" << end.x << ", " << end.y << ", " << end.z << ")" << endl;
        
        // LazyThetaStar算法找寻路径
        cout << "Starting LazyThetaStar path search..." << endl;
        list<Point *> path = lazytetastar.GetPath(start, end, false);
        
        if(path.empty()) {
            cout << "WARNING: LazyThetaStar failed to find a path!" << endl;
            return 1;
        }
        
        cout << "Path found with " << path.size() << " nodes." << endl;
        
        // 打印路径点
        vector<point> raw_path_points;
        for(auto &p : path)
        {
            point _p(double(p->x) * 0.1, double(p->y) * 0.1, double(p->z) * 0.1);
            _p.print();
            raw_path_points.push_back(_p);
        }

        chrono::steady_clock::time_point t1 = chrono::steady_clock::now();

        // 路径优化
        cout << "Attempting path optimization..." << endl;
        
        // 先清理可能存在的全局路径点
        if(!path_points.empty()) {
            cout << "Clearing existing path points..." << endl;
            path_points.clear();
        }
        
        // 将找到的路径点添加到全局变量
        for(const auto& p : raw_path_points) {
            path_points.push_back(p);
        }
        
        // 尝试路径优化
        try {
            PathOptimization PO;
            
            // 检查是否有足够的点进行优化
            if(path_points.size() >= 2) {
                cout << "Optimizing path with " << path_points.size() << " points..." << endl;
                PO.optimization();
                cout << "Path optimization completed." << endl;
            } else {
                cout << "WARNING: Not enough points for optimization. Skipping..." << endl;
            }
        } catch (const std::exception& e) {
            cout << "ERROR during path optimization: " << e.what() << endl;
            cout << "Continuing without optimization..." << endl;
        }

        // 写入结果
        cout << "Writing results..." << endl;
        lazytetastar.write();

        chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
        chrono::duration<double> time_used_path_planning = chrono::duration_cast<chrono::duration<double>>(t1 - t0);
        chrono::duration<double> time_used_path_optimization = chrono::duration_cast<chrono::duration<double>>(t2 - t1);
        chrono::duration<double> time_used_all = chrono::duration_cast<chrono::duration<double>>(t2 - t0);
        
        cout << "\n========== LAZYTHETASTAR RESULTS ==========" << endl;
        cout << "Path planning time: " << time_used_path_planning.count() << " seconds" << endl;
        cout << "Path optimization time: " << time_used_path_optimization.count() << " seconds" << endl;
        cout << "Total time: " << time_used_all.count() << " seconds" << endl;
        
        // 分析路径特点
        cout << "\n========== PATH ANALYSIS ==========" << endl;
        if(!path.empty())
        {
            cout << "Path nodes: " << path.size() << endl;
            
            // 计算路径的实际长度
            double total_distance = 0.0;
            auto prev = path.begin();
            for(auto it = next(path.begin()); it != path.end(); ++it)
            {
                double dx = ((*it)->x - (*prev)->x) * 0.1;
                double dy = ((*it)->y - (*prev)->y) * 0.1;
                double dz = ((*it)->z - (*prev)->z) * 0.1;
                total_distance += sqrt(dx*dx + dy*dy + dz*dz);
                prev = it;
            }
            cout << "Path length: " << total_distance << " meters" << endl;
            
            // 分析路径平滑度
            int direction_changes = 0;
            if(path.size() >= 3) {
                auto it1 = path.begin();
                auto it2 = next(it1);
                auto it3 = next(it2);
                
                while(it3 != path.end()) {
                    int dx1 = (*it2)->x - (*it1)->x;
                    int dy1 = (*it2)->y - (*it1)->y;
                    int dz1 = (*it2)->z - (*it1)->z;
                    
                    int dx2 = (*it3)->x - (*it2)->x;
                    int dy2 = (*it3)->y - (*it2)->y;
                    int dz2 = (*it3)->z - (*it2)->z;
                    
                    // 如果方向不同，说明有转折
                    if(dx1 != dx2 || dy1 != dy2 || dz1 != dz2)
                        direction_changes++;
                    
                    ++it1; ++it2; ++it3;
                }
                cout << "Direction changes: " << direction_changes << endl;
            }
            
            // 计算直线段数量（Lazy Theta*应该产生较少的直线段）
            int straight_segments = 0;
            auto it = path.begin();
            while(it != path.end()) {
                auto next_it = next(it);
                if(next_it == path.end()) break;
                
                // 检查两个连续点是否在同一直线上
                if((*it)->parent != NULL) {
                    // 如果当前点的父节点是上一个点，说明是直线段的一部分
                    if((*next_it)->parent == *it) {
                        straight_segments++;
                    }
                }
                it = next_it;
            }
            cout << "Straight segments: " << straight_segments << endl;
        }
        
        // 清理内存
        for(auto &p : path) {
            delete p;
        }
        
        cout << "\n========== LAZYTHETASTAR COMPLETED ==========" << endl;
        
    } catch (const std::exception& e) {
        cout << "ERROR: " << e.what() << endl;
        return 1;
    } catch (...) {
        cout << "Unknown error occurred!" << endl;
        return 1;
    }

    return 0;
}