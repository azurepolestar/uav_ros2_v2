#include <chrono>
#include <iostream>
#include <map>
#include <queue>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>

#include "../../lv2/src/parameters.h"
#include "../../lv2/src/mapping.h"
#include "../../lv2/src/file_IO.h"
#include "../../lv2/src/visualization.h"

using namespace std;

void show(int index, std::string file_path, int mode) {
    vector<items_to_show> items_list;
    if (mode == 1) { // rrt
        items_list.push_back(items_to_show(0, vector<double>{0.7, 0.0, 0.5}, 1.0, 0.01, "samples"));
        items_list.push_back(items_to_show(2, vector<double>{1.0, 0.0, 0.0}, 1.0, 0.01, "path_points"));
        items_list.push_back(items_to_show(2, vector<double>{0.0, 0.0, 1.0}, 1.0, 0.02, "opt_path_points"));
    }
    if (mode == 2) { // prm
        items_list.push_back(items_to_show(0, vector<double>{0.7, 0.0, 0.5}, 1.0, 0.01, "samples"));
        items_list.push_back(items_to_show(1, vector<double>{0.0, 0.5, 0.7}, 1.0, 0.005, "linkages"));
        items_list.push_back(items_to_show(2, vector<double>{1.0, 0.0, 0.0}, 1.0, 0.01, "path_points"));
        items_list.push_back(items_to_show(2, vector<double>{0.0, 0.0, 1.0}, 1.0, 0.02, "opt_path_points"));
    }
    if (mode == 3 || mode == 4 || mode == 5) { // astar
        items_list.push_back(items_to_show(0, vector<double>{0.7, 0.0, 0.5}, 1.0, 0.02, "open_list_Del"));
        items_list.push_back(items_to_show(0, vector<double>{0.0, 0.5, 0.7}, 1.0, 0.02, "close_list_Del"));
        items_list.push_back(items_to_show(2, vector<double>{1.0, 0.0, 0.0}, 1.0, 0.01, "path_points"));
        items_list.push_back(items_to_show(2, vector<double>{0.0, 0.0, 1.0}, 1.0, 0.02, "opt_path_points"));
    }
    

    Visualization vis(items_list);
    cout << "-------------" << endl;
    
    rclcpp::Rate r(10);

    int rounds = 0;
    while (rclcpp::ok()) {
        cout << " INDEX: " << index << endl;
        vis.update(index, file_path);
        vis.showinRviz();

        r.sleep();
        if (rounds > 5) {
            char putin;
            cin >> putin;
            if (putin == 'a') index--;
            if (putin == 'd') index++;
        }
        rounds++;
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    std::string file_name = "./show/";

    if (argc == 1)
    {
        cout << "please input parameters" << endl;
    }
    else
    {
        string str(argv[1]);
        int mode = atoi(str.c_str());
        show(0, file_name, mode);
    }
    rclcpp::shutdown();
    return 0;
}