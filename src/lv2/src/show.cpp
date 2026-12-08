#include <chrono>
#include <iostream>
#include <map>
#include <queue>
#include <string>
#include <thread>
#include <vector>
#include <termios.h>

#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>

#include "parameters.h"
#include "visualization.h"
#include "path_index.h"

using namespace std;

char getch() {
    char buf = 0;
    struct termios old = {0};
    // 获取当前终端设置
    if (tcgetattr(STDIN_FILENO, &old) < 0)
        perror("tcsetattr()");
    
    // 禁用规范模式（不再需要回车）和回显（不在终端显示你按下的字符）
    old.c_lflag &= ~ICANON; 
    old.c_lflag &= ~ECHO;   
    old.c_cc[VMIN] = 1;
    old.c_cc[VTIME] = 0;
    
    // 应用新设置
    if (tcsetattr(STDIN_FILENO, TCSANOW, &old) < 0)
        perror("tcsetattr ICANON");
        
    // 读取一个字符
    if (read(STDIN_FILENO, &buf, 1) < 0)
        perror("read()");
        
    // 恢复原来的终端设置
    old.c_lflag |= ICANON;
    old.c_lflag |= ECHO;
    if (tcsetattr(STDIN_FILENO, TCSADRAIN, &old) < 0)
        perror("tcsetattr ~ICANON");
        
    return buf;
}

void show(int index, std::string file_path) {
    vector<items_to_show> items_list;
    items_list.push_back(items_to_show(0, vector<double>{1.0, 0.5, 0.0}, 1.0, 0.02, "edge_points"));
    items_list.push_back(items_to_show(1, vector<double>{0.0, 0.7, 0.7}, 1.0, 0.005, "linkages"));
    items_list.push_back(items_to_show(0, vector<double>{0.5, 0.5, 0.5}, 1.0, 0.01, "sample_space_points_Del"));
    items_list.push_back(items_to_show(2, vector<double>{0.0, 0.0, 1.0}, 1.0, 0.01, "EM_path_points_Del"));
    items_list.push_back(items_to_show(1, vector<double>{0.6, 0.6, 0.6}, 1.0, 0.005, "SM_blocked_linkages"));
    items_list.push_back(items_to_show(2, vector<double>{1.0, 0.0, 1.0}, 1.0, 0.01, "SM_path_points_Del"));
    items_list.push_back(items_to_show(2, vector<double>{1.0, 0.0, 0.0}, 1.0, 0.01, "Initial_path_points"));
    items_list.push_back(items_to_show(2, vector<double>{0.5, 0.5, 1.0}, 1.0, 0.01, "refined_path_points_Del"));
    items_list.push_back(items_to_show(2, vector<double>{0.0, 0.0, 1.0}, 2.0, 0.02, "opt_path_points"));

    Visualization vis(items_list);
    cout << "-------------" << endl;
    
    rclcpp::Rate r(20);

    int rounds = 0;
    while (rclcpp::ok()) {
        rclcpp::spin_some(vis.get_node_base_interface());
        vis.update(index, file_path);

        cout << " INDEX: " << index << endl;
        cout << "Time: " << vis.current_ros_time << endl;
        cout << "Position: "<< "(" << T_wi[0] << ", " << T_wi[1] << ", " << T_wi[2] << ")" << endl;

        vis.showinRviz();
        getPathMetrics(vis.custom_data[8]);

        r.sleep();
        if (rounds > 5) {
            char putin;
            //cin >> putin;
            putin = getch();
            if (putin == 'a') index--;
            if (putin == 'd') index++;
        }
        rounds++;
    }
}

void show_video(rclcpp::Node::SharedPtr node, int index, std::string file_path) { // Correct!
    vector<items_to_show> items_list;
    items_list.push_back(items_to_show(0, vector<double>{1.0, 0.5, 0.0}, 1.0, 0.02, "edge_points"));
    items_list.push_back(items_to_show(1, vector<double>{0.0, 0.7, 0.7}, 1.0, 0.007, "linkages"));
    items_list.push_back(items_to_show(0, vector<double>{0.5, 0.5, 0.5}, 1.0, 0.01, "sample_space_points"));
    items_list.push_back(items_to_show(2, vector<double>{0.0, 0.0, 1.0}, 1.0, 0.01, "EM_path_points"));
    items_list.push_back(items_to_show(1, vector<double>{0.6, 0.6, 0.6}, 1.0, 0.007, "SM_blocked_linkages"));
    items_list.push_back(items_to_show(2, vector<double>{1.0, 0.0, 1.0}, 1.0, 0.01, "SM_path_points"));
    items_list.push_back(items_to_show(2, vector<double>{0.0, 0.0, 0.5}, 1.0, 0.01, "Initial_path_points"));
    items_list.push_back(items_to_show(2, vector<double>{0.5, 0.5, 1.0}, 1.0, 0.01, "refined_path_points"));
    items_list.push_back(items_to_show(2, vector<double>{1.0, 0.0, 0.0}, 2.0, 0.01, "opt_path_points"));

    Visualization vis(items_list);
    cout << "-------------" << endl;

    int rounds = 0;
    double prev_ros_time = 0;
    double time_interval = 0;

    rclcpp::sleep_for(std::chrono::seconds(3));

    while (1) {
        cout << " INDEX: " << index << endl;
        cout << "ROS Time: " << std::setprecision(15) << vis.current_ros_time << endl;

        std::ifstream file(file_path + "env_files/" + to_string(index) + ".dat");
        if (!file.good()) return;

        if (prev_ros_time != 0) {
            time_interval = vis.current_ros_time - prev_ros_time;
        }
        prev_ros_time = vis.current_ros_time;
        cout << "time_interval: " << time_interval << endl;
        auto duration = std::chrono::duration<double>(time_interval) + 
                    std::chrono::nanoseconds(1);
        std::this_thread::sleep_for(duration);

        vis.update(index, file_path);
        vis.showinRviz();

        index ++;
        rounds++;
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("lv2");
    std::string file_name = "./show/";
    // std::string file_name = "./rosbags/E4/";
    // std::string file_name = "./show/uav_stored/0/";

    if (argc == 1)
    {
        show(0, file_name);
    }
    else
    {
        string str(argv[1]);
        if (atoi(str.c_str()) == 0)
        {
            show_video(node, 0, file_name);
        }
        else
            show(atoi(str.c_str()), file_name);
    }
    rclcpp::shutdown();
    return 0;
}