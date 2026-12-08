#include "parameters.h"
#include "file_IO.h"

#include <random>
#include <visualization_msgs/msg/marker.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <fstream>
#include <vector>
#include <string>
#include <iostream>
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>

using namespace std;
using namespace Eigen;

class items_to_show {
public:
    int type;
    vector<double> color;
    double a, size;
    string name;
    items_to_show(int _type, vector<double> _color, double _a, double _size, string _name) : 
            type(_type), color(_color), a(_a), size(_size), name(_name) {}
};

class Visualization : public rclcpp::Node {
public:
    int index;
    std::string file_path;

    double current_ros_time;

    char whole_map[100][100][100];

    point visual_base_point;
    point visual_T_wi;
    Quaterniond visual_Q_wi;

    vector<items_to_show> items_list;
    vector<vector<point>> custom_data;

    double cut_plane_z_max = 5.0;
    double cut_plane_z_min = -2.0;

    vector<rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr> marker_pubs;

    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_pose;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_grids;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    void update(int _index, std::string _file_path);
    void readEnvData(string env_filename);
    void readPathData(string path_filename);
    vector<point> convertVector(vector<point> vec, int mode);
    void ImagePublisher(rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub, string img_filename);
    void show_pose(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub);
    void show_grids(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub);
    void show_lines(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub, vector<point> point_array, 
                double color_b, double color_g, double color_r, double a, double size, std::string str);
    void show_points(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub, vector<point> point_array, 
                double color_b, double color_g, double color_r, double a, double size, std::string str);
    void clearMarkers(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub);
    void update_camera_view(point focal_point, double yaw, double pitch);
    void showinRviz();
    void print_data(vector<point> data);
    Visualization(vector<items_to_show> _items_list) : 
        items_list(_items_list), Node("visualization_node") {
        image_pub = this->create_publisher<sensor_msgs::msg::Image>("image_topic", 10);
        marker_pub_pose = this->create_publisher<visualization_msgs::msg::Marker>("visualization_pose", 10);
        marker_pub_grids = this->create_publisher<visualization_msgs::msg::Marker>("visualization_grids", 10);
        for (auto& item : items_list) {
            marker_pubs.push_back(this->create_publisher<visualization_msgs::msg::Marker>("visualization_" + item.name, 10));
        }
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    }
};