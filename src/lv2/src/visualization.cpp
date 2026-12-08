#include "parameters.h"
#include "visualization.h"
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

using namespace std;
using namespace Eigen;

void Visualization::update(int _index, std::string _file_path) {
    index = _index;
    file_path = _file_path;
    cout << " INDEX: " << index << endl;
    readEnvData(file_path + "env_files/" + to_string(index) + ".dat");
    readPathData(file_path + "path_files/" + to_string(index) + ".dat");
    ImagePublisher(image_pub, file_path + "img_files/" + to_string(index) + ".bmp");
}

void Visualization::readEnvData(string env_filename) {
    double data[11];
    ifstream infile(env_filename.c_str(), ios::binary);
    infile.read((char*)&data[0], sizeof(data));
    infile.read((char*)&whole_map[0][0][0], sizeof(whole_map));

    visual_T_wi.x = data[0];
    visual_T_wi.y = data[1];
    visual_T_wi.z = data[2];

    T_wi[0] = data[0]; T_wi[1] = data[1]; T_wi[2] = data[2];

    visual_base_point.x = data[3];
    visual_base_point.y = data[4];
    visual_base_point.z = data[5];

    Quaterniond _visual_Q_wi(data[9], data[6], data[7], data[8]);
    visual_Q_wi = _visual_Q_wi;

    /*AngleAxisd rotation_z(M_PI / 2, Eigen::Vector3d(0, 0, 1)); // Rotate around Z-axis
    Quaterniond Q_rotation(rotation_z);
    visual_Q_wi = visual_Q_wi * Q_rotation;*/

    current_ros_time = data[10];
    cout.precision(20);
    cout << "ROS TIME: " << current_ros_time << endl;
}

void Visualization::readPathData(string path_filename) {
    fileIO FileIO;
    FileIO.filename = path_filename;
    FileIO.readVectorsSequential();
    custom_data = FileIO.data;
}

vector<point> Visualization::convertVector(vector<point> vec, int mode) // 0. point_list; 1. linkages; 2. path
{
    vector<point> new_vec;
    if (mode == 0 || mode == 1) {
        new_vec = vec;
    }
    else if (mode == 2) {
        for (int i = 0; i < vec.size() - 1; i++) {
            new_vec.push_back(vec[i]);
            new_vec.push_back(vec[i+1]);
        }
    }
    return new_vec;
}

void Visualization::ImagePublisher(rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub, string img_filename) {
    // Load the image from a file
    std::string image_path = img_filename;
    cv::Mat image = cv::imread(image_path, cv::IMREAD_COLOR);

    if (image.empty()) {
        RCLCPP_ERROR(rclcpp::get_logger("ImagePublisher"), "Could not open or find the image at %s", image_path.c_str());
        return;
    }

    string text = "X: " + std::to_string(visual_T_wi.x) + " " + "Y: " + std::to_string(visual_T_wi.y) + " " + "Z: " + std::to_string(visual_T_wi.z);
    int font_face = cv::FONT_HERSHEY_SIMPLEX;
    double font_scale = 0.8;
    int thickness = 2;
    int baseline = 0;
    
    // 获取文本大小，用于计算位置
    cv::Size text_size = cv::getTextSize(text, font_face, font_scale, thickness, &baseline);
    
    // 设置文本位置（右上角，距离右边界10像素，距离上边界30像素）
    cv::Point text_org(640 - text_size.width - 10, text_size.height + 10);
    
    // 添加黑色背景框（可选，使文本更清晰）
    cv::rectangle(image, 
                  cv::Point(text_org.x - 5, text_org.y - text_size.height - 5),
                  cv::Point(text_org.x + text_size.width + 5, text_org.y + 5),
                  cv::Scalar(0, 0, 0), 
                  cv::FILLED);
    
    // 在图像上添加文本
    cv::putText(image, 
                text, 
                text_org, 
                font_face, 
                font_scale, 
                cv::Scalar(255, 255, 255),  // 白色文字
                thickness);

    // Convert the OpenCV image to a ROS image message
    auto cv_image = cv_bridge::CvImage();
    cv_image.header.stamp = rclcpp::Clock().now();
    cv_image.header.frame_id = "world"; // Set the frame ID
    cv_image.encoding = sensor_msgs::image_encodings::BGR8; // Set the encoding
    cv_image.image = image;

    // Create a shared pointer for the image message
    auto image_msg = cv_image.toImageMsg();
    auto image_msg_shared = std::make_shared<sensor_msgs::msg::Image>(*image_msg); // Create a shared pointer

    // Publish the image
    image_pub->publish(*image_msg_shared); // Dereference the shared pointer to get the message
}

void Visualization::show_pose(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "world";
    marker.header.stamp = rclcpp::Clock().now();

    marker.ns = "arrow";
    marker.id = 0;

    marker.type = visualization_msgs::msg::Marker::ARROW;
    marker.action = visualization_msgs::msg::Marker::MODIFY;

    marker.pose.orientation.x = visual_Q_wi.x();
    marker.pose.orientation.y = visual_Q_wi.y();
    marker.pose.orientation.z = visual_Q_wi.z();
    marker.pose.orientation.w = visual_Q_wi.w();

    marker.pose.position.x = visual_T_wi.x;
    marker.pose.position.y = visual_T_wi.y;
    marker.pose.position.z = visual_T_wi.z;

    marker.scale.x = 0.2;
    marker.scale.y = 0.05;
    marker.scale.z = 0.05;

    marker.color.r = 1.0f;
    marker.color.g = 0.0f;
    marker.color.b = 0.0f;
    marker.color.a = 0.5;

    marker.lifetime = rclcpp::Duration(0, 0);

    marker_pub->publish(marker);
}

void Visualization::show_grids(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "world";
    marker.header.stamp = rclcpp::Clock().now();

    marker.ns = "grids";
    marker.id = 0;

    marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
    marker.action = visualization_msgs::msg::Marker::MODIFY;

    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 1.0;

    marker.scale.x = 0.1;
    marker.scale.y = 0.1;
    marker.scale.z = 0.1;

    marker.color.r = 0.0f;
    marker.color.g = 1.0f;
    marker.color.b = 0.0f;
    marker.color.a = 0.5;

    marker.lifetime = rclcpp::Duration(0, 0);

    for (int i = 0; i < 100; i++) {
        for (int j = 0; j < 100; j++) {
            for (int k = 0; k < 100; k++) {
                // if (whole_map[i][j][k] <= 80 && k == 50) {
                if (whole_map[i][j][k] == 0) {
                    if (marker.pose.position.z > cut_plane_z_max || marker.pose.position.z < cut_plane_z_min)
                        continue;
                    geometry_msgs::msg::Point p;
                    p.x = 0.1 * double(i) + visual_base_point.x + 0.05;
                    p.y = 0.1 * double(j) + visual_base_point.y + 0.05;
                    p.z = 0.1 * double(k) + visual_base_point.z + 0.05;
                    marker.points.push_back(p);
                }
            }
        }
    }
    //marker_pub->publish(marker);
    if (!marker.points.empty()) { // 确保有点被添加
        marker_pub->publish(marker);
        RCLCPP_INFO(rclcpp::get_logger("show_grids"), "Published %zu points.", marker.points.size());
    } else {
        RCLCPP_WARN(rclcpp::get_logger("show_grids"), "No points to publish.");
    }
}

void Visualization::show_lines(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub, vector<point> point_array, 
                double color_b, double color_g, double color_r, double a, double size, std::string str) {
    visualization_msgs::msg::Marker line_list;
    line_list.header.frame_id = "world";
    line_list.header.stamp = rclcpp::Clock().now();
    line_list.ns = str;
    line_list.action = visualization_msgs::msg::Marker::MODIFY;
    line_list.pose.orientation.w = 1.0;
    line_list.id = 999999;
    line_list.type = visualization_msgs::msg::Marker::LINE_LIST;
    line_list.scale.x = size;
    line_list.scale.y = size;
    line_list.scale.z = size;
    line_list.color.r = color_r;
    line_list.color.g = color_g;
    line_list.color.b = color_b;
    line_list.color.a = a;

    for (int i = 0; i < point_array.size(); i++) {
        geometry_msgs::msg::Point p;
        p.x = point_array[i].x;
        p.y = point_array[i].y;
        p.z = point_array[i].z;
        line_list.points.push_back(p);
    }
    marker_pub->publish(line_list);
}

void Visualization::show_points(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub, vector<point> point_array, 
                double color_b, double color_g, double color_r, double a, double size, std::string str) {
    visualization_msgs::msg::Marker point_list;
    point_list.header.frame_id = "world";
    point_list.header.stamp = rclcpp::Clock().now();
    point_list.ns = str;
    point_list.action = visualization_msgs::msg::Marker::MODIFY;
    point_list.pose.orientation.w = 1.0;
    point_list.id = 999999;
    point_list.type = visualization_msgs::msg::Marker::POINTS;
    point_list.scale.x = size;
    point_list.scale.y = size;
    point_list.scale.z = size;
    point_list.color.r = color_r;
    point_list.color.g = color_g;
    point_list.color.b = color_b;
    point_list.color.a = a;


    for (int i = 0; i < point_array.size(); i++) {
        geometry_msgs::msg::Point p;
        p.x = point_array[i].x;
        p.y = point_array[i].y;
        p.z = point_array[i].z;
        point_list.points.push_back(p);
    }
    marker_pub->publish(point_list);
}

void Visualization::update_camera_view(point focal_point, double yaw, double pitch) {
    
    if (!tf_broadcaster_) {
        RCLCPP_WARN(this->get_logger(), "TF Broadcaster is not initialized!");
        return;
    }

    geometry_msgs::msg::TransformStamped t;

    // 1. 设置时间戳和坐标系名称
    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = "world";           // 必须与 RViz 左侧的 Fixed Frame 一致
    t.child_frame_id = "dynamic_camera";   // RViz 右侧 Views 要绑定的 Target Frame

    // 2. 动态更改 Focal Point (焦点平移)
    t.transform.translation.x = focal_point.x;
    t.transform.translation.y = focal_point.y;
    t.transform.translation.z = focal_point.z;

    // 3. 动态更改 Yaw/Pitch (旋转)
    tf2::Quaternion q;
    q.setRPY(0.0, pitch, yaw); // Roll, Pitch, Yaw

    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    // 4. 广播 TF
    tf_broadcaster_->sendTransform(t);
}

void Visualization::clearMarkers(rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub) {
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header.frame_id = "world"; // or your coordinate system
    clear_marker.header.stamp = rclcpp::Clock().now();
    clear_marker.ns = "basic_shapes"; // your namespace
    clear_marker.id = 0; // ID can be any value
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;

    marker_pub->publish(clear_marker);
}

void Visualization::showinRviz() {
    show_pose(marker_pub_pose);
    show_grids(marker_pub_grids);
    for (int i = 0; i < items_list.size(); i++) {
        if (items_list[i].type == 0) {
            show_points(marker_pubs[i], convertVector(custom_data[i], 0), items_list[i].color[0], 
                items_list[i].color[1], items_list[i].color[2], items_list[i].a, items_list[i].size, items_list[i].name);
        }
        if (items_list[i].type == 1) {
            show_lines(marker_pubs[i], convertVector(custom_data[i], 1), items_list[i].color[0], 
                items_list[i].color[1], items_list[i].color[2], items_list[i].a, items_list[i].size, items_list[i].name);
        }
        if (items_list[i].type == 2) {
            show_lines(marker_pubs[i], convertVector(custom_data[i], 2), items_list[i].color[0], 
                items_list[i].color[1], items_list[i].color[2], items_list[i].a, items_list[i].size, items_list[i].name);
        }
    }
    update_camera_view(point(T_wi[0], T_wi[1], T_wi[2]), 0.0, 0.0);
}

void Visualization::print_data(vector<point> data)
{
    for (auto& p : data) {
        p.print();
    }
}
