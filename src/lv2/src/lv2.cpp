#include <chrono>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <vector>
#include <string>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud.hpp"
#include "sensor_msgs/msg/channel_float32.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "opencv2/opencv.hpp"

#include "parameters.h"
#include "mapping.h"
#include "path_planning.h"
#include "trajectory_planning.h"

#include "edge_mapping.h"
#include "space_mapping.h"

#include "file_IO.h"


using namespace std;

class LV2Node : public rclcpp::Node
{
public:
    LV2Node() : Node("lv2")
    {
        pub_path_msg = this->create_publisher<sensor_msgs::msg::PointCloud>("paths_msg", 1);
        sub_pose = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odometry", 1, std::bind(&LV2Node::pose_callback, this, std::placeholders::_1));
        sub_pose_local = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/mavros/local_position/pose", rclcpp::SensorDataQoS(), std::bind(&LV2Node::pose_callback_local, this, std::placeholders::_1));
        sub_depth_msg = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/depth/image_rect_raw", 1, std::bind(&LV2Node::depth_msg_callback, this, std::placeholders::_1));
        sub_rgb_msg = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/color/image_raw", 10, std::bind(&LV2Node::rgb_msg_callback, this, std::placeholders::_1));

        lv2_loop_thread = std::thread(&LV2Node::lv2_loop, this);
    }

    ~LV2Node()
    {
        if (lv2_loop_thread.joinable())
        {
            lv2_loop_thread.join();
        }
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_path_msg;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_pose;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_local;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_depth_msg;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_rgb_msg;

    std::thread lv2_loop_thread;

    bool LOAD_POSE_COMPLETE = false;
    bool LOAD_DEPTH_COMPLETE = false;

    bool new_pointcloud = false;

    std::vector<sensor_msgs::msg::Image::SharedPtr> rgb_img_buf;
    std::vector<sensor_msgs::msg::Image::SharedPtr> depth_img_buf;
    std::mutex m_buf;
    std::mutex d_buf;

    Vector3d getEularAngle(Matrix3d R)
    {
        Vector3d Euler_Angle = R.eulerAngles(0,1,2);
        if (Euler_Angle[0] > pi/2 || Euler_Angle[0] < -pi/2)
        {
            if (Euler_Angle[0] > 0) Euler_Angle[0] -= pi;
            else Euler_Angle[0] += pi;
            if (Euler_Angle[1] > 0) Euler_Angle[1] -= pi;
            else Euler_Angle[1] += pi;
            if (Euler_Angle[2] > 0) Euler_Angle[2] -= pi;
            else Euler_Angle[2] += pi;
        }
        return Euler_Angle;
    }

    cv::Mat getImageFromMsg(const sensor_msgs::msg::Image::SharedPtr &img_msg)
    {
        cv_bridge::CvImagePtr ptr;
        if (img_msg->encoding == "8UC1")
        {
            sensor_msgs::msg::Image img;
            img.header = img_msg->header;
            img.height = img_msg->height;
            img.width = img_msg->width;
            img.is_bigendian = img_msg->is_bigendian;
            img.step = img_msg->step;
            img.data = img_msg->data;
            img.encoding = "mono8";
            ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO8);
        }
        else if (img_msg->encoding == "16UC1")
        {
            sensor_msgs::msg::Image img;
            img.header = img_msg->header;
            img.height = img_msg->height;
            img.width = img_msg->width;
            img.is_bigendian = img_msg->is_bigendian;
            img.step = img_msg->step;
            img.data = img_msg->data;
            img.encoding = "mono16";
            ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::MONO16);
            cv::Mat img_16bit = ptr->image.clone();
            cv::Mat img_8bit;
            img_16bit.convertTo(img_8bit, CV_8U, 1.0 / 256.0);
            return img_8bit;
        }
        else
        {
            ptr = cv_bridge::toCvCopy(img_msg, sensor_msgs::image_encodings::BGR8);
        }

        cv::Mat img = ptr->image.clone();
        return img;
    }

    void pose_callback(const nav_msgs::msg::Odometry::SharedPtr pose_msg)
    {
        static int init_finished = 0;
        double _stamp = pose_msg->header.stamp.sec + pose_msg->header.stamp.nanosec * 1e-9;
        point _uav_position(pose_msg->pose.pose.position.x, pose_msg->pose.pose.position.y, pose_msg->pose.pose.position.z);
        Matrix3d _uav_R = Quaterniond(pose_msg->pose.pose.orientation.w, pose_msg->pose.pose.orientation.x, 
                        pose_msg->pose.pose.orientation.y, pose_msg->pose.pose.orientation.z).matrix();             
        Vector3d _uav_euler_angle(getEularAngle(_uav_R));
        
        if (_uav_position.z > 0.9)
            init_finished = 1;

        if (new_pointcloud == 0 && init_finished == 1
            && (_uav_position.distTo(uav_position) > 0.2 || 
                std::abs(angleDifference(_uav_euler_angle[2], uav_euler_angle[2])) > pi / 8.0)) //Checking approaching here!!!!!!
        {
            uav_euler_angle = _uav_euler_angle;
            uav_position = _uav_position;
            R_wi << _uav_R;
            T_wi << uav_position.x, uav_position.y, uav_position.z;
            stamp = _stamp;
            new_pointcloud = 1;
        }
        
        LOAD_POSE_COMPLETE = 1;
    }

    void pose_callback_local(const geometry_msgs::msg::PoseStamped::SharedPtr pose_msg) 
    {
        static int vio_finished = 0;
        static int init_finished = 0;

        double _stamp =
            pose_msg->header.stamp.sec +
            pose_msg->header.stamp.nanosec * 1e-9;

        point _uav_position(
            pose_msg->pose.position.x,
            pose_msg->pose.position.y,
            pose_msg->pose.position.z);

        Matrix3d _uav_R =
            Quaterniond(
                pose_msg->pose.orientation.w,
                pose_msg->pose.orientation.x,
                pose_msg->pose.orientation.y,
                pose_msg->pose.orientation.z
            ).matrix();

        Vector3d _uav_euler_angle(getEularAngle(_uav_R));

        if (_uav_position.distTo(point(0, 0, 0)) < 0.05)
            vio_finished = 1;
        
        if (vio_finished == 1 && _uav_position.z > 0.9)
            init_finished = 1;

        if (new_pointcloud == 0 && init_finished == 1 &&
            (_uav_position.distTo(uav_position) > 0.2 ||
            std::abs(angleDifference(
                _uav_euler_angle[2],
                uav_euler_angle[2])) > pi / 8.0))
        {
            uav_euler_angle = _uav_euler_angle;
            uav_position = _uav_position;

            R_wi << _uav_R;
            T_wi << uav_position.x,
                    uav_position.y,
                    uav_position.z;

            stamp = _stamp;
            new_pointcloud = 1;
        }

        LOAD_POSE_COMPLETE = 1;
    }


    void rgb_msg_callback(const sensor_msgs::msg::Image::SharedPtr img_msg)
    {
        m_buf.lock();
        rgb_img_buf.push_back(img_msg);
        if (rgb_img_buf.size() > 30)
            rgb_img_buf.erase(rgb_img_buf.begin());
        m_buf.unlock();
    }

    void calculate_depth_info(const sensor_msgs::msg::Image::SharedPtr &img_msg)
    {
        chrono::steady_clock::time_point t_depth_0 = chrono::steady_clock::now();
        int height = img_msg->height;
        int width = img_msg->width;
        unsigned short *depth_data = (unsigned short*)&img_msg->data[0];


        for (int uy = 0; uy < height; uy+=5)
        {
            for (int ux = 0; ux < width; ux+=5)
            {
                /*double x, y, z;
                
                x = z*(double(ux) - 318.4213562011719) / 384.7606201171875; // K[2] K[0]
                y = z*(double(uy) - 241.6482391357422) / 384.7606201171875; // K[5] K[4]
                z = *(depth_data + uy*width + ux) / 1000.0;


                visual_plane[ux][uy] = point(x, y, z > 0.50 && z < SIGHT_RANGE - 0.2 ? z : 999); //SIGHT_RANGE*/

                double x, y, z;
                
                z = *(depth_data + uy*width + ux) / 1000.0;
                z = z > 0.50 && z < SIGHT_RANGE - 0.2 ? z : 999;
                x = z*(double(ux) - 318.4213562011719) / 384.7606201171875; // K[2] K[0]
                y = z*(double(uy) - 241.6482391357422) / 384.7606201171875; // K[5] K[4]

                visual_plane[ux][uy] = point(x, y, z); //SIGHT_RANGE
            }
        }
        chrono::steady_clock::time_point t_depth_1 = chrono::steady_clock::now();
        chrono::duration<double> time_used_depth = chrono::duration_cast<chrono::duration<double>>( t_depth_1-t_depth_0 );
        cout<<"Depth time cost = "<<time_used_depth.count()<<" seconds. "<<endl;
    }

    void depth_msg_callback(const sensor_msgs::msg::Image::SharedPtr img_msg)
    {
        d_buf.lock();
        depth_img_buf.push_back(img_msg);
        if (depth_img_buf.size() > 30)
            depth_img_buf.erase(depth_img_buf.begin());
        d_buf.unlock();
        LOAD_DEPTH_COMPLETE = 1;
    }

    void pubPathMsg()
    {
        sensor_msgs::msg::PointCloud point_cloud;
        sensor_msgs::msg::ChannelFloat32 inte, deci, azimuth_array;
        inte.name = "inte";
        deci.name = "deci";
        azimuth_array.name = "azimuth_array";

        for (const auto& point : opt_path_points)
        {
            geometry_msgs::msg::Point32 p;
            p.x = point.x;
            p.y = point.y;
            p.z = point.z;
            point_cloud.points.push_back(p);
        }

        for (const auto& azimuth : azimuths)
        {
            azimuth_array.values.push_back(static_cast<float>(azimuth));
        }
        
        for (const auto& knot : knots)
        {
            float integerPart = static_cast<float>(floor(knot));
            float decimalPart = static_cast<float>(knot - integerPart);
            inte.values.push_back(integerPart);
            deci.values.push_back(decimalPart);
        }

        point_cloud.channels.push_back(inte);
        point_cloud.channels.push_back(deci);
        point_cloud.channels.push_back(azimuth_array);

        pub_path_msg->publish(point_cloud);
        RCLCPP_INFO(this->get_logger(), "PUBLISHED path");
    }

    void lv2_loop()
    {
        int lv2_loop_times = 0;
        readParameters("./parameters.yaml");

        // ****************************** Init maps ******************************
        Mapping mapping;
        mapping.initMap();

        EdgeMapping EM(mapping);
        EM.initEdgeMap(point(0, 0, 1));
        
        SpaceMapping SM(mapping);
        {TimeConsumption TC("initSpaceMap");
        SM.initSpaceMap();}
        //SM.updateLocalMap();
        //SM.initSpaceMap(-10, -5, 0, 0.5, 40, 40, 6);

        rclcpp::Rate rate(10); // 10 Hz

        while (rclcpp::ok())
        {
            while (true)
            {
                if (!LOAD_DEPTH_COMPLETE || !LOAD_POSE_COMPLETE || new_pointcloud == 0)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
                else
                {
                    break;
                }
            }

            cout << "*****" << lv2_loop_times << "******" << endl;
            cout << R_wi << endl;
            cout << T_wi << endl;

            chrono::steady_clock::time_point t0 = chrono::steady_clock::now();

            // ****************************** Process depth image ******************************
            d_buf.lock();
            double min_time_gap = 99999;
            int min_time_gap_index = -1;
            for (int i = 0; i < depth_img_buf.size(); i++)
            {
                double time_depth = depth_img_buf[i]->header.stamp.sec + depth_img_buf[i]->header.stamp.nanosec * 1e-9;
                double _time_gap = abs(time_depth - stamp);
                if (_time_gap < min_time_gap)
                { 
                    min_time_gap = _time_gap;
                    min_time_gap_index = i;
                }
            }  
            
            
            {TimeConsumption TC("get depth img");
            calculate_depth_info(depth_img_buf[min_time_gap_index]);}
            
            d_buf.unlock();
            
            // ****************************** Grid map update ******************************
            mapping.moveMap();
            chrono::steady_clock::time_point t0_1 = chrono::steady_clock::now();
            mapping.updateMapFromNewObservation();
            chrono::steady_clock::time_point t0_2 = chrono::steady_clock::now();
            
            //mapping.mapping_test(); // TEST CODE
            mapping.creatDistArray();
            chrono::steady_clock::time_point t1 = chrono::steady_clock::now();
            chrono::duration<double> time_used_0_1 = chrono::duration_cast<chrono::duration<double>>( t0_2-t0_1 );
            chrono::duration<double> time_used_0_2 = chrono::duration_cast<chrono::duration<double>>( t1-t0_2 );
            cout<<"Phase 0_1 time cost = "<<time_used_0_1.count()<<" seconds. "<<endl;
            cout<<"Phase 0_2 time cost = "<<time_used_0_2.count()<<" seconds. "<<endl;

            mapping.writeMap();
            cout << "write map" << endl;

            // ****************************** Save RGB image ******************************
            m_buf.lock();
            for (int i = 0; i < rgb_img_buf.size(); i++)
            {
                double time_rgb = rgb_img_buf[i]->header.stamp.sec + rgb_img_buf[i]->header.stamp.nanosec * 1e-9;
                if (abs(time_rgb - stamp) < 0.1)
                {
                    cv::Mat rgb_image = getImageFromMsg(rgb_img_buf[i]);
                    string str = to_string(lv2_loop_times);
                    str = "./show/img_files/" + str + ".bmp";
                    cv::imwrite(str.c_str(), rgb_image);
                    break;
                }
            }
            m_buf.unlock();
            cout << "write img" << endl;

            
            // *************** Replanning check and erase tail paths *******************
            chrono::steady_clock::time_point t2 = chrono::steady_clock::now();

            bool prev_route_collide = opt_path_points.size() == 0 ||
                std::min({mapping.readGridInfoByPoint(opt_path_points[0], 1), mapping.readGridInfoByPoint(opt_path_points[1], 1), 
                mapping.readGridInfoByPoint(opt_path_points[2], 1), mapping.readGridInfoByPoint(opt_path_points[3], 1)}) < 30;
            int replanning_flag = TrajectoryPlanning::replanningCheck(this->get_clock()->now().seconds(), /*prev_route_collide*/1); //TEST FLAG = 1
            cout << "replanningCheck" << endl;
            /*if (opt_path_points.size() != 0 && 
                (target_point_seq[0] - opt_path_points[3] < 1.0 || target_point_seq[0] - point(T_wi[0], T_wi[1], T_wi[2]) < 1.0)) 
            {
                target_point_seq.erase(target_point_seq.begin());
                if (target_point_seq.size() == 0)
                {
                    break;
                }
            }*/

            // ****************************** Get end points ******************************
            point startPoint, startNextPoint, goalPoint, goalNextPoint;
            if (replanning_flag == 1)
            {
                startPoint = uav_position + point(0.02 * cos(uav_euler_angle[2]), 0.02 * sin(uav_euler_angle[2]), 0.0);
                startNextPoint = uav_position + point(0.32 * cos(uav_euler_angle[2]), 0.32 * sin(uav_euler_angle[2]), 0.0);
                goalPoint = target_point_seq[0];
                goalNextPoint = target_point_seq[0] + point(0.32, 0.0, 0.0);
            }
            else
            {
                startPoint = opt_path_points[2];
                startNextPoint = opt_path_points[3];
                goalPoint = target_point_seq[0];
                goalNextPoint = target_point_seq[0] + point(0.32, 0.0, 0.0);
            }

            vector<point> end_points = {startPoint, startNextPoint, goalPoint, goalNextPoint};

            EM.end_points = end_points;
            SM.end_points = end_points;

            cout << "EM begin" << endl;
            cout << "end points: " << endl;
            startPoint.print();
            startNextPoint.print();
            goalPoint.print();
            goalNextPoint.print();
            cout << "-----------" << endl;

            fileIO FileIO(lv2_loop_times);

            chrono::steady_clock::time_point t3 = chrono::steady_clock::now();
            
            // ****************************** Edge and space maps ******************************
            cout << "Edge and space maps Begin" << endl;
            cout << "sampled_grids_size: " << mapping.sampled_grids.size() << endl;
            chrono::steady_clock::time_point t4_0 = chrono::steady_clock::now();
            EM.samplePoints(mapping.sampled_grids);
            chrono::steady_clock::time_point t4_1 = chrono::steady_clock::now();
            EM.updateEdgeMap();
            chrono::steady_clock::time_point t4_2 = chrono::steady_clock::now();
            chrono::duration<double> time_used_4_1 = chrono::duration_cast<chrono::duration<double>>(t4_1 - t4_0);
            chrono::duration<double> time_used_4_2 = chrono::duration_cast<chrono::duration<double>>(t4_2 - t4_1);
            cout<<"Phase 4_1 time cost = "<<time_used_4_1.count()<<" seconds. "<<endl;
            cout<<"Phase 4_2 time cost = "<<time_used_4_2.count()<<" seconds. "<<endl;

            chrono::steady_clock::time_point t4 = chrono::steady_clock::now();

            SM.updateLocalMap();
            SM.updateSpaceMap(EM.connect_pairs, EM.disconnect_pairs);
            SM.findSpacePath(startNextPoint, goalPoint);
            SM.findLocalGoal();
            cout << "--- local goal--- " << endl;
            SM.local_goal.print();
            cout << "-----------------"  << endl;

            chrono::steady_clock::time_point t5 = chrono::steady_clock::now();

            point local_goal = EM.findLocalGoal(SM.global_path);
            cout << "LGOAL" << lv2_loop_times << endl;
            local_goal.print();
            EM.findLocalPath(startNextPoint, local_goal); // the second parameter cab be set as SM.local_goal
            EM.local_path.insert(EM.local_path.begin(), startPoint);
            //EM.local_path.push_back(goalNextPoint);
            EM.local_path.push_back(local_goal + (goalNextPoint + (-local_goal)).normalize()*0.3);

            chrono::steady_clock::time_point t6 = chrono::steady_clock::now();

            FileIO.addVectors(EM.write());
            FileIO.addVectors(SM.write());

            // ****************************** Path planning ******************************
            cout << "Path Planning Begin" << endl;
            PathPlanning path_planning(mapping);
            path_planning.planning(EM.local_path);
            
            FileIO.addVectors(path_planning.write());

            chrono::steady_clock::time_point t7 = chrono::steady_clock::now();

            // ****************************** Trajectory planning ******************************
            cout << "Trajectory Planning Begin" << endl;
            TrajectoryPlanning TP;
            TP.optimization();
            TP.anglesGeneration(replanning_flag);
            TP.bezierGeneration(replanning_flag);

            FileIO.addVectors(TP.write());

            FileIO.writeVectorsSequential();

            pubPathMsg();
            
            chrono::steady_clock::time_point t8 = chrono::steady_clock::now();
            
            chrono::duration<double> time_used_1 = chrono::duration_cast<chrono::duration<double>>( t1-t0 );
            chrono::duration<double> time_used_2 = chrono::duration_cast<chrono::duration<double>>( t2-t1 );
            chrono::duration<double> time_used_3 = chrono::duration_cast<chrono::duration<double>>( t3-t2 );
            chrono::duration<double> time_used_4 = chrono::duration_cast<chrono::duration<double>>( t4-t3 );
            chrono::duration<double> time_used_5 = chrono::duration_cast<chrono::duration<double>>( t5-t4 );
            chrono::duration<double> time_used_6 = chrono::duration_cast<chrono::duration<double>>( t6-t5 );
            chrono::duration<double> time_used_7 = chrono::duration_cast<chrono::duration<double>>( t7-t6 );
            chrono::duration<double> time_used_8 = chrono::duration_cast<chrono::duration<double>>( t8-t7 );

            
            cout<<"Phase 1 time cost = "<<time_used_1.count()<<" seconds. "<<endl;
            cout<<"Phase 2 time cost = "<<time_used_2.count()<<" seconds. "<<endl;
            cout<<"Phase 3 time cost = "<<time_used_3.count()<<" seconds. "<<endl;
            cout<<"Phase 4 time cost = "<<time_used_4.count()<<" seconds. "<<endl;
            cout<<"Phase 5 time cost = "<<time_used_5.count()<<" seconds. "<<endl;
            cout<<"Phase 6 time cost = "<<time_used_6.count()<<" seconds. "<<endl;
            cout<<"Phase 7 time cost = "<<time_used_7.count()<<" seconds. "<<endl;
            cout<<"Phase 8 time cost = "<<time_used_8.count()<<" seconds. "<<endl;

        
            lv2_loop_times++;
            new_pointcloud = 0;
            
            
            cout << "Real time: " << rate.sleep() << endl;
        }
        cout << "REACH GOAL EXIT" << endl;
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LV2Node>());
    rclcpp::shutdown();
    return 0;
}