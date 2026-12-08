#include <iostream>
#include <vector>
#include <cmath>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <list>
#include <stdio.h>
#include "rrt.h"

#define pi 3.1415926

using namespace std;
using namespace cv;

double replann_flag = 0;

RRT::RRT(float _stepSize, int _goal_sample_rate = 5)
    : stepSize(_stepSize), goal_sample_rate(_goal_sample_rate),
      goal_gen(goal_rd()), goal_dis(uniform_int_distribution<int>(0, 100)),
      area_gen_x(area_rd_x()), area_dis_x(uniform_real_distribution<float>(-1, 1)),
      area_gen_y(area_rd_y()), area_dis_y(uniform_real_distribution<float>(-1, 1)),
      area_gen_z(area_rd_z()), area_dis_z(uniform_real_distribution<float>(-1, 1))
      {}

node* RRT::getNearestNode(point random_point) {
    int minID = -1;
    float minDistance = numeric_limits<float>::max(); // 编译器允许的float类型的最大值

    // 找到和随机位置距离最小的节点
    for (int i = 0; i < nodeList.size(); i++) {
        // 在这里距离不需要开根号
        float distance = *(nodeList[i]) - random_point;
        if (distance < minDistance && distance > 0.2) //!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
        {
            minDistance = distance;
            minID = i;    
        }
    }
    if (minID == -1)
        return NULL;
    else
        return nodeList[minID];
}

bool RRT::restrainCheck(point p)
{
    if ((R_x == 1 && (R_x_min > p.x || R_x_max < p.x))
        || (R_y == 1 && (R_y_min > p.y || R_y_max < p.y))
        || (R_z == 1 && (R_z_min > p.z || R_z_max < p.z)))
        return false;
    else
        return true;
}

bool RRT::collisionTest(node * p1, node * p2) {
    double total_length = *p2 - *p1;
    int segments = int(total_length/0.05) + 1;
    point dist_per_seg((p2->x - p1->x)/segments, (p2->y - p1->y)/segments, (p2->z - p1->z)/segments);
    for (int i = 0; i <= segments; i++)
    {
        point p(p1->x + dist_per_seg.x*i, p1->y + dist_per_seg.y*i, p1->z + dist_per_seg.z*i);
        if (mapping.inMap(p + (-mapping.base_coordinate)) == 0) continue;
        auto [_sub_map, x, y, z] = mapping.point2Grid(p + (-mapping.base_coordinate));
        if (_sub_map->dist2obj[x][y][z] < 40 || restrainCheck(p) == false)
        {
            //cout << "COLLISION" << endl;
            return false;
        }

        //if (p1->x > 1.5 || p1->x < -1.5 || p1->z > 1.5 || p1->z < -1.5)
        //    return false;
    }
    return true;
}

void RRT::planning() {
    // RRT
    int sample_times = 0;
    vector<node*>().swap(nodeList);
    nodeList.push_back(startNode);

    // Approaching detection
    // STOP
    /******************************/

    while (1) {
        // 生成一个随机位置
        sample_times ++;

        if (sample_times > 10000 || nodeList.size() > 40000)
        {
            // STOP
            cout << "error stop (total samples)" << endl;
            cout << "node list size:" << nodeList.size() << endl;
            //sleep(100000);
            return;
        }

        point random_point(0, 0, 0); 
        double total_x = 0, total_y = 0, total_z = 0;
        double max_x = 0, min_x = 0, max_y = 0, min_y = 0, max_z = 0, min_z = 0;
        for (int n = 0; n < nodeList.size(); n++)
        {
            total_x += nodeList[n]->x;
            total_y += nodeList[n]->y;
            total_z += nodeList[n]->z;
            if (nodeList[n]->x > max_x) max_x = nodeList[n]->x;
            if (nodeList[n]->x < min_x) min_x = nodeList[n]->x;
            if (nodeList[n]->y > max_y) max_y = nodeList[n]->y;
            if (nodeList[n]->y < min_y) min_y = nodeList[n]->y;
            if (nodeList[n]->z > max_z) max_z = nodeList[n]->z;
            if (nodeList[n]->z < min_z) min_z = nodeList[n]->z;
        }
        point center_sample(total_x/nodeList.size(), total_y/nodeList.size(), total_z/nodeList.size());
        double max_dist = max({max_x - min_x, max_y - min_y, max_z - min_z});
        if (goal_dis(goal_gen) > goal_sample_rate) { // 这里可以优化成直接用节点来表示
            float randX = area_dis_x(area_gen_x);
            float randY = area_dis_y(area_gen_y);
            float randZ = area_dis_z(area_gen_z);
            random_point.x = randX * (max_dist*1.2 + 2.0*stepSize) + center_sample.x;
            random_point.y = randY * (max_dist*1.2 + 2.0*stepSize) + center_sample.y;
            random_point.z = randZ * (max_dist*1.2 + 2.0*stepSize) + center_sample.z;
        }
        else { // 找到了目标,将目标位置保存
            random_point.x = goalNode->x;
            random_point.y = goalNode->y;
            random_point.z = goalNode->z;
        }
        
        /*if (goal_dis(goal_gen) > goal_sample_rate) { // 这里可以优化成直接用节点来表示
            float randX = area_dis_x(area_gen_x);
            float randY = area_dis_y(area_gen_y);
            float randZ = area_dis_z(area_gen_z);
            random_point.x = randX * 10.0;
            random_point.y = randY * 10.0;
            random_point.z = randZ * 10.0;
        }
        else { // 找到了目标,将目标位置保存
            random_point.x = goalNode->x;
            random_point.y = goalNode->y;
            random_point.z = goalNode->z;
        }*/

        // 找到和新生成随机节点距离最近的节点
        node* nearestNode = getNearestNode(random_point);
        if (nearestNode == NULL)
        {
            continue;
        }

        // 利用反正切计算角度,然后利用角度和步长计算新坐标

        double rate_factor = stepSize / (random_point - *nearestNode);
        double dx = (random_point.x - nearestNode->x) * rate_factor;
        double dy = (random_point.y - nearestNode->y) * rate_factor;
        double dz = (random_point.z - nearestNode->z) * rate_factor;
        
        node* newNode = new node(nearestNode->x + dx, nearestNode->y + dy, nearestNode->z + dz);
        newNode->parent = nearestNode;

        if (collisionTest(newNode, nearestNode) == 0) continue;

        newNode->cost = newNode->parent->cost + (*newNode - *(newNode->parent));

        pair<node*, double> node_in_circle;
        vector <pair<node*, double>> nodes_in_circle; // nodelist address, distance
        
        for (int i = 0; i < nodeList.size(); i++) //search nodes in the circle in the tree and find potenial parent nodes
        {
            double distance = *newNode - *nodeList[i];
            if (distance < STAR_RADIUS)
            {
                node_in_circle = make_pair(nodeList[i], distance);
                nodes_in_circle.push_back(node_in_circle);
            }
        }

        for (int i = 0; i < nodes_in_circle.size(); i++)
        {
            if (nodes_in_circle[i].first->cost + nodes_in_circle[i].second < newNode->cost)
            {
                
                if (collisionTest(newNode, nodes_in_circle[i].first))
                {
                    newNode->parent = nodes_in_circle[i].first;
                    newNode->cost = newNode->parent->cost + (*newNode - *(newNode->parent));
                }
            }
        }
        //if rrt
       // nodeList.push_back(newNode);

        /*cout << "NewNode ";
        newNode->print();
        break;*/

        double new_path_length = newNode->cost - newNode->parent->cost;
        int segments_num = new_path_length / stepSize;
        
        if (segments_num < 2)
            nodeList.push_back(newNode);
        else
        {
            node *newNode_parent = newNode->parent;
            node *tempNode = newNode->parent;
            double dcost = new_path_length;
            double per_x = (newNode->x - newNode->parent->x)/segments_num;
            double per_y = (newNode->y - newNode->parent->y)/segments_num;
            double per_z = (newNode->z - newNode->parent->z)/segments_num;
            double per_cost = dcost / segments_num;
            for (int i = 1; i <= segments_num; i++)
            {
                node *intersect_node = new node(newNode_parent->x + per_x*i, newNode_parent->y + per_y*i, newNode_parent->z + per_z*i);
                intersect_node->cost = newNode_parent->cost + per_cost*i;
                intersect_node->parent = tempNode;
                nodeList.push_back(intersect_node);
                tempNode = intersect_node;
            }
        }
        //cout << newNode->x << " " << newNode->y <<endl;

        if (*newNode - *goalNode <= stepSize*2.0)
        {
            cout << "The path has been found!" << endl;
            cout << "Total sample points: " << sample_times << endl;
            cout << "Total nodes: " << nodeList.size() << endl;
            break;
        }
    }

    vector<point>().swap(opt_path);
    opt_path.insert(opt_path.begin(), point(goalNode->x, goalNode->y, goalNode->z));
    node* tmpNode = nodeList.back();

    while (tmpNode->parent != nullptr) {
        tmpNode = tmpNode->parent;
        opt_path.insert(opt_path.begin(), point(tmpNode->x, tmpNode->y, tmpNode->z));
    }
}

void RRT::getInitialPath(node* _startNode, node* _goalNode)
{
    startNode = _startNode;
    goalNode = _goalNode;
    planning();
    
    //cout << "************************************PATH**************************************" << endl;
    vector<point>().swap(path_points);
    for (auto it = opt_path.begin(); it != opt_path.end(); it++) 
    {
        point _path_point(it->x, it->y, it->z);
        path_points.push_back(_path_point);
        cout << "(" << it->x << ", " << it->y << ", " << it->z << ")" << endl;
    }
}

void RRT::write()
{
    fileIO FileIO(0);

	vector<vector<point>> output_data;
	vector<point> output_samples;
	vector<point> output_path;

	for(auto& p : nodeList)
	{
        output_samples.push_back(point(p->x, p->y, p->z));
    }
	output_path = path_points;

	output_data.push_back(output_samples);
	output_data.push_back(output_path);

    output_data.push_back(opt_path_points);

	FileIO.addVectors(output_data);
	FileIO.writeVectorsSequential();

    cout << "sample_size: " << output_samples.size() << endl;
    cout << "path_size: " << output_path.size() << endl;
}