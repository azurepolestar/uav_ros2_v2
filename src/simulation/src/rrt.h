#include <iostream>
#include <random>
#include "../../lv2/src/parameters.h"
#include "../../lv2/src/mapping.h"
#include "../../lv2/src/file_IO.h"

class node : public point
{
public:
    node* parent;              // 父节点
    double cost = 0;
    node(double _x, double _y, double _z) : point(_x, _y, _z), parent(nullptr) {}
};

class rrt_point : public point
{
    public:
    int id_line = -1;
    double distance = -1;
    rrt_point(double _x, double _y, double _z) : point(_x, _y, _z) {}
};

class RRT {
public:

    double STAR_RADIUS = 3;

    node *startNode, *goalNode;        // 起始节点和目标节点
    vector<node*> nodeList;             // 
    vector<point> opt_path;
    float stepSize;                     // 步长

    int goal_sample_rate;

    double mu_x, sigma_x;
    double mu_y, sigma_y;

    Mapping mapping;

    random_device goal_rd;
    mt19937 goal_gen;
    uniform_int_distribution<int> goal_dis;

    random_device area_rd_x, area_rd_y, area_rd_z;
    mt19937 area_gen_x, area_gen_y, area_gen_z;
    uniform_real_distribution<float> area_dis_x, area_dis_y, area_dis_z;

    int R_x, R_y, R_z = 0;
    double R_x_max, R_x_min;
    double R_y_max, R_y_min;
    double R_z_max, R_z_min;

    RRT(float, int);
    node* getNearestNode(point);
    bool restrainCheck(point);
    bool collisionTest(node *, node *);
    void planning();
    void getInitialPath(node*, node*);

    void write();
};