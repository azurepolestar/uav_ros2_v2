#pragma once
/*
// LazyTheta*算法对象类
*/
#include <vector>
#include <list>
#include "../../lv2/src/parameters.h"
#include "../../lv2/src/mapping.h"
#include "../../lv2/src/file_IO.h"

const int kCost1=10; //直移一格消耗
const int kCost2=14; //斜移一格消耗
const int kCost3=17;

struct Point
{
    int x, y, z; //点坐标
    int F, G, H; //F=G+H
    Point *parent; //parent的坐标
    Point(int _x, int _y, int _z):x(_x), y(_y), z(_z), F(0), G(0), H(0), parent(NULL)
    {
    }
};

class LazyThetaStar
{
public:
    std::list<Point *> GetPath(Point &startPoint, Point &endPoint, bool isIgnoreCorner);
    Mapping mapping;
    void write();
    
private:
    Point *findPath(Point &startPoint, Point &endPoint, bool isIgnoreCorner);
    std::vector<Point *> getSurroundPoints(Point *p_int, bool isIgnoreCorner);
    
    // Lazy Theta* 核心函数
    bool lineOfSight(Point *p1, Point *p2);
    void updateVertex(Point *current, Point *neighbor, Point &endPoint);
    bool hasLineOfSight(Point *p1, Point *p2); // 视线检查
    
    bool isCanreach(Point *p_int, Point *target, bool isIgnoreCorner);
    Point *isInList(std::list<Point *> &list, Point *p_int);
    Point *getLeastFpoint();
    
    // 计算函数
    int calcG(Point *start, Point *current, Point *p_int);
    int calcH(Point *p_int, Point *end);
    int calcF(Point *p_int);
    
    std::list<Point *> openList;
    std::list<Point *> closeList;
};