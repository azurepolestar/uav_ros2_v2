#pragma once
/*
//A*算法对象类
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
	int x, y, z; //点坐标，这里为了方便按照C++的数组来计算，x代表横排，y代表竖列
	int F, G, H; //F=G+H
	Point *parent; //parent的坐标，这里没有用指针，从而简化代码
	Point(int _x, int _y, int _z):x(_x), y(_y), z(_z), F(0), G(0), H(0), parent(NULL)  //变量初始化
	{
	}
};
 
 
class Astar
{
public:
	std::list<Point *> GetPath(Point &startPoint,Point &endPoint,bool isIgnoreCorner);
	Mapping mapping;
	void write();
 
private:
	Point *findPath(Point &startPoint,Point &endPoint,bool isIgnoreCorner);
	std::vector<Point *> getSurroundPoints(Point *p_int,bool isIgnoreCorner);
	bool isCanreach(Point *p_int,Point *target,bool isIgnoreCorner); //判断某点是否可以用于下一步判断
	Point *isInList(std::list<Point *> &list,Point *p_int); //判断开启/关闭列表中是否包含某点
	Point *getLeastFpoint(); //从开启列表中返回F值最小的节点
	//计算FGH值
	int calcG(Point *temp_start,Point *p_int);
	int calcH(Point *p_int,Point *end);
	int calcF(Point *p_int);
	std::list<Point *> openList;  //开启列表
	std::list<Point *> closeList; //关闭列表
};