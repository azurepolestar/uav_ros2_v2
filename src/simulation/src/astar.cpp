#include <math.h>
#include "astar.h"
 
int Astar::calcG(Point *temp_start,Point *p_int)
{
    int state = abs(p_int->x-temp_start->x) + abs(p_int->y-temp_start->y) + abs(p_int->z-temp_start->z);
	int extraG = 0;
    if (state == 1) extraG = kCost1;
    else if (state == 2) extraG = kCost2;
    else if (state == 3) extraG = kCost3;
    
	int parentG = p_int->parent == NULL ? 0 : p_int->parent->G; //如果是初始节点，则其父节点是空
	return parentG + extraG;
}
 
int Astar::calcH(Point *p_int,Point *end)
{
	//用简单的欧几里得距离计算H，这个H的计算是关键，还有很多算法，没深入研究^_^
	return sqrt((double)(end->x-p_int->x) * (double)(end->x-p_int->x)
                    + (double)(end->y-p_int->y)*(double)(end->y-p_int->y)
                    + (double)(end->z-p_int->z)*(double)(end->z-p_int->z)) * kCost1;
}
 
int Astar::calcF(Point *p_int)
{
	return p_int->G + p_int->H;
}
 
Point *Astar::getLeastFpoint()
{
	if(!openList.empty())
	{
		auto resPoint=openList.front();
		for(auto &p_int:openList)
			if(p_int->F<resPoint->F)
				resPoint=p_int;
		return resPoint;
	}
	return NULL;
}
 
Point *Astar::findPath(Point &startPoint,Point &endPoint,bool isIgnoreCorner)
{
	openList.push_back(new Point(startPoint.x, startPoint.y, startPoint.z)); //置入起点,拷贝开辟一个节点，内外隔离
	while(!openList.empty())
	{
		auto curPoint=getLeastFpoint(); //找到F值最小的点
		openList.remove(curPoint); //从开启列表中删除
		closeList.push_back(curPoint); //放到关闭列表
		//1,找到当前周围八个格中可以通过的格子
		auto surroundPoints=getSurroundPoints(curPoint,isIgnoreCorner);
		for(auto &target:surroundPoints)
		{
			//2,对某一个格子，如果它不在开启列表中，加入到开启列表，设置当前格为其父节点，计算F G H
			if(!isInList(openList,target))
			{
				target->parent=curPoint;
 
				target->G=calcG(curPoint,target);
				target->H=calcH(target,&endPoint);
				target->F=calcF(target);
 
				openList.push_back(target);
			}
			//3，对某一个格子，它在开启列表中，计算G值, 如果比原来的大, 就什么都不做, 否则设置它的父节点为当前点,并更新G和F
			else
			{
				int tempG=calcG(curPoint,target);
				if(tempG<target->G)
				{
					target->parent=curPoint;
 
					target->G=tempG;
					target->F=calcF(target);
				}
			}
			Point *resPoint=isInList(openList,&endPoint);
			if(resPoint)
				return resPoint; //返回列表里的节点指针，不要用原来传入的endp_int指针，因为发生了深拷贝
		}
	}
 
	return NULL;
}
 
std::list<Point *> Astar::GetPath(Point &startPoint,Point &endPoint,bool isIgnoreCorner)
{
	Point *result=findPath(startPoint,endPoint,isIgnoreCorner);
	std::list<Point *> path;
	//返回路径，如果没找到路径，返回空链表
	while(result)
	{
		path.push_front(result);
		result=result->parent;
	}
 
    // 清空临时开闭列表，防止重复执行GetPath导致结果异常
    //openList.clear();
	//closeList.clear();
 
	return path;
}
 
Point *Astar::isInList(std::list<Point *> &list,Point *p_int) 
{
	//判断某个节点是否在列表中，这里不能比较指针，因为每次加入列表是新开辟的节点，只能比较坐标
	for(auto p:list)
		if(p->x==p_int->x&&p->y==p_int->y&&p->z==p_int->z)
			return p;
	return NULL;
}
 
bool Astar::isCanreach(Point *p_int,Point *target,bool isIgnoreCorner)
{
	point p(double(p_int->x) * 0.1, double(p_int->y) * 0.1, double(p_int->z) * 0.1);
	if ((mapping.inMap(p + (-mapping.base_coordinate)) == 0)
		|| mapping.readGridInfoByPoint(p, 1) < 0.2 * 100
		|| target->x==p_int->x&&target->y==p_int->y&&target->z==p_int->z
		|| isInList(closeList,target))
		return false;
	/*if(target->x<0||target->x>maze.size()-1
		||target->y<0||target->y>maze[0].size()-1
        ||target->z<0||target->z>maze[0].size()-1
		||maze[target->x][target->y][target->z]==1
		||target->x==p_int->x&&target->y==p_int->y&&target->z==p_int->z
		||isInList(closeList,target)) //如果点与当前节点重合、超出地图、是障碍物、或者在关闭列表中，返回false
		return false;
	else
	{
		if(abs(p_int->x-target->x)+abs(p_int->y-target->y)==1) //非斜角可以
			return true;
		else
		{
			//斜对角要判断是否绊住
			if(maze[p_int->x][target->y]==0&&maze[target->x][p_int->y]==0)
				return true;
			else
				return isIgnoreCorner;
		}
	}*/
    return true;
}
 
std::vector<Point *> Astar::getSurroundPoints(Point *p_int,bool isIgnoreCorner)
{
	std::vector<Point *> surroundPoints;
 
	for(int x=p_int->x-1;x<=p_int->x+1;x++)
		for(int y=p_int->y-1;y<=p_int->y+1;y++)
            for(int z=p_int->z-1;z<=p_int->z+1;z++)
			    if(isCanreach(p_int,new Point(x, y, z),isIgnoreCorner))
			    	surroundPoints.push_back(new Point(x, y, z));
	
	return surroundPoints;
}

void Astar::write()
{
	fileIO FileIO(0);

	vector<vector<point>> output_data;
	vector<point> output_open_list;
	vector<point> output_close_list;
	vector<point> output_path;

	for(auto &p_int:openList)
	{
        output_open_list.push_back(point(double(p_int->x) * 0.1, double(p_int->y) * 0.1, double(p_int->z) * 0.1));
    }
	for(auto &p_int:closeList)
	{
		output_close_list.push_back(point(double(p_int->x) * 0.1, double(p_int->y) * 0.1, double(p_int->z) * 0.1));
    }
	output_path = path_points;

	output_data.push_back(output_open_list);
	output_data.push_back(output_close_list);
	output_data.push_back(output_path);

	output_data.push_back(opt_path_points);

	FileIO.addVectors(output_data);
	FileIO.writeVectorsSequential();

	cout << "OPENLIST: " << openList.size() << endl;
	cout << "CLOSELIST: " << closeList.size() << endl;
}