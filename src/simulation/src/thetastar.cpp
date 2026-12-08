#include <math.h>
#include <algorithm>
#include "thetastar.h"

// 计算G值 - Theta*的关键：如果两点间有视线，使用直线距离
int ThetaStar::calcG(Point *start, Point *current, Point *p_int)
{
    // 如果当前点的父节点存在且与p_int有视线，尝试直接连接
    if (current->parent != NULL && lineOfSight(current->parent, p_int))
    {
        // 从父节点直接到p_int的直线距离
        int dx = abs(p_int->x - current->parent->x);
        int dy = abs(p_int->y - current->parent->y);
        int dz = abs(p_int->z - current->parent->z);
        
        // 计算直线距离（欧几里得距离）
        double straightDist = sqrt(dx*dx + dy*dy + dz*dz);
        int straightCost = (int)(straightDist * kCost1);
        
        // 返回父节点的G值加上直线代价
        return current->parent->G + straightCost;
    }
    else
    {
        // 否则使用标准A*的G值计算
        int state = abs(p_int->x - current->x) + abs(p_int->y - current->y) + abs(p_int->z - current->z);
        int extraG = 0;
        if (state == 1) extraG = kCost1;
        else if (state == 2) extraG = kCost2;
        else if (state == 3) extraG = kCost3;
        
        return current->G + extraG;
    }
}

int ThetaStar::calcH(Point *p_int, Point *end)
{
    // 欧几里得距离
    return sqrt((double)(end->x - p_int->x) * (end->x - p_int->x) +
                (double)(end->y - p_int->y) * (end->y - p_int->y) +
                (double)(end->z - p_int->z) * (end->z - p_int->z)) * kCost1;
}

int ThetaStar::calcF(Point *p_int)
{
    return p_int->G + p_int->H;
}

Point *ThetaStar::getLeastFpoint()
{
    if(!openList.empty())
    {
        auto resPoint = openList.front();
        for(auto &p_int : openList)
            if(p_int->F < resPoint->F)
                resPoint = p_int;
        return resPoint;
    }
    return NULL;
}

// 视线检查 - Theta*的核心
bool ThetaStar::lineOfSight(Point *p1, Point *p2)
{
    int x1 = p1->x, y1 = p1->y, z1 = p1->z;
    int x2 = p2->x, y2 = p2->y, z2 = p2->z;
    
    int dx = abs(x2 - x1);
    int dy = abs(y2 - y1);
    int dz = abs(z2 - z1);
    
    int sx = (x1 < x2) ? 1 : -1;
    int sy = (y1 < y2) ? 1 : -1;
    int sz = (z1 < z2) ? 1 : -1;
    
    // 使用3D Bresenham算法检查直线上的所有点
    if (dx >= dy && dx >= dz)
    {
        int err1 = 2 * dy - dx;
        int err2 = 2 * dz - dx;
        for (int i = 0; i < dx; i++)
        {
            // 检查当前点是否可达
            point p(double(x1) * 0.1, double(y1) * 0.1, double(z1) * 0.1);
            if ((mapping.inMap(p + (-mapping.base_coordinate)) == 0) ||
                mapping.readGridInfoByPoint(p, 1) < 0.3 * 100)
                return false;
                
            if (err1 > 0)
            {
                y1 += sy;
                err1 -= 2 * dx;
            }
            if (err2 > 0)
            {
                z1 += sz;
                err2 -= 2 * dx;
            }
            err1 += 2 * dy;
            err2 += 2 * dz;
            x1 += sx;
        }
    }
    else if (dy >= dx && dy >= dz)
    {
        int err1 = 2 * dx - dy;
        int err2 = 2 * dz - dy;
        for (int i = 0; i < dy; i++)
        {
            point p(double(x1) * 0.1, double(y1) * 0.1, double(z1) * 0.1);
            if ((mapping.inMap(p + (-mapping.base_coordinate)) == 0) ||
                mapping.readGridInfoByPoint(p, 1) < 0.3 * 100)
                return false;
                
            if (err1 > 0)
            {
                x1 += sx;
                err1 -= 2 * dy;
            }
            if (err2 > 0)
            {
                z1 += sz;
                err2 -= 2 * dy;
            }
            err1 += 2 * dx;
            err2 += 2 * dz;
            y1 += sy;
        }
    }
    else
    {
        int err1 = 2 * dx - dz;
        int err2 = 2 * dy - dz;
        for (int i = 0; i < dz; i++)
        {
            point p(double(x1) * 0.1, double(y1) * 0.1, double(z1) * 0.1);
            if ((mapping.inMap(p + (-mapping.base_coordinate)) == 0) ||
                mapping.readGridInfoByPoint(p, 1) < 0.3 * 100)
                return false;
                
            if (err1 > 0)
            {
                x1 += sx;
                err1 -= 2 * dz;
            }
            if (err2 > 0)
            {
                y1 += sy;
                err2 -= 2 * dz;
            }
            err1 += 2 * dx;
            err2 += 2 * dy;
            z1 += sz;
        }
    }
    
    return true;
}

Point *ThetaStar::findPath(Point &startPoint, Point &endPoint, bool isIgnoreCorner)
{
    openList.push_back(new Point(startPoint.x, startPoint.y, startPoint.z));
    
    while(!openList.empty())
    {
        auto curPoint = getLeastFpoint();
        openList.remove(curPoint);
        closeList.push_back(curPoint);
        
        auto surroundPoints = getSurroundPoints(curPoint, isIgnoreCorner);
        
        for(auto &target : surroundPoints)
        {
            if(!isInList(openList, target))
            {
                // Theta*的关键：尝试连接target到curPoint的父节点
                if(curPoint->parent != NULL && lineOfSight(curPoint->parent, target))
                {
                    target->parent = curPoint->parent;
                    target->G = calcG(&startPoint, curPoint->parent, target);
                }
                else
                {
                    target->parent = curPoint;
                    target->G = calcG(&startPoint, curPoint, target);
                }
                
                target->H = calcH(target, &endPoint);
                target->F = calcF(target);
                openList.push_back(target);
            }
            else
            {
                // 检查是否可以通过更优的路径
                int tempG = calcG(&startPoint, curPoint, target);
                if(tempG < target->G)
                {
                    target->parent = curPoint;
                    target->G = tempG;
                    target->F = calcF(target);
                }
                else if(curPoint->parent != NULL && lineOfSight(curPoint->parent, target))
                {
                    int newG = calcG(&startPoint, curPoint->parent, target);
                    if(newG < target->G)
                    {
                        target->parent = curPoint->parent;
                        target->G = newG;
                        target->F = calcF(target);
                    }
                }
            }
            
            Point *resPoint = isInList(openList, &endPoint);
            if(resPoint)
                return resPoint;
        }
    }
    
    return NULL;
}

std::list<Point *> ThetaStar::GetPath(Point &startPoint, Point &endPoint, bool isIgnoreCorner)
{
    Point *result = findPath(startPoint, endPoint, isIgnoreCorner);
    std::list<Point *> path;
    
    while(result)
    {
        path.push_front(result);
        result = result->parent;
    }
    
    return path;
}

Point *ThetaStar::isInList(std::list<Point *> &list, Point *p_int)
{
    for(auto p : list)
        if(p->x == p_int->x && p->y == p_int->y && p->z == p_int->z)
            return p;
    return NULL;
}

bool ThetaStar::isCanreach(Point *p_int, Point *target, bool isIgnoreCorner)
{
    point p(double(p_int->x) * 0.1, double(p_int->y) * 0.1, double(p_int->z) * 0.1);
    if ((mapping.inMap(p + (-mapping.base_coordinate)) == 0)
        || mapping.readGridInfoByPoint(p, 1) < 0.3 * 100
        || target->x == p_int->x && target->y == p_int->y && target->z == p_int->z
        || isInList(closeList, target))
        return false;
    
    return true;
}

std::vector<Point *> ThetaStar::getSurroundPoints(Point *p_int, bool isIgnoreCorner)
{
    std::vector<Point *> surroundPoints;
    
    // 26邻域（三维）
    for(int x = p_int->x - 1; x <= p_int->x + 1; x++)
        for(int y = p_int->y - 1; y <= p_int->y + 1; y++)
            for(int z = p_int->z - 1; z <= p_int->z + 1; z++)
                if(isCanreach(p_int, new Point(x, y, z), isIgnoreCorner))
                    surroundPoints.push_back(new Point(x, y, z));
    
    return surroundPoints;
}

void ThetaStar::write()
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