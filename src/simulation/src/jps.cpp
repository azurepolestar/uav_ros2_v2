#include <math.h>
#include <algorithm>
#include <iostream>
#include "jps.h"

using namespace std;

// 计算两点间的直线距离代价
double straightLineCost(Point *p1, Point *p2) {
    int dx = abs(p2->x - p1->x);
    int dy = abs(p2->y - p1->y);
    int dz = abs(p2->z - p1->z);
    
    // 欧几里得距离
    return sqrt(dx*dx + dy*dy + dz*dz) * kCost1;
}

// 计算G值 - Lazy Theta*的关键：延迟视线检查
int LazyThetaStar::calcG(Point *start, Point *current, Point *p_int)
{
    // Lazy Theta*: 延迟视线检查，在updateVertex中处理
    // 这里先使用标准A*的G值计算
    int state = abs(p_int->x - current->x) + abs(p_int->y - current->y) + abs(p_int->z - current->z);
    int extraG = 0;
    if (state == 1) extraG = kCost1;
    else if (state == 2) extraG = kCost2;
    else if (state == 3) extraG = kCost3;
    
    return current->G + extraG;
}

int LazyThetaStar::calcH(Point *p_int, Point *end)
{
    // 欧几里得距离
    int dx = end->x - p_int->x;
    int dy = end->y - p_int->y;
    int dz = end->z - p_int->z;
    return sqrt(dx*dx + dy*dy + dz*dz) * kCost1;
}

int LazyThetaStar::calcF(Point *p_int)
{
    return p_int->G + p_int->H;
}

Point *LazyThetaStar::getLeastFpoint()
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

// 视线检查 - 使用3D Bresenham算法
bool LazyThetaStar::lineOfSight(Point *p1, Point *p2)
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
    
    // 检查终点
    point p_end(double(x2) * 0.1, double(y2) * 0.1, double(z2) * 0.1);
    if ((mapping.inMap(p_end + (-mapping.base_coordinate)) == 0) ||
        mapping.readGridInfoByPoint(p_end, 1) < 0.3 * 100)
        return false;
    
    return true;
}

// Lazy Theta* 核心：延迟视线检查
bool LazyThetaStar::hasLineOfSight(Point *p1, Point *p2)
{
    return lineOfSight(p1, p2);
}

// Lazy Theta* 核心：更新顶点
void LazyThetaStar::updateVertex(Point *current, Point *neighbor, Point &endPoint)
{
    // 如果当前节点有父节点，并且从父节点到邻居有视线
    if (current->parent != NULL && hasLineOfSight(current->parent, neighbor))
    {
        // 计算通过当前节点父节点的G值
        double newG = current->parent->G + straightLineCost(current->parent, neighbor);
        
        if (newG < neighbor->G)
        {
            neighbor->G = newG;
            neighbor->parent = current->parent;
            neighbor->F = neighbor->G + neighbor->H;
        }
    }
    else
    {
        // 否则，使用标准A*的更新方式
        double newG = current->G + straightLineCost(current, neighbor);
        
        if (newG < neighbor->G)
        {
            neighbor->G = newG;
            neighbor->parent = current;
            neighbor->F = neighbor->G + neighbor->H;
        }
    }
}

Point *LazyThetaStar::findPath(Point &startPoint, Point &endPoint, bool isIgnoreCorner)
{
    cout << "LazyThetaStar: Starting path search from (" << startPoint.x << "," << startPoint.y << "," << startPoint.z 
         << ") to (" << endPoint.x << "," << endPoint.y << "," << endPoint.z << ")" << endl;
    
    // 检查起点和终点是否可到达
    if (!isCanreach(&startPoint, &startPoint, isIgnoreCorner)) {
        cout << "ERROR: Start point is not walkable!" << endl;
        return NULL;
    }
    
    if (!isCanreach(&endPoint, &endPoint, isIgnoreCorner)) {
        cout << "ERROR: End point is not walkable!" << endl;
        return NULL;
    }
    
    Point* startNode = new Point(startPoint.x, startPoint.y, startPoint.z);
    startNode->G = 0;
    startNode->H = calcH(startNode, &endPoint);
    startNode->F = calcF(startNode);
    openList.push_back(startNode);
    
    int iteration = 0;
    int max_iterations = 10000;  // 防止无限循环
    
    while(!openList.empty() && iteration < max_iterations)
    {
        iteration++;
        
        auto curPoint = getLeastFpoint();
        
        // 检查是否到达终点
        if (curPoint->x == endPoint.x && curPoint->y == endPoint.y && curPoint->z == endPoint.z) {
            cout << "LazyThetaStar: Found path to end point!" << endl;
            return curPoint;
        }
        
        openList.remove(curPoint);
        closeList.push_back(curPoint);
        
        // Lazy Theta*: 检查当前节点与其父节点之间是否有视线
        // 如果没有，需要重新计算父节点
        if (curPoint->parent != NULL && !hasLineOfSight(curPoint->parent, curPoint)) {
            // 重新计算父节点：在closeList中寻找最佳父节点
            double bestG = 1e9;
            Point* bestParent = curPoint->parent;
            
            for (auto &closeNode : closeList) {
                if (closeNode == curPoint) continue;
                
                if (hasLineOfSight(closeNode, curPoint)) {
                    double newG = closeNode->G + straightLineCost(closeNode, curPoint);
                    if (newG < bestG) {
                        bestG = newG;
                        bestParent = closeNode;
                    }
                }
            }
            
            if (bestParent != curPoint->parent) {
                curPoint->parent = bestParent;
                curPoint->G = bestG;
                curPoint->F = curPoint->G + curPoint->H;
            }
        }
        
        auto surroundPoints = getSurroundPoints(curPoint, isIgnoreCorner);
        
        for(auto &neighbor : surroundPoints)
        {
            if (isInList(closeList, neighbor)) {
                delete neighbor;
                continue;
            }
            
            // Lazy Theta*: 使用updateVertex更新邻居节点
            if (!isInList(openList, neighbor)) {
                neighbor->G = 1e9;
                neighbor->H = calcH(neighbor, &endPoint);
                openList.push_back(neighbor);
            }
            
            // 更新邻居节点
            updateVertex(curPoint, neighbor, endPoint);
            
            // 检查是否找到目标
            if (neighbor->x == endPoint.x && neighbor->y == endPoint.y && neighbor->z == endPoint.z) {
                // 清理其他邻居
                for (auto &n : surroundPoints) {
                    if (n != neighbor && !isInList(openList, n) && !isInList(closeList, n)) {
                        delete n;
                    }
                }
                cout << "LazyThetaStar: Found path through neighbor!" << endl;
                return neighbor;
            }
        }
    }
    
    if (iteration >= max_iterations) {
        cout << "LazyThetaStar: Exceeded maximum iterations (" << max_iterations << ")" << endl;
    }
    
    cout << "LazyThetaStar: No path found. Open list empty." << endl;
    return NULL;
}

std::list<Point *> LazyThetaStar::GetPath(Point &startPoint, Point &endPoint, bool isIgnoreCorner)
{
    openList.clear();
    closeList.clear();
    
    Point *result = findPath(startPoint, endPoint, isIgnoreCorner);
    std::list<Point *> path;
    
    if (result) {
        cout << "LazyThetaStar: Reconstructing path..." << endl;
        while(result)
        {
            path.push_front(result);
            result = result->parent;
        }
        cout << "LazyThetaStar: Path reconstructed with " << path.size() << " points" << endl;
    } else {
        cout << "LazyThetaStar: No path found from (" << startPoint.x << "," << startPoint.y << "," << startPoint.z 
             << ") to (" << endPoint.x << "," << endPoint.y << "," << endPoint.z << ")" << endl;
    }
    
    // 清理内存（除了路径中的节点）
    for (auto &node : openList) {
        bool inPath = false;
        for (auto &pathNode : path) {
            if (node == pathNode) {
                inPath = true;
                break;
            }
        }
        if (!inPath) {
            delete node;
        }
    }
    
    for (auto &node : closeList) {
        bool inPath = false;
        for (auto &pathNode : path) {
            if (node == pathNode) {
                inPath = true;
                break;
            }
        }
        if (!inPath) {
            delete node;
        }
    }
    
    openList.clear();
    closeList.clear();
    
    return path;
}

Point *LazyThetaStar::isInList(std::list<Point *> &list, Point *p_int)
{
    for(auto p : list)
        if(p->x == p_int->x && p->y == p_int->y && p->z == p_int->z)
            return p;
    return NULL;
}

bool LazyThetaStar::isCanreach(Point *p_int, Point *target, bool isIgnoreCorner)
{
    point p(double(p_int->x) * 0.1, double(p_int->y) * 0.1, double(p_int->z) * 0.1);
    if ((mapping.inMap(p + (-mapping.base_coordinate)) == 0)
        || mapping.readGridInfoByPoint(p, 1) < 0.3 * 100
        || target->x == p_int->x && target->y == p_int->y && target->z == p_int->z
        || isInList(closeList, target))
        return false;
    
    return true;
}

std::vector<Point *> LazyThetaStar::getSurroundPoints(Point *p_int, bool isIgnoreCorner)
{
    std::vector<Point *> surroundPoints;
    
    // 26邻域（三维）
    for(int x = p_int->x - 1; x <= p_int->x + 1; x++) {
        for(int y = p_int->y - 1; y <= p_int->y + 1; y++) {
            for(int z = p_int->z - 1; z <= p_int->z + 1; z++) {
                if(x == p_int->x && y == p_int->y && z == p_int->z) {
                    continue; // 跳过自身
                }
                
                Point* neighbor = new Point(x, y, z);
                if(isCanreach(p_int, neighbor, isIgnoreCorner)) {
                    surroundPoints.push_back(neighbor);
                } else {
                    delete neighbor;
                }
            }
        }
    }
    
    return surroundPoints;
}

void LazyThetaStar::write()
{
    fileIO FileIO(0);
    
    vector<vector<point>> output_data;
    vector<point> output_open_list;
    vector<point> output_close_list;
    
    cout << "LazyThetaStar: Writing " << openList.size() << " open list points and " 
         << closeList.size() << " close list points" << endl;
    
    for(auto &p_int : openList) {
        output_open_list.push_back(point(double(p_int->x) * 0.1, double(p_int->y) * 0.1, double(p_int->z) * 0.1));
    }
    
    for(auto &p_int : closeList) {
        output_close_list.push_back(point(double(p_int->x) * 0.1, double(p_int->y) * 0.1, double(p_int->z) * 0.1));
    }
    
    output_data.push_back(output_open_list);
    output_data.push_back(output_close_list);
    
    FileIO.addVectors(output_data);
    FileIO.writeVectorsSequential();
    
    cout << "LAZYTHETASTAR OPENLIST: " << openList.size() << endl;
    cout << "LAZYTHETASTAR CLOSELIST: " << closeList.size() << endl;
}