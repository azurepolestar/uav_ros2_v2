#include "a_star.h"

void AStar::addNode(const point& p) {
    if (graph.find(p) == graph.end()) {
        auto newNode = std::make_shared<node>(p);
        graph[p] = newNode;
        nodeList.push_back(newNode);
    }
}

void AStar::removeNode(const point& p) {
    // Remove all edges connected to the node (both incoming and outgoing)
    auto neighbors = graph[p]->edges;
    for (const auto& [neighbor, _] : neighbors) {
        removeEdge(neighbor, p); // Remove the reverse edge
    }
    graph.erase(p);

    nodeList.erase(
        std::remove_if(nodeList.begin(), nodeList.end(), 
                       [&p](const std::shared_ptr<node>& n) { return p - n->p < 1e-6; }),
        nodeList.end()
    );
}

void AStar::removeNodeLinkages(const point& p) {
    // Remove all edges connected to the node (both incoming and outgoing)
    auto neighbors = graph[p]->edges;
    for (const auto& [neighbor, _] : neighbors) {
        removeEdge(neighbor, p); // Remove the reverse edge
    }

    nodeList.erase(
        std::remove_if(nodeList.begin(), nodeList.end(), 
                       [&p](const std::shared_ptr<node>& n) { return p - n->p < 1e-6; }),
        nodeList.end()
    );
}

void AStar::addEdge(const point& from, const point& to, double cost) {
    // Add edge in both directions
    graph[from]->edges.emplace_back(to, cost);
    graph[to]->edges.emplace_back(from, cost);
}

void AStar::addSpaceEdge(const point& from, const point& to, double cost) {
    // Add edge in both directions
    double ideal_z = max(1.0, 0.5 * round(2.0 * (T_wi[2] + (target_point_seq[0].z - T_wi[2]) 
                    * ((to - point(T_wi[0], T_wi[1], T_wi[2])) / ((to - target_point_seq[0]) + (to - point(T_wi[0], T_wi[1], T_wi[2])))))));
    cost += min(0.0, (std::abs(from.z - ideal_z) - 0.5) * 0.2);
    cost += min(0.0, (std::abs(to.z - ideal_z) - 0.5) * 0.2);
    //cost += std::abs(from.z - to.z) == 0.5 ? 0.1 : 0;
    auto& edges_from = graph[from]->edges;
    auto it = std::find_if(edges_from.begin(), edges_from.end(),
        [&to](const std::pair<point, double>& edge) {
            return edge.first == to;
        });
    
    if (it == edges_from.end()) {
        graph[from]->edges.emplace_back(to, cost);
        graph[to]->edges.emplace_back(from, cost);
    }
}

void AStar::removeEdge(const point& from, const point& to) {
    // Remove edge in both directions
    auto& fromNeighbors = graph[from]->edges;
    fromNeighbors.erase(std::remove_if(fromNeighbors.begin(), fromNeighbors.end(),
                        [&to](const std::pair<point, double>& edge) { return edge.first == to; }),
                        fromNeighbors.end());

    auto& toNeighbors = graph[to]->edges;
    toNeighbors.erase(std::remove_if(toNeighbors.begin(), toNeighbors.end(),
                        [&from](const std::pair<point, double>& edge) { return edge.first == from; }),
                        toNeighbors.end());
}

void AStar::addNodewithLinkages(const point& p) {
    // Check if the point is already in the graph
    if (graph.find(p) != graph.end()) {
        return; // point already exists, return early
    }
    
    // Add the point to the graph with empty connections
    graph[p] = std::make_shared<node>(p);
    
    // Define all 26 possible adjacent directions with their relative coordinates
    double edge_dist = std::sqrt(2.0)/2.0;
    double corner_dist = std::sqrt(3.0)/2.0;

    const std::vector<std::tuple<int, int, int, double>> directions = {
        // Face neighbors (6) - distance 0.5
        {-1, 0, 0, 0.5}, {1, 0, 0, 0.5}, {0, -1, 0, 0.5}, {0, 1, 0, 0.5}, {0, 0, -1, 0.5}, {0, 0, 1, 0.5},
        
        // Edge neighbors (12) - distance sqrt(2)/2 ≈ 0.7071
        {-1, -1, 0, edge_dist}, {-1, 1, 0, edge_dist}, {1, -1, 0, edge_dist}, {1, 1, 0, edge_dist},
        {-1, 0, -1, edge_dist}, {-1, 0, 1, edge_dist}, {1, 0, -1, edge_dist}, {1, 0, 1, edge_dist},
        {0, -1, -1, edge_dist}, {0, -1, 1, edge_dist}, {0, 1, -1, edge_dist}, {0, 1, 1, edge_dist},
        
        // Corner neighbors (8) - distance sqrt(3)/2 ≈ 0.8660
        {-1, -1, -1, corner_dist}, {-1, -1, 1, corner_dist}, {-1, 1, -1, corner_dist}, {-1, 1, 1, corner_dist},
        {1, -1, -1, corner_dist}, {1, -1, 1, corner_dist}, {1, 1, -1, corner_dist}, {1, 1, 1, corner_dist}
    };
    
    // Check each possible adjacent point
    for (const auto& dir : directions) {
        int dx = std::get<0>(dir);
        int dy = std::get<1>(dir);
        int dz = std::get<2>(dir);
        double distance = std::get<3>(dir);
        
        // Calculate the adjacent point coordinates
        point adjacent(p.x + dx * 0.5, p.y + dy * 0.5, p.z + dz * 0.5);
        
        // Check if the adjacent point exists in the graph
        if (graph.find(adjacent) != graph.end()) {
            // Add bidirectional connection
            graph[p]->edges.emplace_back(adjacent, distance);
            graph[adjacent]->edges.emplace_back(p, distance);
        }
    }
}

double AStar::collisionTest(point p1, point p2, double safe_dist) {
    char min_dist = 127;
    p1 = p1 + point(1e-9, 1e-9, 1e-9);
    p2 = p2 + point(2e-9, 2e-9, 2e-9);
    double total_length = p2 - p1;
    int segments = int(total_length/0.05) + 1;
    point dist_per_seg((p2.x - p1.x)/segments, (p2.y - p1.y)/segments, (p2.z - p1.z)/segments);
    for (int i = 0; i <= segments; i++)
    {
        point p(p1.x + dist_per_seg.x*i, p1.y + dist_per_seg.y*i, p1.z + dist_per_seg.z*i);
        int dist = grid_map->readGridInfoByPoint(p, 1);
        if (dist < min_dist && dist >= 0)
        {
            //cout << "COLLISION" << endl;
            min_dist = dist;
        }
    }

    if (p1.z < UAV_Z_MIN || p1.z > UAV_Z_MAX || p2.z < UAV_Z_MIN || p2.z > UAV_Z_MAX)
        return 0;
    if (safe_dist < 0)
        return double(min_dist) * 0.01;
    else if (min_dist > safe_dist * 100)
        return 1;
    else
        return 0;
}

double AStar::collisionTestSM(point p1, point p2, double safe_dist) {
    char min_dist = 127;
    p1 = p1 + point(1e-9, 1e-9, 1e-9);
    p2 = p2 + point(2e-9, 2e-9, 2e-9);
    double total_length = p2 - p1;
    int segments = int(total_length/0.25) + 1;
    point dist_per_seg((p2.x - p1.x)/segments, (p2.y - p1.y)/segments, (p2.z - p1.z)/segments);
    for (int i = 0; i <= segments; i++)
    {
        point p(p1.x + dist_per_seg.x*i, p1.y + dist_per_seg.y*i, p1.z + dist_per_seg.z*i);
        point p_space = p.toSpacePoint();
        if (graph[p_space]->edges.size() < 26) {
            return 0;
        }
    }
    return 1;
}

std::vector<point> AStar::findShortestPath(const point& start, const point& goal) {
    std::unordered_map<point, point> cameFrom;
    std::unordered_map<point, double> costSoFar;
    auto heuristic = [](const point& a, const point& b) {
        return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2) + std::pow(a.z - b.z, 2));
    };

    using PQElement = std::pair<double, point>;
    std::priority_queue<PQElement, std::vector<PQElement>, std::greater<PQElement>> frontier;
    frontier.emplace(0, start);

    cameFrom[start] = start;
    costSoFar[start] = 0;

    while (!frontier.empty()) {
        point current = frontier.top().second;
        frontier.pop();

        if (current == goal) {
            break;
        }

        for (const auto& [next, cost] : graph[current]->edges) {
            double newCost = costSoFar[current] + cost;
            if (costSoFar.find(next) == costSoFar.end() || newCost < costSoFar[next]) {
                costSoFar[next] = newCost;
                if (collisionTest(next, cameFrom[current], 0.3) == 1 
                    && ((next - point(T_wi[0], T_wi[1], T_wi[2]) > 4.0 && cameFrom[current] - point(T_wi[0], T_wi[1], T_wi[2]) > 4.0)
                    || (next - point(T_wi[0], T_wi[1], T_wi[2]) < 4.0 && cameFrom[current] - point(T_wi[0], T_wi[1], T_wi[2]) < 4.0))) {
                    double priority = costSoFar[cameFrom[current]] + (cameFrom[current] - next) + heuristic(next, goal);
                    frontier.emplace(priority, next);
                    cameFrom[next] = cameFrom[current];
                } // the if branch is new added
                else {
                    double priority = newCost + heuristic(next, goal);
                    frontier.emplace(priority, next);
                    cameFrom[next] = current;
                }
            }
        }
    }

    std::vector<point> path;
    if (cameFrom.find(goal) == cameFrom.end()) {
        cout << "--- No path found ---" << endl;
        return path; // No path found
    }

    for (point p = goal; p != start; p = cameFrom[p]) {
        path.push_back(p);
    }
    path.push_back(start);
    std::reverse(path.begin(), path.end());
    return path;
}

std::vector<point> AStar::findShortestPathSM(const point& start, const point& goal) {
    std::unordered_map<point, point> cameFrom;
    std::unordered_map<point, double> costSoFar;
    auto heuristic = [](const point& a, const point& b) {
        return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2) + std::pow(a.z - b.z, 2));
    };

    using PQElement = std::pair<double, point>;
    std::priority_queue<PQElement, std::vector<PQElement>, std::greater<PQElement>> frontier;
    frontier.emplace(0, start);

    cameFrom[start] = start;
    costSoFar[start] = 0;

    while (!frontier.empty()) {
        point current = frontier.top().second;
        frontier.pop();

        if (current == goal) {
            break;
        }

        for (const auto& [next, cost] : graph[current]->edges) {
            double newCost = costSoFar[current] + cost;
            if (costSoFar.find(next) == costSoFar.end() || newCost < costSoFar[next]) {
                costSoFar[next] = newCost;
                if (collisionTestSM(next, cameFrom[current], 0.3) == 1 
                    && ((next - point(T_wi[0], T_wi[1], T_wi[2]) > 4.0 && cameFrom[current] - point(T_wi[0], T_wi[1], T_wi[2]) > 4.0)
                    || (next - point(T_wi[0], T_wi[1], T_wi[2]) < 4.0 && cameFrom[current] - point(T_wi[0], T_wi[1], T_wi[2]) < 4.0))) {
                    double priority = costSoFar[cameFrom[current]] + (cameFrom[current] - next) + heuristic(next, goal);
                    frontier.emplace(priority, next);
                    cameFrom[next] = cameFrom[current];
                } // the if branch is new added
                else {
                    double priority = newCost + heuristic(next, goal);
                    frontier.emplace(priority, next);
                    cameFrom[next] = current;
                }
            }
        }
    }

    std::vector<point> path;
    if (cameFrom.find(goal) == cameFrom.end()) {
        cout << "--- No path found ---" << endl;
        return path; // No path found
    }

    for (point p = goal; p != start; p = cameFrom[p]) {
        path.push_back(p);
    }
    path.push_back(start);
    std::reverse(path.begin(), path.end());
    return path;
}

std::vector<point> AStar::findShortestSecondaryPath(const point& start, const point& goal, const point& local_goal) {
    // REMOVE "- 0.5" in space_map when using this function
    std::unordered_map<point, point> cameFrom;
    std::unordered_map<point, double> costSoFar;
    auto heuristic = [](const point& a, const point& b) {
        return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2) + std::pow(a.z - b.z, 2));
    };

    using PQElement = std::pair<double, point>;
    std::priority_queue<PQElement, std::vector<PQElement>, std::greater<PQElement>> frontier;

    double remained_dist = goal - local_goal;

    frontier.emplace(0, start);

    cameFrom[start] = start;
    costSoFar[start] = 0;

    point end_point;

    while (!frontier.empty()) {
        point current = frontier.top().second;
        frontier.pop();

        if (current == goal) {
            end_point = goal;
            break;
        }

        if (current == local_goal) {
            end_point = local_goal;
            break;
        }

        for (const auto& [next, cost] : graph[current]->edges) {
            double newCost = costSoFar[current] + cost;
            if (costSoFar.find(next) == costSoFar.end() || newCost < costSoFar[next]) {
                costSoFar[next] = newCost;
                if (collisionTestSM(next, cameFrom[current], 0.3) == 1) {
                    double priority = next - local_goal > 2.0 ? 
                                    costSoFar[cameFrom[current]] + (cameFrom[current] - next) + heuristic(next, goal) :
                                    costSoFar[cameFrom[current]] + (cameFrom[current] - next) 
                                            + (remained_dist - 2.0) + heuristic(next, local_goal);
                    frontier.emplace(priority, next);
                    cameFrom[next] = cameFrom[current];
                } // the if branch is new added
                else {
                    double priority = next - local_goal > 2.0 ? 
                                    newCost + heuristic(next, goal) :
                                    newCost + (remained_dist - 2.0) + heuristic(next, local_goal);
                    frontier.emplace(priority, next);
                    cameFrom[next] = current;
                }
            }
        }
    }

    std::vector<point> path;
    if (cameFrom.find(end_point) == cameFrom.end()) {
        cout << "--- No path found (S) ---" << endl;
        return path; // No path found
    }

    for (point p = end_point; p != start; p = cameFrom[p]) {
        path.push_back(p);
    }
    path.push_back(start);
    std::reverse(path.begin(), path.end());
    return path;
}

bool AStar::connectionCheck(
    const point& start,
    const point& end,
    int n
) {
    if (n < 0) return false;
    if (start == end) return true; // 0 hops
    
    std::queue<std::pair<point, int>> q; // <current point, hops taken>
    std::unordered_set<point> visited;
    
    q.push({start, 0});
    visited.insert(start);
    
    while (!q.empty()) {
        auto [current, hops] = q.front();
        q.pop();
        
        if (hops >= n) {
            continue; // exceeded hop limit
        }
        
        auto it = graph.find(current);
        if (it == graph.end()) {
            continue; // no neighbors
        }
        
        for (const auto& [neighbor, _] : it->second->edges) {
            if (neighbor == end) {
                return true; // found within n hops
            }
            
            if (visited.find(neighbor) == visited.end()) {
                visited.insert(neighbor);
                q.push({neighbor, hops + 1});
            }
        }
    }
    return false;
}

/*bool AStar::connectionCheck(
    const point& start,
    const point& end,
    int n
) {
    if (n < 0) return false;
    if (start == end) return true; // 0 hops
    
    // 双向队列
    std::queue<std::pair<point, int>> q_start; // 从起点开始的搜索队列
    std::queue<std::pair<point, int>> q_end;   // 从终点开始的搜索队列
    
    // 双向访问记录，同时记录步数
    std::unordered_map<point, int> visited_start; // <point, hops from start>
    std::unordered_map<point, int> visited_end;   // <point, hops from end>
    
    // 初始化
    q_start.push({start, 0});
    q_end.push({end, 0});
    visited_start[start] = 0;
    visited_end[end] = 0;
    
    while (!q_start.empty() && !q_end.empty()) {
        // 从起点方向搜索一层
        if (!q_start.empty()) {
            auto [current, hops] = q_start.front();
            q_start.pop();
            
            if (hops < n) { // 不超过步数限制
                auto it = graph.find(current);
                if (it != graph.end()) {
                    for (const auto& [neighbor, _] : it->second->edges) {
                        // 检查是否在终点访问过
                        if (visited_end.find(neighbor) != visited_end.end()) {
                            int total_hops = hops + 1 + visited_end[neighbor];
                            if (total_hops <= n) {
                                return true; // 找到连接路径
                            }
                        }
                        
                        // 如果未访问过，加入队列
                        if (visited_start.find(neighbor) == visited_start.end()) {
                            visited_start[neighbor] = hops + 1;
                            q_start.push({neighbor, hops + 1});
                        }
                    }
                }
            }
        }
        
        // 从终点方向搜索一层
        if (!q_end.empty()) {
            auto [current, hops] = q_end.front();
            q_end.pop();
            
            if (hops < n) { // 不超过步数限制
                auto it = graph.find(current);
                if (it != graph.end()) {
                    for (const auto& [neighbor, _] : it->second->edges) {
                        // 检查是否在起点访问过
                        if (visited_start.find(neighbor) != visited_start.end()) {
                            int total_hops = hops + 1 + visited_start[neighbor];
                            if (total_hops <= n) {
                                return true; // 找到连接路径
                            }
                        }
                        
                        // 如果未访问过，加入队列
                        if (visited_end.find(neighbor) == visited_end.end()) {
                            visited_end[neighbor] = hops + 1;
                            q_end.push({neighbor, hops + 1});
                        }
                    }
                }
            }
        }
    }
    
    return false;
}*/