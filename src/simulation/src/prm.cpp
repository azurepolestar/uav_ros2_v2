#include "prm.h"
#include <cstdlib>
#include <ctime>
#include <cmath>
#include <iostream>
#include <queue>
#include <unordered_map>
#include <algorithm>
#include <limits> // For std::numeric_limits

using namespace std;

PRM::PRM(int numSamples, double maxStepSize, point p_0, point p_d) 
    : numSamples(numSamples), maxStepSize(maxStepSize), p_0(p_0), p_d(p_d) {
    std::srand(std::time(nullptr)); // Seed for random number generation
}

void PRM::generateSamples() {
    for (int i = 0; i < numSamples; ++i) {
        double x = p_0.x + mapping.base_coordinate.x + (static_cast<double>(std::rand()) / RAND_MAX) * p_d.x; // Random x in [0, 100]
        double y = p_0.y + mapping.base_coordinate.y + (static_cast<double>(std::rand()) / RAND_MAX) * p_d.y; // Random y in [0, 100]
        double z = p_0.z + mapping.base_coordinate.z + (static_cast<double>(std::rand()) / RAND_MAX) * p_d.z; // Random z in [0, 100]
        samples.emplace_back(x, y, z);
    }
}

bool PRM::collisionTest(point p1, point p2, double safe_dist = 0.3) {
    double total_length = p2 - p1;
    int segments = int(total_length / 0.05) + 1;
    point dist_per_seg((p2.x - p1.x) / segments, (p2.y - p1.y) / segments, (p2.z - p1.z) / segments);
    for (int i = 0; i <= segments; i++) {
        point p(p1.x + dist_per_seg.x * i, p1.y + dist_per_seg.y * i, p1.z + dist_per_seg.z * i);
        if (mapping.inMap(p + (-mapping.base_coordinate)) == 0) continue;
        auto [_sub_map, x, y, z] = mapping.point2Grid(p + (-mapping.base_coordinate));
        if (_sub_map->dist2obj[x][y][z] < int(0.3 * 100)) {
            return false;
        }
        if (p1 - p2 > 2.0)
            return false;
    }
    return true;
}

std::vector<point> PRM::connectPoints(point p1, point p2) {
    std::vector<point> path;
    double dx = p2.x - p1.x;
    double dy = p2.y - p1.y;
    double dz = p2.z - p1.z;
    double distance = std::sqrt(dx * dx + dy * dy + dz * dz);

    if (distance == 0) {
        path.push_back(p1);
        return path;
    }

    int steps = static_cast<int>(distance / maxStepSize);
    for (int i = 0; i <= steps; ++i) {
        double t = static_cast<double>(i) / steps;
        point intermediate(p1.x + t * dx, p1.y + t * dy, p1.z + t * dz);
        if (collisionTest(p1, intermediate, 0.3)) {
            path.push_back(intermediate);
        }
    }
    path.push_back(p2); // Add the endpoint
    return path;
}

std::vector<point> PRM::findPath(point start, point goal) {
    // 1. 生成样本点
    generateSamples();
    cout << "SIZE" << samples.size() << endl;

    // 2. 构建图
    std::vector<std::vector<int>> graph(samples.size() + 2);

    for (size_t i = 0; i < samples.size(); ++i) {
        for (size_t j = i + 1; j < samples.size(); ++j) {
            if (collisionTest(samples[i], samples[j], 0.3)) {
                graph[i].push_back(j);
                graph[j].push_back(i);
            }
        }
    }

    // 3. 将起点和终点添加到样本中
    samples.push_back(start);
    samples.push_back(goal);
    int startIndex = samples.size() - 2;
    int goalIndex = samples.size() - 1;

    // 4. 连接起点和样本点
    for (size_t i = 0; i < samples.size() - 2; ++i) {
        if (collisionTest(start, samples[i], 0.3)) {
            graph[startIndex].push_back(i);
            graph[i].push_back(startIndex);
        }
    }

    // 5. 连接终点和样本点
    for (size_t i = 0; i < samples.size() - 2; ++i) {
        if (collisionTest(goal, samples[i], 0.3) && goal - samples[i] < 2.0) {
            graph[goalIndex].push_back(i);
            graph[i].push_back(goalIndex);
        }
    }
    Graph = graph;

    // 6. 使用 Dijkstra 算法查找路径
    std::vector<double> distances(samples.size(), std::numeric_limits<double>::infinity());
    std::vector<int> parent(samples.size(), -1);
    std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<std::pair<double, int>>> pq;

    distances[startIndex] = 0.0;
    pq.push({0.0, startIndex});

    while (!pq.empty()) {
        int current = pq.top().second;
        double currentDistance = pq.top().first;
        pq.pop();

        if (current == goalIndex) {
            break; // 找到目标
        }

        if (currentDistance > distances[current]) {
            continue; // Skip if we have already found a better path
        }

        for (int neighbor : graph[current]) {
            // 计算边的权重
            double edgeWeight = std::sqrt(
                std::pow(samples[current].x - samples[neighbor].x, 2) +
                std::pow(samples[current].y - samples[neighbor].y, 2) +
                std::pow(samples[current].z - samples[neighbor].z, 2)
            );

            double newDistance = currentDistance + edgeWeight;

            if (newDistance < distances[neighbor]) {
                distances[neighbor] = newDistance;
                parent[neighbor] = current;
                pq.push({newDistance, neighbor});
            }
        }
    }

    // 7. 回溯路径
    std::vector<point> path;
    for (int at = goalIndex; at != -1; at = parent[at]) {
        path.push_back(samples[at]);
    }
    std::reverse(path.begin(), path.end()); // 反转路径

    return path;
}

void PRM::write() {
    fileIO FileIO(0);

	vector<vector<point>> output_data;
    vector<point> output_samples;
	vector<point> output_linkages;
	vector<point> output_path;

    output_samples = samples;
    for (int i = 0; i < Graph.size(); i++) {
        for (int j = 0; j < Graph[i].size(); j++) {
            output_linkages.push_back(samples[i]);
            output_linkages.push_back(samples[Graph[i][j]]);
        }
    }
	output_path = path_points;

	output_data.push_back(samples);
    output_data.push_back(output_linkages);
	output_data.push_back(output_path);

    output_data.push_back(opt_path_points);

	FileIO.addVectors(output_data);
	FileIO.writeVectorsSequential();

    cout << "linkage_size: " << output_linkages.size() << endl;
    cout << "sample_size: " << output_samples.size() << endl;
    cout << "path_size: " << output_path.size() << endl;
}