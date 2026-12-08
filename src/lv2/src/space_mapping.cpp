#include "space_mapping.h"

void SpaceMapping::initSpaceMap() {
    
    point min_coordinate(-50,-50,-5);
    point max_coordinate(120,50,8);

    for (auto& target_point : target_point_seq) {
        min_coordinate.x = min(min_coordinate.x, target_point.x);
        min_coordinate.y = min(min_coordinate.y, target_point.y);
        min_coordinate.z = min(min_coordinate.z, target_point.z);
        max_coordinate.x = max(max_coordinate.x, target_point.x);
        max_coordinate.y = max(max_coordinate.y, target_point.y);
        max_coordinate.z = max(max_coordinate.z, target_point.z);
    }
    min_coordinate.x = floor(min_coordinate.x * 2.0) * 0.5 - 0.5;
    min_coordinate.y = floor(min_coordinate.y * 2.0) * 0.5 - 0.5;
    min_coordinate.z = floor(min_coordinate.z * 2.0) * 0.5 - 0.5;

    max_coordinate.x = ceil(max_coordinate.x * 2.0) * 0.5 + 0.5;
    max_coordinate.y = ceil(max_coordinate.y * 2.0) * 0.5 + 0.5;
    max_coordinate.z = ceil(max_coordinate.z * 2.0) * 0.5 + 0.5;
    
    double voxel_size = 0.5; // 假设体素大小为0.5，可以根据需要调整
    
    // 计算每个维度上的体素数量
    int num_x = static_cast<int>((max_coordinate.x - min_coordinate.x) / voxel_size) + 1;
    int num_y = static_cast<int>((max_coordinate.y - min_coordinate.y) / voxel_size) + 1;
    int num_z = static_cast<int>((max_coordinate.z - min_coordinate.z) / voxel_size) + 1;

    // Create all voxel nodes
    for (int x = 0; x < num_x; x++) {
        for (int y = 0; y < num_y; y++) {
            for (int z = 0; z < num_z; z++) {
                point p{
                    min_coordinate.x + x * voxel_size, 
                    min_coordinate.y + y * voxel_size, 
                    min_coordinate.z + z * voxel_size
                };
                space_map.addNode(p);
            }
        }
    }

    // Connect each voxel to its 26 neighbors
    for (int x = 0; x < num_x; x++) {
        for (int y = 0; y < num_y; y++) {
            for (int z = 0; z < num_z; z++) {
                point current{
                    min_coordinate.x + x * voxel_size,
                    min_coordinate.y + y * voxel_size,
                    min_coordinate.z + z * voxel_size
                };
                
                // Check all 26 possible neighbors
                for (int dx = -1; dx <= 1; dx++) {
                    for (int dy = -1; dy <= 1; dy++) {
                        for (int dz = -1; dz <= 1; dz++) {
                            if (dx == 0 && dy == 0 && dz == 0) continue; // skip self
                            
                            int nx = x + dx;
                            int ny = y + dy;
                            int nz = z + dz;
                            
                            // Check if neighbor is within bounds
                            if (nx >= 0 && nx < num_x && 
                                ny >= 0 && ny < num_y && 
                                nz >= 0 && nz < num_z) {
                                
                                point neighbor{
                                    min_coordinate.x + nx * voxel_size,
                                    min_coordinate.y + ny * voxel_size,
                                    min_coordinate.z + nz * voxel_size
                                };
                                
                                // Calculate distance cost
                                double distance = voxel_size * std::sqrt(dx*dx + dy*dy + dz*dz);
                                space_map.addSpaceEdge(current, neighbor, distance);
                            }
                        }
                    }
                }
            }
        }
    }
}

void SpaceMapping::updateLocalMap()
{
    //search 20 * 20 *20 based on the int 0.5 current position
    point grid_center = uav_position.toSpacePoint();
    for (double x = -5; x <= 5; x += 0.5) {
        for (double y = -5; y <= 5; y += 0.5) {
            for (double z = -3; z <= 3; z += 0.5) {
                point _P(x + grid_center.x, y + grid_center.y, z + grid_center.z);
                auto it = space_map.graph.find(_P);
                if (it == space_map.graph.end()) {
                    space_map.addNode(_P);
                    space_map.addNodewithLinkages(_P);
                }
            }
        }
    }
}

void SpaceMapping::updateSpaceMap(vector<pair<point, point>> connect_pairs, vector<pair<point, point>> disconnect_pairs)
{
    for (auto& [cp_1, cp_2] : connect_pairs) {
        space_map.addSpaceEdge(cp_1, cp_2, cp_1 - cp_2);
    }
    for (auto& [dp_1, dp_2] : disconnect_pairs) {
        space_map.removeEdge(dp_1, dp_2);
        blocked_edges.push_back(make_pair(dp_1, dp_2));
    }
}

// find the global space path
void SpaceMapping::findSpacePath(point start_point, point goal_point)
{
    // find the best next space point to link the start point as the startNode.
    point start_ref_point(floor(start_point.x*2.0)*0.5, 
                            floor(start_point.y*2.0)*0.5, 
                                floor(start_point.z*2.0)*0.5); //8 adjacents with min dist
    vector<point> candidate_points;
    candidate_points.push_back(start_ref_point + point(0, 0, 0));
    candidate_points.push_back(start_ref_point + point(0.5, 0, 0));
    candidate_points.push_back(start_ref_point + point(0, 0.5, 0));
    candidate_points.push_back(start_ref_point + point(0, 0, 0.5));
    candidate_points.push_back(start_ref_point + point(0.5, 0.5, 0));
    candidate_points.push_back(start_ref_point + point(0, 0.5, 0.5));
    candidate_points.push_back(start_ref_point + point(0.5, 0, 0.5));
    candidate_points.push_back(start_ref_point + point(0.5, 0.5, 0.5));

    double min_dist = 999999;
    point min_point;

    for (auto& p : candidate_points) {
        auto it = space_map.graph.find(p);
        if (it != space_map.graph.end() && it->second->edges.size() != 0) {
            double dist = (it->first - start_point) + (it->first - goal_point);
            if (dist < min_dist) {
                min_point = it->first;
                min_dist = dist;
            }
        }
    }

    cout << "MIN_SM_POINT" << endl;
    min_point.print();

    // find the global path to local goal or global goal
    point startNode = min_point;
    point goalNode(round(goal_point.x * 2.0) / 2.0, round(goal_point.y * 2.0) / 2.0, round(goal_point.z * 2.0) / 2.0);
    vector<point> global_path_P;
    if (goal_point - prev_global_goal < -0.5) { // if global goal is not changed, find local goal or global goal
        global_path_P = space_map.findShortestSecondaryPath(startNode, goalNode, local_goal);
        cout << "SPACE INTER POINT: ";
        global_path_P.back().print();
        for (auto& p : prev_remain_path) {
            global_path_P.push_back(p);
        }
    }
    else { //if global goal is changed, find the global goal
        global_path_P = space_map.findShortestPathSM(startNode, goalNode);
        prev_global_goal = goal_point;
    }
    
    vector<point>().swap(global_path);
    for (auto& P : global_path_P) {
        global_path.push_back(P);
    }    
}

// find the local goal that is on the global path with a certain distance to the start point.
// update the prev_remain_path. The local goal will be set as the global goal if it is near.
void SpaceMapping::findLocalGoal()
{
    point start_point = end_points[1];
    point goal_point = global_path.back();

    for (int i = 0; i < global_path.size(); i++) {
        if (global_path[i] - start_point > 5.0) {
            local_goal = global_path[i];
            prev_remain_path.assign(global_path.begin() + i + 1, global_path.end());
            return;
        }
    }

    local_goal = goal_point;
}

vector<vector<point>> SpaceMapping::write()
{
    vector<vector<point>> output_data;

    vector<point> output_linkages;

    for (auto it = blocked_edges.begin(); it != blocked_edges.end(); it++) {
        if (it->first - it->second > 0.9)
            continue;
        output_linkages.push_back(it->first);
        output_linkages.push_back(it->second);
    }

    output_data.push_back(output_linkages);

    output_data.push_back(global_path);

    return output_data;
}