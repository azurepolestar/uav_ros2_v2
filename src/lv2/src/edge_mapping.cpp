#include "edge_mapping.h"

using namespace std;

point findNearestGraphPoint(const auto& graph, const point& p) {
    return std::min_element(
        graph.begin(), graph.end(),
        [&p](const auto& p1, const auto& p2) {
            return p1.first - p < p2.first - p;
        }
    )->first;
}

bool EdgeMapping::collisionTest(point p1, point p2, int mode = 0) {
    //p1 = p1 + point(1e-11, 1e-11, 1e-11);
    //p2 = p2 + point(1e-11, 1e-11, 1e-11);
    int p1_dist = grid_map.readGridInfoByPoint(p1, 1);
    int p2_dist = grid_map.readGridInfoByPoint(p2, 1);
    int pm_dist = grid_map.readGridInfoByPoint(p1 + (p2 + (-p1))*0.5, 1);

    bool is_p1_edge = abs(fmod(p1.x, 0.5)) > 1e-9;
    bool is_p2_edge = abs(fmod(p2.x, 0.5)) > 1e-9;

    if (is_p1_edge && is_p2_edge)
        return true;
    else if ((is_p1_edge || is_p2_edge) == 0) {
        // Use this for all else cases if the space is not narrow
        if (min({p1_dist, p1_dist, pm_dist}) > 40)
            return true;
        else
            return false;
    }
    else {
        double p_edge_dist = is_p1_edge ? p1_dist : p2_dist;
        double p_space_dist = is_p1_edge ? p2_dist : p1_dist;
        if (p_space_dist == 0)
            return false;
        else if (pm_dist >= (p_space_dist + p_edge_dist) * 0.5)
            return true;
        else 
            return false;
    }
}

double EdgeMapping::uniformSample(double min, double max)
{
    double random_val = rd_result(gen);
    return random_val * (max - min) + min;
}

void EdgeMapping::initEdgeMap(point base)
{
    for (int i = -1; i <= 1; i++) {
        for (int j = -1; j <= 1; j++) {
            for (int k = -1; k <= 1; k++) {
                point p = base + point(double(i)*0.5, double(j)*0.5, double(k)*0.5);
                edge_map.addNode(p);
                for (auto it = edge_map.graph.begin(); it != edge_map.graph.end(); it++)
                {
                    double dist = p - it->first;
                    if (dist > 0 && dist < 0.6)
                    {
                        edge_map.addEdge(p, it->first, dist);
                    }
                }
            }
        }
    }
}

void removeClosePoints(std::vector<point>& sample_points) {
    std::vector<point> result;
    result.reserve(sample_points.size());
    
    for (const auto& p : sample_points) {
        bool should_keep = true;
        
        // 检查是否与结果中已有的点太近
        for (const auto& existing_p : result) {
            if (p - existing_p < 0.3) {
                should_keep = false;
                break;
            }
        }
        
        if (should_keep) {
            result.push_back(p);
        }
    }
    
    sample_points = std::move(result);
}

// Sample from sampled_grids, n is total sample points. The grid near sampled grids will be erased.
void EdgeMapping::samplePoints(vector<grid> sampled_grids)
{
    vector<point> all_candidate_points;
    for (auto& g : sampled_grids) {
        all_candidate_points.push_back(g.center);
    }

    vector<point>().swap(sample_points);
    int n = sampled_grids.size() * 0.02;
    cout << "estimated_edge_sample_points_size: " << n << endl;

    std::sample(all_candidate_points.begin(), all_candidate_points.end(), std::back_inserter(sample_points), int(n * 2.0), gen);
    for (auto& p : sample_points) {
        p.x += uniformSample(-0.05, 0.05);
        p.y += uniformSample(-0.05, 0.05);
        p.z += uniformSample(-0.05, 0.05);
    }

    removeClosePoints(sample_points);


    /*if (sampled_grids.empty() || n <= 0) {
        return;
    }

    std::random_shuffle(sampled_grids.begin(), sampled_grids.end());
    
    while (!sampled_grids.empty() && sample_points.size() < n) {
        int randomIndex = static_cast<int>(uniformSample(0, sampled_grids.size()));
        point basePoint = sampled_grids[randomIndex].center;
        
        point newPoint(
            basePoint.x + uniformSample(-0.05, 0.05),
            basePoint.y + uniformSample(-0.05, 0.05),
            basePoint.z + uniformSample(-0.05, 0.05)
        );
        
        sampled_grids.erase(
            std::remove_if(
                sampled_grids.begin(),
                sampled_grids.end(),
                [&newPoint](const grid& g) {
                    return newPoint - g.center < 0.30;
                }
            ),
            sampled_grids.end()
        );
        if (grid_map.readGridInfoByPoint(newPoint, 1) > 30)
            sample_points.push_back(newPoint);
    }*/
    cout << "actural_edge_sample_points_size: " << sample_points.size() << endl;
}

// Check whether space_points in sight can be linkages.
void EdgeMapping::spaceCheck()
{
    vector<pair<point, point>>().swap(connect_pairs);
    vector<pair<point, point>>().swap(disconnect_pairs);

    for (int i = 0; i < insight_space_points.size(); i++) {
        for (int j = i + 1; j < insight_space_points.size(); j++) {
            point p1 = insight_space_points[i];
            point p2 = insight_space_points[j];
            if (p1 - p2 > sqrt(3 * pow(0.5, 2)) + 1e-6)
                continue;
            if (collisionTest(p1, p2, 1) || edge_map.connectionCheck(p1, p2, 4)){
                connect_pairs.push_back(make_pair(p1, p2));
                //edge_map.addEdge(p1, p2, p2 - p1); //erase this
            } 
            else {
                disconnect_pairs.push_back(make_pair(p1, p2));
                //edge_map.removeEdge(p1, p2); //erase this
            }
                
        }
    }

    cout << "connect_pairs_size: " << connect_pairs.size() << endl;
    cout << "disconnect_pairs_size: " << disconnect_pairs.size() << endl;
}

void EdgeMapping::updateEdgeMap()
{
    // Erase nodes in sight
    for (auto it = edge_map.graph.begin(); it != edge_map.graph.end(); ) {
        if (grid_map.pointinSight(it->first) == 1 || it->first - uav_position > 5.0) 
        {
            edge_map.removeNodeLinkages(it->first);
            it = edge_map.graph.erase(it);
        }
        else
        {
            ++it;
        }
    }

    // Add space map nodes
    vector<point>().swap(insight_space_points);
    point base = uav_position.toSpacePoint();
    for (int i = -10; i < 10; i++) {
        for (int j = -10; j < 10; j++) {
            for (int k = -10; k < 10; k++) {
                point p = base + point(double(i)*0.5, double(j)*0.5, double(k)*0.5);
                if (p.z > UAV_Z_MIN && p.z < UAV_Z_MAX && grid_map.pointinSight(p) == 1/* && grid_map.readGridInfoByPoint(p, 1) > 0*/)
                {
                    sample_points.push_back(p);
                    insight_space_points.push_back(p);
                }
            }
        }
    }

    sample_points.push_back(end_points[1]);

    // Add edges for new nodes
    {TimeConsumption TC("Add edges for new nodes");
    for (auto& p : sample_points)
    {
        edge_map.addNode(p);
        for (auto it = edge_map.nodeList.begin(); it != edge_map.nodeList.end(); it++)
        {
            double dist = p - (*it)->p;
            if (dist > 0 && dist < 0.6 && collisionTest(p, (*it)->p))
            {
                edge_map.addEdge(p, (*it)->p, dist);
            }
        }
    }
    cout << "sample_points_size: " << sample_points.size() << endl;}

    {TimeConsumption TC("spaceCheck");
    spaceCheck();}
}

point EdgeMapping::findLocalGoal(vector<point> global_path)
{
    point last_edge_map_path_point = global_path[0];
    for (int i = 1; i < global_path.size(); i++) {
        last_edge_map_path_point = global_path[i];
        if (global_path[i-1] - uav_position < SIGHT_RANGE && global_path[i] - uav_position > SIGHT_RANGE) {
            point each_seg = (global_path[i] + (-global_path[i-1])).normalize()*0.1;
            last_edge_map_path_point = global_path[i-1] + each_seg;
            while (last_edge_map_path_point - uav_position < SIGHT_RANGE) {
                last_edge_map_path_point = last_edge_map_path_point + each_seg;
            }
            break;
        }
    }
    last_edge_map_path_point = findNearestGraphPoint(edge_map.graph, last_edge_map_path_point);

    point to = last_edge_map_path_point;
    double ideal_z = max(1.0, 0.5 * round(2.0 * (T_wi[2] + (target_point_seq[0].z - T_wi[2]) 
                    * ((to - uav_position) / ((to - target_point_seq[0]) + (to - uav_position))))));
    point to_ideal_z(last_edge_map_path_point.x, last_edge_map_path_point.y, round(ideal_z * 2.0) * 0.5);
    if (grid_map.readGridInfoByPoint(to_ideal_z + point(1e-9, 1e-9, 1e-9), 1) > 50)
        last_edge_map_path_point = to_ideal_z;
    
    return last_edge_map_path_point;
}

void EdgeMapping::findLocalPath(point start_point, point goal_point)
{
    point startNode, goalNode;
    startNode = start_point;
    goalNode = goal_point;

    vector<point> local_path_PS = edge_map.findShortestPath(startNode, goalNode);

    edge_map.removeNode(end_points[1]);
    
    vector<point>().swap(local_path);
    for (auto& P : local_path_PS) {
        local_path.push_back(P);
    }
}

vector<vector<point>> EdgeMapping::write()
{
    vector<vector<point>> output_data;

    vector<point> output_edge_points;
    vector<point> output_linkages;
    vector<point> output_sample_points;

    for (auto it = edge_map.graph.begin(); it != edge_map.graph.end(); it++) {
        output_edge_points.push_back(it->first);
        for (auto& [p, _] : it->second->edges) { //abs(round(it->first.x * 2.0) - it->first.x * 2.0) < 1e-6 && abs(round(p.x * 2.0) - p.x * 2.0) < 1e-6
            output_linkages.push_back(it->first);
            output_linkages.push_back(p);
        }
    }

    for (auto& g : grid_map.sampled_grids) {
        output_sample_points.push_back(g.center);
    }

    output_data.push_back(output_edge_points);
    output_data.push_back(output_linkages);
    output_data.push_back(output_sample_points);
    output_data.push_back(local_path);

    return output_data;
}