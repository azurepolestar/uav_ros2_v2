#include "path_planning.h"

using namespace std;

double PathPlanning::collisionTest(point p1, point p2, double safe_dist) {
    char min_dist = 127;
    p1 = p1 + point(1e-9, 1e-9, 1e-9);
    p2 = p2 + point(2e-9, 2e-9, 2e-9);
    double total_length = p2 - p1;
    int segments = int(total_length/0.05) + 1;
    point dist_per_seg((p2.x - p1.x)/segments, (p2.y - p1.y)/segments, (p2.z - p1.z)/segments);
    for (int i = 0; i <= segments; i++)
    {
        point p(p1.x + dist_per_seg.x*i, p1.y + dist_per_seg.y*i, p1.z + dist_per_seg.z*i);
        int dist = grid_map.readGridInfoByPoint(p, 1);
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

std::vector<point> PathPlanning::interpolateSegment(point start, point end, double targetDistance = 0.31) {
    std::vector<point> newPoints;
    double totalDistance = start - end;
    
    if (totalDistance <= targetDistance) {
        newPoints.push_back(end);
        return newPoints;
    }
    
    int numPointsToInsert = static_cast<int>(totalDistance / targetDistance);
    
    double actualDistance = totalDistance / (numPointsToInsert + 1);
    
    for (int i = 1; i <= numPointsToInsert; ++i) {
        double ratio = i * actualDistance / totalDistance;
        point newPoint;
        newPoint.x = start.x + ratio * (end.x - start.x);
        newPoint.y = start.y + ratio * (end.y - start.y);
        newPoint.z = start.z + ratio * (end.z - start.z);
        newPoints.push_back(newPoint);
    }
    
    newPoints.push_back(end);
    
    return newPoints;
}

std::vector<point> PathPlanning::interpolatePath(std::vector<point> originalPath, double targetDistance = 0.31) {
    if (originalPath.empty()) return {};
    
    std::vector<point> newPath;
    newPath.push_back(originalPath[0]);
    
    for (size_t i = 1; i < originalPath.size(); ++i) {
        const point& current = originalPath[i];
        const point& last = newPath.back();
        
        auto interpolatedPoints = interpolateSegment(last, current, targetDistance);
        
        newPath.insert(newPath.end(), interpolatedPoints.begin(), interpolatedPoints.end());
    }
    
    return newPath;
}

point PathPlanning::getBestPosition(point p0, point p1, point p2) {
    // Step 1: Find the plane perpendicular to p0p2 and through p1
    
    // Vector p0p2
    point p0p2 = {p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
    
    // Plane equation: p0p2.x*(x - p1.x) + p0p2.y*(y - p1.y) + p0p2.z*(z - p1.z) = 0
    
    // Step 2: Build a 2D polar coordinate system on this plane with p1 as origin
    
    // We need to find two orthogonal vectors in the plane to form our coordinate system
    // First, find a vector not parallel to p0p2
    point v1;
    if (p0p2.x != 0 || p0p2.y != 0) {
        v1 = {-p0p2.y, p0p2.x, 0};
    } else {
        v1 = {0, -p0p2.z, p0p2.y};
    }
    
    // Normalize v1
    double len_v1 = sqrt(v1.x*v1.x + v1.y*v1.y + v1.z*v1.z);
    v1.x /= len_v1; v1.y /= len_v1; v1.z /= len_v1;
    
    // Find v2 as cross product of p0p2 and v1 (already normalized since both inputs are)
    point v2 = {
        p0p2.y * v1.z - p0p2.z * v1.y,
        p0p2.z * v1.x - p0p2.x * v1.z,
        p0p2.x * v1.y - p0p2.y * v1.x
    };
    
    // Step 3: Generate points in polar coordinates
    
    std::vector<point> points;
    const double angle_step = M_PI / 6; // π/6 = 30 degrees
    const double dist_step = 0.05;
    const double max_dist = 0.25;
    
    for (int angle_idx = 0; angle_idx < 12; ++angle_idx) {
        double angle = angle_idx * angle_step;
        double cos_angle = cos(angle);
        double sin_angle = sin(angle);
        
        for (double dist = dist_step; dist <= max_dist + 1e-9; dist += dist_step) {
            // Convert polar to Cartesian in the plane
            point p = {
                p1.x + dist * (cos_angle * v1.x + sin_angle * v2.x),
                p1.y + dist * (cos_angle * v1.y + sin_angle * v2.y),
                p1.z + dist * (cos_angle * v1.z + sin_angle * v2.z)
            };
            points.push_back(p);
        }
    }
    
    // Step 4: Calculate scores for each point
    
    double max_score = -std::numeric_limits<double>::max();
    point best_point = p1; // default to p1 if no points
    
    // Precompute line p0p2 parameters for distance calculation
    point line_vec = p0p2;
    double line_length_sq = line_vec.x*line_vec.x + line_vec.y*line_vec.y + line_vec.z*line_vec.z;
    
    for (const auto& p : points) {
        // Calculate distance from p to line p0p2
        point p0p = {p.x - p0.x, p.y - p0.y, p.z - p0.z};
        double cross_prod_x = p0p.y * line_vec.z - p0p.z * line_vec.y;
        double cross_prod_y = p0p.z * line_vec.x - p0p.x * line_vec.z;
        double cross_prod_z = p0p.x * line_vec.y - p0p.y * line_vec.x;
        double cross_prod_len = sqrt(cross_prod_x*cross_prod_x + 
                                     cross_prod_y*cross_prod_y + 
                                     cross_prod_z*cross_prod_z);
        double dist_to_line = cross_prod_len / sqrt(line_length_sq);
        double turning_angle = std::abs(pi - p.angle(p0, p2));
        double ideal_z = max(1.0, 0.5 * round(2.0 * (T_wi[2] + (target_point_seq[0].z - T_wi[2]) 
                    * ((p - target_point_seq[0]) / ((p - target_point_seq[0]) + (p - uav_position))))));
        
        // Calculate score
        double score = - 5.0 / (0.1 * double(grid_map.readGridInfoByPoint(p, 1) - 20) + 1e-6) - dist_to_line
                        - 1e+9 * (grid_map.readGridInfoByPoint(p, 1) <= 20);
        score += - std::abs(p.z - ideal_z) * 0.5;
        score += - 0.3 * turning_angle /*/ min(p - p0, p - p2)*/;
        // Check if this is the best score so far
        if (score > max_score) {
            max_score = score;
            best_point = p;
        }
    }
    
    // Step 5: Return the point with the highest score
    return best_point;
}

void PathPlanning::refinePath(vector<point> input_path)
{
    for (int i = 0; i < 5; i++)
    {
        vector<pair<point, double>> path_points_score;
        for (auto& p : input_path) {
            path_points_score.push_back(make_pair(p, 1.0 / (0.1 * grid_map.readGridInfoByPoint(p + point(1e-9, 1e-9, 1e-9), 1) + 1e-6)));
        }
        path_points_score[0].second = -1;
        path_points_score[1].second = -1;
        path_points_score[path_points_score.size()-2].second = -1;
        path_points_score[path_points_score.size()-1].second = -1;

        while (1) {
            auto it = std::max_element(path_points_score.begin(), path_points_score.end(),
                                [](const auto& a, const auto& b) { return a.second < b.second; });
            point p_1 = it->first;
            double score_1 = it->second;

            if (score_1 < 0) 
                break;

            pair<point, double> farthest_forward = *(it+1);
            pair<point, double> farthest_backward = *(it-1);

            // Search forward (towards end of vector)
            for (auto forward_it = it + 1; forward_it != path_points_score.end(); ++forward_it) {
                if (collisionTest(it->first, forward_it->first, 0.4) && (forward_it-1)->second > 0) {
                    farthest_forward = *forward_it;
                } else {
                    break; // Stop at first collision
                }
            }

            // Search backward (towards begin of vector)
            for (auto backward_it = it - 1; backward_it >= path_points_score.begin(); --backward_it) {
                if (collisionTest(it->first, backward_it->first, 0.4) && (backward_it+1)->second > 0) {
                    farthest_backward = *backward_it;
                } else {
                    break; // Stop at first collision
                }
            }

            point p_0 = farthest_forward.first;
            point p_2 = farthest_backward.first;
            point best_point = getBestPosition(p_0, p_1, p_2);

            it->first = best_point;
            it->second = -1;

            auto before = it;
            for (int n = 1; n <= 10; ++n) {
                if (before == path_points_score.begin()) break; // Stop if we reach the beginning
                --before;
                before->second = before->second * (0.1 * n);
            }

            auto after = it;
            for (int n = 1; n <= 10; ++n) {
                ++after;
                if (after == path_points_score.end()) break; // Stop if we reach the end
                after->second = after->second * (0.1 * n);
            }
        }

        vector<point> _path_points;
        for (int i = 0; i < path_points_score.size(); i++) {
            _path_points.push_back(path_points_score[i].first);
        }
        for (int j = 1; j < _path_points.size()-2; ) {
            point p1 = _path_points[j];
            point p2 = _path_points[j+1];
            if (p2 - p1 < 0.2) {
                _path_points.erase(_path_points.begin() + (j+1));
            }
            else if (std::abs(pi - _path_points[j+1].angle(_path_points[j], _path_points[j+2])) > pi*0.5 && 
                        j != _path_points.size()-3) {
                _path_points.erase(_path_points.begin() + (j+1));
            }
            else {
                if (p2 - p1 > 0.5) {
                    point pm = p1 + (p2 + (-p1))*0.5;
                    _path_points.insert(_path_points.begin() + (j+1), pm);
                    j++;
                }
                j++;
            }
        }
        input_path = _path_points;
    }

    path_points = input_path;
}


void PathPlanning::planning(vector<point> local_path)
{
    initial_path_points = interpolatePath(local_path);
    
    cout << "INITIAL_PATH_POINTS: " << endl;
    for (int i = 0; i < initial_path_points.size(); i++)
    {
        initial_path_points[i].print();
    }
    refinePath(initial_path_points);
    cout << "REFINED_PATH_POINTS: " << endl;
    for (int i = 0; i < path_points.size(); i++)
    {
        cout << double(grid_map.readGridInfoByPoint(path_points[i] + point(1e-9, 1e-9, 1e-9), 1)) * 0.01 << " ";
        path_points[i].print();
        if (grid_map.inSight(grid_map.toDepthSystem(path_points[i] + point(0.1 + 1e-9, 1e-9, 1e-9))) && 
            grid_map.inSight(grid_map.toDepthSystem(path_points[i] + point(-0.1 + 1e-9, 1e-9, 1e-9))) && 
            grid_map.inSight(grid_map.toDepthSystem(path_points[i] + point(1e-9, 0.1 + 1e-9, 1e-9))) && 
            grid_map.inSight(grid_map.toDepthSystem(path_points[i] + point(1e-9, -0.1 + 1e-9, 1e-9))))
        cout << double(grid_map.readGridInfoByPoint(path_points[i] + point(0.1 + 1e-9, 1e-9, 1e-9), 1)) * 0.01 << " "
            << double(grid_map.readGridInfoByPoint(path_points[i] + point(-0.1 + 1e-9, 1e-9, 1e-9), 1)) * 0.01 << " "
            << double(grid_map.readGridInfoByPoint(path_points[i] + point(1e-9, 0.1 + 1e-9, 1e-9), 1)) * 0.01 << " " 
            << double(grid_map.readGridInfoByPoint(path_points[i] + point(1e-9, -0.1 + 1e-9, 1e-9), 1)) * 0.01 << endl;
    }
}

vector<vector<point>> PathPlanning::write()
{
    vector<vector<point>> output_data;

    output_data.push_back(initial_path_points);
    output_data.push_back(path_points);

    return output_data;
}