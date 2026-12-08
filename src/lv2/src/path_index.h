#include "parameters.h"

// 用于存储结果的结构体
struct PathMetrics {
    double length;           // 路径总长度
    double min_curvature_radius;  // 最小曲率半径
    bool valid;              // 结果是否有效
};

// 计算三点确定的圆的曲率半径
double calculateCurvatureRadius(const point& p1, const point& p2, const point& p3) {
    // 计算向量
    point v1 = p2 + (-p1);  // p1->p2
    point v2 = p3 + (-p2);  // p2->p3
    
    // 计算两边的长度
    double len1 = v1.magnitude();
    double len2 = v2.magnitude();
    
    // 如果任意一边长度为0，返回无穷大（直线）
    if (len1 < 1e-9 || len2 < 1e-9) {
        return std::numeric_limits<double>::infinity();
    }
    
    // 计算夹角
    double cos_angle = v1.dot(v2) / (len1 * len2);
    cos_angle = std::max(-1.0, std::min(1.0, cos_angle));  // 限制在[-1,1]范围内
    double angle = acos(cos_angle);
    
    // 如果三点共线（夹角接近0或π），曲率半径为无穷大
    if (abs(angle) < 1e-6 || abs(angle - M_PI) < 1e-6) {
        return std::numeric_limits<double>::infinity();
    }
    
    // 计算第三点到前两点连线的距离（三角形的高）
    // 使用叉积计算平行四边形面积，再除以底边长度
    point v1_cross_v2 = {
        v1.y * v2.z - v1.z * v2.y,
        v1.z * v2.x - v1.x * v2.z,
        v1.x * v2.y - v1.y * v2.x
    };
    double cross_magnitude = v1_cross_v2.magnitude();
    
    // 外接圆半径 R = (a * b * c) / (4 * S)
    // 其中a,b,c是三角形边长，S是三角形面积
    double a = len1;  // p1-p2
    double b = len2;  // p2-p3
    double c = p3.distTo(p1);  // p3-p1
    
    // 使用海伦公式计算三角形面积
    double s = (a + b + c) / 2;  // 半周长
    double area = sqrt(s * (s - a) * (s - b) * (s - c));
    
    if (area < 1e-9) {
        return std::numeric_limits<double>::infinity();  // 面积太小，近似直线
    }
    
    // 外接圆半径
    double radius = (a * b * c) / (4 * area);
    
    return radius;
}

// 主函数：计算路径长度和最小曲率半径
PathMetrics getPathMetrics(const std::vector<point>& path_points) {
    PathMetrics result;
    result.length = 0.0;
    result.min_curvature_radius = std::numeric_limits<double>::infinity();
    result.valid = false;
    
    // 检查输入是否有效
    if (path_points.size() < 2) {
        return result;  // 至少需要两个点才能计算长度
    }
    
    // 计算路径总长度
    for (size_t i = 0; i < path_points.size() - 1; ++i) {
        result.length += path_points[i].distTo(path_points[i + 1]);
    }
    
    // 计算曲率半径（至少需要3个点）
    if (path_points.size() >= 3) {
        for (size_t i = 0; i < path_points.size() - 2; ++i) {
            double radius = calculateCurvatureRadius(
                path_points[i], 
                path_points[i + 1], 
                path_points[i + 2]
            );
            
            if (radius < result.min_curvature_radius) {
                result.min_curvature_radius = radius;
            }
        }
    }
    
    result.valid = true;
    cout << "Path Length: " << result.length << endl;
    cout << "Min Curvature Radius: " << result.min_curvature_radius << endl;
    return result;
}

// 简化版本：如果只需要路径长度
double getPathLength(const std::vector<point>& path_points) {
    double length = 0.0;
    for (size_t i = 0; i < path_points.size() - 1; ++i) {
        length += path_points[i].distTo(path_points[i + 1]);
    }
    return length;
}

