#include "SensorPorperty.h"
#include <cmath>
#include <unordered_set>
#include <vector>
#include <functional>

namespace std {
template <>
struct hash<Eigen::Vector2i> {
    size_t operator()(const Eigen::Vector2i& v) const noexcept {
        return std::hash<long long>()(((long long)v.x() << 32) ^ (long long)v.y());
    }
};
} // namespace std

SensorPorperty::SensorPorperty(ros::NodeHandle& nh) {
    nh.getParam("Map_xmin", Map_xmin_);
    nh.getParam("Map_xmax", Map_xmax_);
    nh.getParam("Map_ymin", Map_ymin_);
    nh.getParam("Map_ymax", Map_ymax_);
    nh.getParam("length_", length_);
    nh.getParam("seeker_type", seeker_type_);

    if (seeker_type_ == 1) {
        bias_ = 0.5;
        cover_length_ = 2.0;
        cover_width_ = 5.0;
    } else {
        bias_ = 0.0;
        cover_length_ = 2.0;
        cover_width_ = 5.0;
    }
}

int SensorPorperty::getType() {
    return seeker_type_;
}

double SensorPorperty::getBias() {
    return bias_;
}

double SensorPorperty::getCoverLength() {
    return cover_length_;
}

double SensorPorperty::getCoverWidth() {
    return cover_width_;
}

double SensorPorperty::getMapXmin() {
    return Map_xmin_;
}

double SensorPorperty::getMapXmax() {
    return Map_xmax_;
}

double SensorPorperty::getMapYmin() {
    return Map_ymin_;
}

double SensorPorperty::getMapYmax() {
    return Map_ymax_;
}

double SensorPorperty::getlength() {
    return length_;
}

std::vector<Eigen::Vector2i> SensorPorperty::seekerForward(const Eigen::Vector2d& position, double theta) {
    std::unordered_set<Eigen::Vector2i, std::hash<Eigen::Vector2i>> unique_indices;
    
    Eigen::Vector2d center = position + bias_ * Eigen::Vector2d(std::cos(theta), std::sin(theta));
    
    // 预计算三角函数值
    double cos_theta = std::cos(theta);
    double sin_theta = std::sin(theta);
    
    // 优化：减少循环步长，使用更粗的网格
    double step_size = length_ * 1.0;  // 使用2倍步长减少计算量
    double half_length = cover_length_ / 2.0;
    double half_width = cover_width_ / 2.0;
    
    // 预计算边界检查
    int width_in_cells = static_cast<int>((Map_xmax_ - Map_xmin_) / length_);
    int height_in_cells = static_cast<int>((Map_ymax_ - Map_ymin_) / length_);
    int max_index = width_in_cells * height_in_cells;
    
    for (double lx = -half_length; lx <= half_length; lx += step_size) {
        for (double ly = -half_width; ly <= half_width; ly += step_size) {
            // 优化：减少三角函数计算
            double offset_x = lx * cos_theta - ly * sin_theta;
            double offset_y = lx * sin_theta + ly * cos_theta;
            
            Eigen::Vector2d grid_point = center + Eigen::Vector2d(offset_x, offset_y);
            
            // 快速边界检查
            if (grid_point.x() >= Map_xmin_ && grid_point.x() < Map_xmax_ &&
                grid_point.y() >= Map_ymin_ && grid_point.y() < Map_ymax_) {
                
                int grid_x = static_cast<int>(std::floor((grid_point.x() - Map_xmin_) / length_));
                int grid_y = static_cast<int>(std::floor((grid_point.y() - Map_ymin_) / length_));
                int index = grid_y * width_in_cells + grid_x;
                
                if (index >= 0 && index < max_index) {
                    unique_indices.insert(Eigen::Vector2i(grid_x, grid_y));
                }
            }
        }
    }
    
    return std::vector<Eigen::Vector2i>(unique_indices.begin(), unique_indices.end());
}

double SensorPorperty::estEnvValue(std::vector<Grid>& grids, const Eigen::Vector2d& position, double theta) {
    std::vector<Eigen::Vector2i> indices = seekerForward(position, theta);
    double env_value = 0.0;
    for (const Eigen::Vector2i& index : indices) {
        int grid_index = index.y() * static_cast<int>((Map_xmax_ - Map_xmin_) / length_) + index.x();
        env_value += grids[grid_index].uncertainty_;
    }
    return env_value;
}

double SensorPorperty::estTargetValue(std::vector<Grid>& grids, const Eigen::Vector2d& position, double theta) {
    std::vector<Eigen::Vector2i> indices = seekerForward(position, theta);
    double target_value = 0.0;
    for (const Eigen::Vector2i& index : indices) {
        int grid_index = index.y() * static_cast<int>((Map_xmax_ - Map_xmin_) / length_) + index.x();
        target_value += grids[grid_index].probability_;
    }
    return target_value;
}
