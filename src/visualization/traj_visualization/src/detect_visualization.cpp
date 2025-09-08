#include "detect_visualization.h"



TrajectoryVisualization::TrajectoryVisualization(ros::NodeHandle& nh)
    : nh_(nh), 
    sensor_(nh) {
    // 从 rosparam 获取无人机数量
    nh_.param("drone_count", drone_count_, 2);    
    
    // 调试信息，检查传感器参数是否正确加载
    ROS_INFO("Sensor parameters:");
    ROS_INFO("  Map bounds: X=[%.2f, %.2f], Y=[%.2f, %.2f]", 
             sensor_.getMapXmin(), sensor_.getMapXmax(),
             sensor_.getMapYmin(), sensor_.getMapYmax());
    ROS_INFO("  Resolution: %.2f", sensor_.getlength());

    odom_subs_.resize(drone_count_);
    for (int i = 0; i < drone_count_; i++) {
        // 此处根据需要动态分配颜色值，也可从 rosparam 获取
        int colorValue = 100 - i * 10; 
        std::string topic = "/drone_" + std::to_string(i+1) + "_visual_slam/odom";
        odom_subs_[i] = nh.subscribe<nav_msgs::Odometry>(
            topic, 10,
            boost::bind(&TrajectoryVisualization::odomCallback, this, _1, colorValue));
        ROS_INFO("Subscribed to: %s", topic.c_str());
    }

    // 发布occupancy grid
    std::string grid_topic;
    nh.param<std::string>("grid_topic", grid_topic, "/trajectory_grid");
    grid_pub_ = nh.advertise<nav_msgs::OccupancyGrid>(grid_topic, 1);
    ROS_INFO("Publishing grid on: %s", grid_topic.c_str());

    // 初始化occupancy grid
    double resolution = sensor_.getlength();
    double mapLengthX = sensor_.getMapXmax() - sensor_.getMapXmin();
    double mapLengthY = sensor_.getMapYmax() - sensor_.getMapYmin();
    
    // 检查参数有效性
    if (resolution <= 0) {
        ROS_ERROR("Invalid resolution: %.2f", resolution);
        resolution = 1.0; // 使用默认值
    }
    
    if (mapLengthX <= 0 || mapLengthY <= 0) {
        ROS_ERROR("Invalid map dimensions: X=%.2f, Y=%.2f", mapLengthX, mapLengthY);
        mapLengthX = std::max(100.0, mapLengthX);
        mapLengthY = std::max(100.0, mapLengthY);
    }

    grid_.header.frame_id = "world";
    grid_.info.resolution = resolution;
    grid_.info.origin.position.x = sensor_.getMapXmin();
    grid_.info.origin.position.y = sensor_.getMapYmin();
    grid_.info.origin.orientation.w = 1.0;

    unsigned int width = static_cast<unsigned int>(mapLengthX / resolution);
    unsigned int height = static_cast<unsigned int>(mapLengthY / resolution);
    
    // 确保宽度和高度至少为1
    grid_.info.width = std::max(1u, width);
    grid_.info.height = std::max(1u, height);
    
    size_t size = grid_.info.width * grid_.info.height;
    ROS_INFO("Creating grid of size %u x %u = %zu cells", 
             grid_.info.width, grid_.info.height, size);
    
    try {
        grid_.data.resize(size, 0);
        ROS_INFO("Grid successfully initialized");
    } catch (const std::exception& e) {
        ROS_ERROR("Failed to resize grid: %s", e.what());
    }

    ROS_INFO("TrajectoryVisualization initialization complete");
}



void TrajectoryVisualization::odomCallback(const nav_msgs::Odometry::ConstPtr& msg, int colorValue) {
    //ROS_INFO("Received odom, colorValue = %d", colorValue);
    updateGrid(msg, colorValue);
}


void TrajectoryVisualization::updateGrid(const nav_msgs::Odometry::ConstPtr& msg, int colorValue) {
    std::lock_guard<std::mutex> lock(grid_mutex_);

    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;
    double theta = tf::getYaw(msg->pose.pose.orientation);
    
    //ROS_INFO("Updating grid: position=(%.2f, %.2f), theta=%.2f", x, y, theta);
    
    Eigen::Vector2d position(x, y); // 改回使用 Eigen::Vector2d
    std::vector<Eigen::Vector2i> coveredCells = sensor_.seekerForward(position, theta); // 修改函数调用
    
    int updatedCells = 0;
    for (const auto& cell : coveredCells) {
int idx = cell.y() * grid_.info.width + cell.x();
        //ROS_INFO("Checking cell index: %d", idx);
        if (idx >= 0 && idx < static_cast<int>(grid_.data.size())) {
            grid_.data[idx] = colorValue;
            updatedCells++;
        } else {
            ROS_WARN("Invalid cell index: %d", idx);
        }
    }
    
    //ROS_INFO("Updated %d cells with color %d", updatedCells, colorValue);

    // ====== 手动标注目标点 ====== 调试语句！！！
std::vector<std::pair<double, double>> target_positions = {
    {25.0, 31.0},
    {-30.0, 33.0}
};

for (const auto& target : target_positions) {
    double tx = target.first;
    double ty = target.second;

    int gx = static_cast<int>((tx - sensor_.getMapXmin()) / grid_.info.resolution);
    int gy = static_cast<int>((ty - sensor_.getMapYmin()) / grid_.info.resolution);
    int tidx = gy * grid_.info.width + gx;

    if (tidx >= 0 && tidx < static_cast<int>(grid_.data.size())) {
        grid_.data[tidx] = 100;  // 特别高亮，例如100表示红色（需配合 RViz 的自定义调色）
        ROS_INFO_THROTTLE(5.0, "Target cell (%d, %d) -> index %d set to red", gx, gy, tidx);
    } else {
        ROS_WARN_THROTTLE(5.0, "Target point (%f,%f) out of grid bounds", tx, ty);
    }
}
//---调试语句end
    // 设置时间戳
    grid_.header.stamp = ros::Time::now();
    grid_pub_.publish(grid_);
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "trajectory_visualization");
    ros::NodeHandle nh("~");

    TrajectoryVisualization traj_v(nh);
    ROS_INFO("Trajectory visualization node started");
    ros::spin();
    return 0;
}
