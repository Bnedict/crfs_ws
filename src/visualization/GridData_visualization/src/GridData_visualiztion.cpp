#include "GridData_visualization.h"

// 放在函数顶部或文件开头
template <typename T>
T clamp(T val, T low, T high) {
    return std::max(low, std::min(val, high));
}

GaussianPlaneVisualizer::GaussianPlaneVisualizer(ros::NodeHandle& nh, const std::string& topic)
    : nh_(nh),
      marker_pub_(nh.advertise<visualization_msgs::Marker>(topic, 1))
{
    ROS_INFO("Initializing GaussianPlaneVisualizer with topic: %s", topic.c_str()); // 打印话题名称
    if (!marker_pub_) {
        ROS_ERROR("Failed to initialize marker publisher for topic: %s", topic.c_str());
    }
    ros::Duration(1.0).sleep(); // 等待连接
    nh.param("xMin", xMin_, -50.0);
    nh.param("xMax", xMax_,  50.0);
    nh.param("yMin", yMin_, -50.0);
    nh.param("yMax", yMax_,  50.0);
    nh.param("resolution", resolution_, 0.2);
    sampleCount_ = static_cast<int>((xMax_ - xMin_) / resolution_);
    startTimer(0.5);
}

void GaussianPlaneVisualizer::initGrid(ros::NodeHandle& nh)
{
    //初始化grids 500*250
    
}

void GaussianPlaneVisualizer::visualizeUncertainty(const std::vector<GridData>& grids) {
    ROS_INFO("visualizeUncertainty called. colCount=%d, rowCount=%d", sampleCount_, grids.size() / sampleCount_ );
    visualization_msgs::Marker marker;
    marker.header.frame_id = "uncertainty";
    marker.header.stamp = ros::Time::now();
    marker.ns = "gaussian_plane_colored";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::TRIANGLE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    marker.scale.x = 1.0; // TRIANGLE_LIST大小由顶点坐标决定
    marker.scale.y = 1.0;
    marker.scale.z = 1.0;
    marker.pose.orientation.w = 1.0;

    int colCount = sampleCount_ ;
    int rowCount = grids.size() / colCount;
    double dx = resolution_;
    double dy = resolution_;
    double xMin = xMin_, xMax = xMax_;
    double yMin = yMin_, yMax = yMax_;

    std::vector<geometry_msgs::Point> points;
    points.reserve(colCount * rowCount);

    // 预先采样所有点
    double zMin = std::numeric_limits<double>::infinity();
    double zMax = -std::numeric_limits<double>::infinity();

    for(int j = 0; j < rowCount; ++j) {
        for(int i = 0; i < colCount; ++i) {
            int idx = j * colCount + i;
            double x = xMin + i * dx;
            double y = yMin + j * dy;
            double z = grids[idx].uncertainty_;
            if (std::isnan(z) || std::isinf(z)) {
                // ROS_INFO("Uncertainty value at (%d, %d) is invalid: %f", i, j, z);
                continue; // 跳过无效值
            }
            //ROS_INFO("Uncertainty z value at (%d, %d): %f", i, j, z); // 打印z值
            zMin = std::min(zMin, z);
            zMax = std::max(zMax, z);
            geometry_msgs::Point p;
            p.x = x; p.y = y; p.z = z;
            points.push_back(p);
        }
    }

    //ROS_INFO("Uncertainty value range: zMin=%f, zMax=%f", zMin, zMax); // 添加日志打印z值范围

    // 利用网格索引构建多个三角形
    for(int j = 0; j < rowCount - 1; ++j) {
        for(int i = 0; i < colCount - 1; ++i) {
            int idx = j * colCount + i;
            int idxRight = idx + 1;
            int idxDown = idx + colCount;
            int idxDiag = idxDown + 1;

            auto addTriangle = [&](int i1, int i2, int i3){
                // vertices
                marker.points.push_back(points[i1]);
                marker.points.push_back(points[i2]);
                marker.points.push_back(points[i3]);
                // colors
                for (auto k : {i1, i2, i3}) {
                    double val = (points[k].z - zMin) / (zMax - zMin + 1e-9);
                    std_msgs::ColorRGBA c;
                    c.r = val;
                    c.g = 1.0 - val;
                    c.b = 0.2;
                    c.a = 1.0;
                    marker.colors.push_back(c);
                }
            };

            // 三角形1
            addTriangle(idx, idxRight, idxDown);
            // 三角形2
            addTriangle(idxRight, idxDiag, idxDown);
        }
    }

    ROS_DEBUG("Preparing to publish uncertainty marker. Marker points size: %lu", marker.points.size());
    if (marker_pub_) {
        marker_pub_.publish(marker);
        ROS_INFO("Uncertainty marker published successfully.");
    } else {
        ROS_ERROR("Uncertainty marker publisher is not initialized.");
    }
}

void GaussianPlaneVisualizer::visualizeProbability(const std::vector<GridData>& grids) {
    ROS_INFO("visualizeProbability called. colCount=%d, rowCount=%d", sampleCount_, grids.size() / sampleCount_);
    
    visualization_msgs::Marker marker;
    marker.header.frame_id = "probability";
    marker.header.stamp = ros::Time::now();
    marker.ns = "gaussian_plane_colored";
    marker.id = 1;
    marker.type = visualization_msgs::Marker::TRIANGLE_LIST;
    marker.action = visualization_msgs::Marker::ADD;
    marker.scale.x = 1.0;
    marker.scale.y = 1.0;
    marker.scale.z = 1.0;
    marker.pose.orientation.w = 1.0;

    int colCount = sampleCount_;
    int rowCount = grids.size() / colCount;
    double dx = resolution_;
    double dy = resolution_;
    double xMin = xMin_, yMin = yMin_;

    const double z_scale = 100.0;
    const double gamma = 0.5;  // gamma < 1 增强高值对比，突出边界

    std::vector<geometry_msgs::Point> points;
    points.reserve(colCount * rowCount);

    // 构建所有点，并计算 zMin/zMax（可选）
    for (int j = 0; j < rowCount; ++j) {
        for (int i = 0; i < colCount; ++i) {
            int idx = j * colCount + i;
            double x = xMin + i * dx;
            double y = yMin + j * dy;
            double z = grids[idx].probability_ * z_scale;

            geometry_msgs::Point p;
            p.x = x;
            p.y = y;
            p.z = z;
            points.push_back(p);
        }
    }

    // 构造三角形网格并添加颜色（基于概率）
    auto clamp = [](double v, double lo, double hi) {
        return std::max(lo, std::min(v, hi));
    };

    for (int j = 0; j < rowCount - 1; ++j) {
        for (int i = 0; i < colCount - 1; ++i) {
            int idx = j * colCount + i;
            int idxRight = idx + 1;
            int idxDown = idx + colCount;
            int idxDiag = idxDown + 1;

            auto addTriangle = [&](int i1, int i2, int i3) {
                // 顶点
                marker.points.push_back(points[i1]);
                marker.points.push_back(points[i2]);
                marker.points.push_back(points[i3]);

                // 上色
                for (int k : {i1, i2, i3}) {
                    double raw_val = grids[k].probability_;
                    double norm_val = clamp(raw_val / 0.3, 0.0, 1.0);       // 将最大值设为 0.3（先验高斯峰值附近）
                    double val = std::pow(norm_val, gamma);                // gamma 增强

                    std_msgs::ColorRGBA c;
                    c.r = val;
                    c.g = 1.0 - val;
                    c.b = 0.1;
                    c.a = 1.0;
                    marker.colors.push_back(c);
                }
            };

            // 两个三角形
            addTriangle(idx, idxRight, idxDown);
            addTriangle(idxRight, idxDiag, idxDown);
        }
    }

    ROS_DEBUG("Preparing to publish probability marker. Marker points size: %lu", marker.points.size());
    if (marker_pub_) {
        marker_pub_.publish(marker);
        ROS_INFO("Probability marker published successfully.");
        //####
        // === 可视化特定点（例如索引为202875和207600）（目标点） ===
std::vector<int> highlight_indices = {202875, 207600};

for (size_t i = 0; i < highlight_indices.size(); ++i) {
    int idx = highlight_indices[i];
    if (idx >= 0 && idx < static_cast<int>(grids.size())) {
        visualization_msgs::Marker sphere;
        sphere.header.frame_id = "probability";
        sphere.header.stamp = ros::Time::now();
        sphere.ns = "highlight_points";
        sphere.id = 100 + i;  // 避免与前面的id冲突
        sphere.type = visualization_msgs::Marker::SPHERE;
        sphere.action = visualization_msgs::Marker::ADD;

        sphere.pose.position.x = xMin + (idx % colCount) * dx;
        sphere.pose.position.y = yMin + (idx / colCount) * dy;
        sphere.pose.position.z = grids[idx].probability_ * z_scale;

        sphere.scale.x = 0.5;
        sphere.scale.y = 0.5;
        sphere.scale.z = 0.5;

        sphere.color.r = 0.0;
        sphere.color.g = 0.0;
        sphere.color.b = 1.0;
        sphere.color.a = 1.0;

        marker_pub_.publish(sphere);
        ROS_INFO_STREAM("Highlighting grid index " << idx << " at (" 
                        << sphere.pose.position.x << ", " 
                        << sphere.pose.position.y << ", " 
                        << sphere.pose.position.z << ")");
    } else {
        ROS_WARN_STREAM("Index " << idx << " is out of range.");
    }
}

    } else {
        ROS_ERROR("Probability marker publisher is not initialized.");
    }
}


void GaussianPlaneVisualizer::startTimer(double period)
{
    timer_ = nh_.createTimer(ros::Duration(period),
                             &GaussianPlaneVisualizer::timerCallback, this);
}

void GaussianPlaneVisualizer::updateGrid(const std::vector<GridData>* newGridsPtr)
{
    std::lock_guard<std::mutex> lock(grids_mutex_);
    grids_ptr_ = newGridsPtr;
}

std::mutex& GaussianPlaneVisualizer::getGridMutex()
{
    return grids_mutex_;
}

void GaussianPlaneVisualizer::timerCallback(const ros::TimerEvent&)
{
    std::lock_guard<std::mutex> lock(grids_mutex_);
    ROS_INFO("timerCallback triggered.");
    if (grids_ptr_) {
        visualizeUncertainty(*grids_ptr_);
        visualizeProbability(*grids_ptr_);
    }
}


