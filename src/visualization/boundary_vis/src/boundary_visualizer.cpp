#include "boundary_vis/boundary_visualizer.h"

BoundaryVisualizer::BoundaryVisualizer(ros::NodeHandle& nh, const std::string& topic)
    : nh_(nh),
      marker_pub_(nh.advertise<visualization_msgs::Marker>(topic, 1)),
      x_min_(-30.0), x_max_(30.0), y_min_(-30.0), y_max_(30.0),
      r_(1.0), g_(0.0), b_(0.0), a_(1.0), line_width_(0.1)
{
    ROS_INFO("初始化边界可视化器，话题: %s", topic.c_str());
    ros::Duration(1.0).sleep(); // 等待连接
}

void BoundaryVisualizer::setBoundary(double x_min, double x_max, double y_min, double y_max) {
    x_min_ = x_min;
    x_max_ = x_max;
    y_min_ = y_min;
    y_max_ = y_max;
    ROS_INFO("边界已设置: x[%.2f, %.2f], y[%.2f, %.2f]", x_min_, x_max_, y_min_, y_max_);
}

void BoundaryVisualizer::setColor(double r, double g, double b, double a) {
    r_ = r;
    g_ = g;
    b_ = b;
    a_ = a;
}

void BoundaryVisualizer::setLineWidth(double width) {
    line_width_ = width;
}

void BoundaryVisualizer::createBoundaryMarker(visualization_msgs::Marker& marker) {
    marker.header.frame_id = "world";  // 使用world坐标系
    marker.header.stamp = ros::Time::now();
    marker.ns = "boundary";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::LINE_STRIP;
    marker.action = visualization_msgs::Marker::ADD;
    
    // 设置线宽
    marker.scale.x = line_width_;
    marker.scale.y = 1.0;
    marker.scale.z = 1.0;
    
    // 设置颜色
    marker.color.r = r_;
    marker.color.g = g_;
    marker.color.b = b_;
    marker.color.a = a_;
    
    // 设置姿态
    marker.pose.orientation.w = 1.0;
    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    
    // 清除之前的点
    marker.points.clear();
    
    // 添加边界点（顺时针顺序）
    geometry_msgs::Point p1, p2, p3, p4;
    
    // 左下角
    p1.x = x_min_; p1.y = y_min_; p1.z = 0.0;
    
    // 右下角
    p2.x = x_max_; p2.y = y_min_; p2.z = 0.0;
    
    // 右上角
    p3.x = x_max_; p3.y = y_max_; p3.z = 0.0;
    
    // 左上角
    p4.x = x_min_; p4.y = y_max_; p4.z = 0.0;
    
    // 添加点以形成闭合的矩形
    marker.points.push_back(p1);
    marker.points.push_back(p2);
    marker.points.push_back(p3);
    marker.points.push_back(p4);
    marker.points.push_back(p1);  // 闭合矩形
}

void BoundaryVisualizer::publishBoundary() {
    visualization_msgs::Marker marker;
    createBoundaryMarker(marker);
    
    marker_pub_.publish(marker);
    ROS_DEBUG("边界标记已发布");
}