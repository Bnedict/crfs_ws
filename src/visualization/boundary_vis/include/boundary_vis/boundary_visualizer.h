#ifndef BOUNDARY_VISUALIZER_H
#define BOUNDARY_VISUALIZER_H

#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/Point.h>

class BoundaryVisualizer {
public:
    BoundaryVisualizer(ros::NodeHandle& nh, const std::string& topic = "/boundary_marker");
    
    // 设置边界参数
    void setBoundary(double x_min, double x_max, double y_min, double y_max);
    
    // 发布边界标记
    void publishBoundary();
    
    // 设置边界颜色
    void setColor(double r, double g, double b, double a = 1.0);
    
    // 设置边界线宽
    void setLineWidth(double width);

private:
    ros::NodeHandle& nh_;
    ros::Publisher marker_pub_;
    
    double x_min_, x_max_, y_min_, y_max_;
    double r_, g_, b_, a_;
    double line_width_;
    
    void createBoundaryMarker(visualization_msgs::Marker& marker);
};

#endif // BOUNDARY_VISUALIZER_H