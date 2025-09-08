#include "boundary_vis/boundary_visualizer.h"
#include <ros/ros.h>
#include <ros/timer.h>

class BoundaryVisualizationNode {
public:
    BoundaryVisualizationNode(ros::NodeHandle& nh) : nh_(nh) {
        // 创建边界可视化器
        boundary_viz_ = std::make_unique<BoundaryVisualizer>(nh, "/boundary_marker");
        
        // 从参数服务器读取边界参数
        double x_min, x_max, y_min, y_max;
        nh.param("boundary/x_min", x_min, -30.0);
        nh.param("boundary/x_max", x_max, 30.0);
        nh.param("boundary/y_min", y_min, -30.0);
        nh.param("boundary/y_max", y_max, 30.0);
        
        // 设置边界
        boundary_viz_->setBoundary(x_min, x_max, y_min, y_max);
        
        // 设置边界样式
        boundary_viz_->setColor(1.0, 0.0, 0.0, 0.8);  // 红色，半透明
        boundary_viz_->setLineWidth(0.1);  // 线宽
        
        // 创建定时器，定期发布边界
        timer_ = nh.createTimer(ros::Duration(1.0), &BoundaryVisualizationNode::timerCallback, this);
        
        ROS_INFO("边界可视化节点已初始化，边界: x[%.2f, %.2f], y[%.2f, %.2f]", 
                 x_min, x_max, y_min, y_max);
    }
    
private:
    ros::NodeHandle& nh_;
    std::unique_ptr<BoundaryVisualizer> boundary_viz_;
    ros::Timer timer_;
    
    void timerCallback(const ros::TimerEvent&) {
        boundary_viz_->publishBoundary();
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "boundary_visualization_node");
    ros::NodeHandle nh("~");
    
    BoundaryVisualizationNode node(nh);
    
    ROS_INFO("边界可视化节点已启动");
    
    ros::spin();
    
    return 0;
}