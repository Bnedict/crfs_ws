#include "obstacle_decy/obstacle_visualization.h"

ObstacleVisualization::ObstacleVisualization() {
    sub_ = nh_.subscribe("obstacle_info", 10,
                         &ObstacleVisualization::obstacleCallback, this);
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("obstacle_markers", 10);
}

void ObstacleVisualization::obstacleCallback(const obstacle_decy::ObstacleArray::ConstPtr& msg) {
    visualization_msgs::MarkerArray marker_array;

    for (size_t i = 0; i < msg->obstacles.size(); ++i) {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "world";
        marker.header.stamp = ros::Time::now();
        marker.ns = "obstacles";
        marker.id = i;
        marker.type = visualization_msgs::Marker::CYLINDER; // 修改为圆柱体
        marker.action = visualization_msgs::Marker::ADD;

        marker.pose.position.x = msg->obstacles[i].position_x;
        marker.pose.position.y = msg->obstacles[i].position_y;
        marker.pose.position.z = 0.0;

        marker.scale.x = msg->obstacles[i].radius * 2; // 圆柱体的直径
        marker.scale.y = msg->obstacles[i].radius * 2; // 圆柱体的直径
        marker.scale.z = 1.0; // 圆柱体的高度

        marker.color.r = 1.0; // 红色分量
        marker.color.g = 1.0; // 绿色分量
        marker.color.b = 0.0; // 蓝色分量
        marker.color.a = 1.0;
        marker.lifetime = ros::Duration(0);

        marker_array.markers.push_back(marker);
    }

    marker_pub_.publish(marker_array);
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "obstacle_visualization");
    ObstacleVisualization ov;
    ros::spin();
    return 0;
}