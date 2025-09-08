#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>
#include <target_decy/TargetArray.h>
#include "target_decy/target_visualization.h"

TargetVisualization::TargetVisualization() {
    sub_ = nh_.subscribe("target_info", 10, &TargetVisualization::targetCallback, this);
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("target_markers", 10);
}

void TargetVisualization::targetCallback(const target_decy::TargetArray::ConstPtr& msg) {
    visualization_msgs::MarkerArray marker_array;

    for (size_t i = 0; i < msg->targets.size(); ++i) {
        visualization_msgs::Marker marker;
        marker.header.frame_id = "world";
        marker.header.stamp = ros::Time::now();
        marker.ns = "targets";
        marker.id = i;
        //marker.type = visualization_msgs::Marker::TRIANGLE_LIST;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;

        // 设置可视化坐标
        marker.pose.position.x = msg->targets[i].position_x;
        marker.pose.position.y = msg->targets[i].position_y;
        marker.pose.position.z = 0.0;

        geometry_msgs::Point p;
        p.z = 0.0; 
        p.x = msg->targets[i].position_x;
        p.y = msg->targets[i].position_y; //+2
        marker.points.push_back(p);
        p.x = msg->targets[i].position_x; //-2
        p.y = msg->targets[i].position_y; //-2
        marker.points.push_back(p);
        p.x = msg->targets[i].position_x; //+2
        p.y = msg->targets[i].position_y; //-2
        marker.points.push_back(p);

        //marker.scale.x = 0.2;
        //marker.scale.y = 0.2;
        //marker.scale.z = 0.2;

        marker.scale.x = 0.5;
        marker.scale.y = 0.5;
        marker.scale.z = 0.5;


        marker.color.r = 0.0;
        marker.color.g = 0.0;
        marker.color.b = 1.0;
        marker.color.a = 1.0;  // 不透明
        marker.lifetime = ros::Duration(0);  // 设置为0，Marker将一直存在

        marker_array.markers.push_back(marker);
    }

    marker_pub_.publish(marker_array);
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "target_visualization");
    TargetVisualization tv;
    ros::spin();
    return 0;
}