#pragma once
#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>
#include <target_decy/TargetArray.h>

class TargetVisualization {
public:
    TargetVisualization();
private:
    void targetCallback(const target_decy::TargetArray::ConstPtr& msg);

    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Publisher marker_pub_;
};