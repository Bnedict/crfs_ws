#pragma once
#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>
#include <obstacle_decy/ObstacleArray.h>

class ObstacleVisualization {
public:
    ObstacleVisualization();

private:
    void obstacleCallback(const obstacle_decy::ObstacleArray::ConstPtr& msg);

    ros::NodeHandle nh_;
    ros::Subscriber sub_;
    ros::Publisher marker_pub_;
};
