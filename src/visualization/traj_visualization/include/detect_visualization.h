#ifndef DETECT_VISUALIZATION_H
#define DETECT_VISUALIZATION_H

#include <ros/ros.h>
#include "SensorPorperty.h"
#include <nav_msgs/Odometry.h>
#include <nav_msgs/OccupancyGrid.h>
#include <tf/transform_datatypes.h>
#include <Eigen/Dense>
#include <mutex>
#include <boost/bind.hpp>

class TrajectoryVisualization {
public:
    TrajectoryVisualization(ros::NodeHandle& nh);

    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg, int colorValue);
    void updateGrid(const nav_msgs::Odometry::ConstPtr& msg, int colorValue);

private:
    ros::NodeHandle& nh_;
    SensorPorperty sensor_; 

    int drone_count_;
    std::vector<ros::Subscriber> odom_subs_;
    ros::Publisher grid_pub_;
    nav_msgs::OccupancyGrid grid_;
    std::mutex grid_mutex_;
};

#endif // DETECT_VISUALIZATION_H
