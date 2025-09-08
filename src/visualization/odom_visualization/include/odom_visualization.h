#pragma once
#include <ros/ros.h>
#include <tf/transform_broadcaster.h>
#include "nav_msgs/Odometry.h"
#include "quadrotor_msgs/PositionCommand.h"
#include "geometry_msgs/PoseStamped.h"
#include "nav_msgs/Path.h"
#include "visualization_msgs/Marker.h"
#include "sensor_msgs/Range.h"
#include "armadillo"

class OdomVisualization
{
public:
  OdomVisualization();
  ~OdomVisualization();

private:
  // Node handle, publishers and subscribers
  ros::NodeHandle nh_;
  ros::Subscriber sub_odom_;
  ros::Subscriber sub_cmd_;
  ros::Publisher posePub_;
  ros::Publisher pathPub_;
  ros::Publisher velPub_;
  ros::Publisher covPub_;
  ros::Publisher covVelPub_;
  ros::Publisher trajPub_;
  ros::Publisher sensorPub_;
  ros::Publisher meshPub_;
  ros::Publisher heightPub_;
  tf::TransformBroadcaster broadcaster_;

  // 参数和临时变量
  bool cross_config_, tf45_, cov_pos_, cov_vel_, cov_color_, origin_, isOriginSet_;
  double cov_scale_, color_r_, color_g_, color_b_, color_a_, scale_;
  std::string mesh_resource_, frame_id_;
  int drone_id_;
  arma::colvec poseOrigin_;

  // ROS 消息对象
  geometry_msgs::PoseStamped poseROS_;
  nav_msgs::Path pathROS_;
  visualization_msgs::Marker velROS_, covROS_, covVelROS_, trajROS_, sensorROS_, meshROS_;
  sensor_msgs::Range heightROS_;

  // 回调函数
  void odomCallback(const nav_msgs::Odometry::ConstPtr& msg);
  void cmdCallback(const quadrotor_msgs::PositionCommand& cmd);
};
