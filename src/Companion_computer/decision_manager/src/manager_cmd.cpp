#include <Eigen/Eigen>
#include <quadrotor_msgs/PositionCommand.h>
#include <ros/ros.h>
#include "DubinsManeuver2d.hpp"
#include <cmath>
#include <limits>

int main(int argc, char **argv)
{
  ros::init(argc, argv, "quad_sim_example");
  ros::NodeHandle nh("~");

  ros::Publisher cmd_pub = nh.advertise<quadrotor_msgs::PositionCommand>("position_cmd", 10);

  ros::Duration(2.0).sleep();
  double x;

  nh.param("cmdx", x, 5.0); // 设置飞行范围为-5m到5m

  double init_x, init_y, init_z;
  nh.param("init_x_", init_x, 0.0);
  nh.param("init_y_", init_y, 0.0);
  nh.param("init_z_", init_z, 1.0);

  std::vector<State2d> waypoints = {
    State2d(init_x, init_y, 0),
    State2d(init_x + 30, init_y, M_PI / 2),
    State2d(init_x + 30, init_y + 30, M_PI),
    State2d(init_x, init_y + 30, -M_PI / 2)
  };

  size_t current_wp = 0;
  double rhoMin = 1.0;
  std::vector<State2d> dubins_path;
  DubinsManeuver2d maneuver(waypoints[current_wp], waypoints[(current_wp + 1) % waypoints.size()], rhoMin);
  dubins_path = maneuver.getSamplingPoints(0.1);

  size_t path_index = 0;

  while (ros::ok())
  {
    if (path_index >= dubins_path.size())
    {
      current_wp = (current_wp + 1) % waypoints.size();
      maneuver = DubinsManeuver2d(waypoints[current_wp], waypoints[(current_wp + 1) % waypoints.size()], rhoMin);
      dubins_path = maneuver.getSamplingPoints(0.1);
      path_index = 0;
    }

    const auto& point = dubins_path[path_index];
    quadrotor_msgs::PositionCommand cmd;
    cmd.position.x = point.x;
    cmd.position.y = point.y;
    cmd.position.z = init_z;
    cmd.yaw = point.theta;
    cmd_pub.publish(cmd);

    ros::Duration(0.1).sleep();
    ros::spinOnce();
    path_index++;
  }

  return 0;
}

