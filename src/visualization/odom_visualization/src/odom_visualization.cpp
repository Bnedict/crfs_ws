#include "odom_visualization.h"
#include "pose_utils.h"
#include <iostream>
#include <string>

using namespace arma;
using namespace std;

OdomVisualization::OdomVisualization() : isOriginSet_(false), poseOrigin_(6, fill::zeros)
{
  // 初始化节点句柄和参数
  ros::NodeHandle nh_private("~");
  nh_private.param("mesh_resource", mesh_resource_, std::string("package://odom_visualization/meshes/hummingbird.mesh"));
  nh_private.param("color/r", color_r_, 1.0);
  nh_private.param("color/g", color_g_, 0.0);
  nh_private.param("color/b", color_b_, 0.0);
  nh_private.param("color/a", color_a_, 1.0);
  nh_private.param("origin", origin_, false);
  nh_private.param("robot_scale", scale_, 2.0);
  nh_private.param("frame_id", frame_id_, std::string("world"));
  nh_private.param("cross_config", cross_config_, false);
  nh_private.param("tf45", tf45_, false);
  nh_private.param("covariance_scale", cov_scale_, 100.0);
  nh_private.param("covariance_position", cov_pos_, false);
  nh_private.param("covariance_velocity", cov_vel_, false);
  nh_private.param("covariance_color", cov_color_, false);
  nh_private.param("drone_id", drone_id_, -1);

  nh_=ros::NodeHandle("~");
  // 初始化订阅者和发布者
  sub_odom_ = nh_.subscribe("odom", 100, &OdomVisualization::odomCallback, this);
  sub_cmd_ = nh_.subscribe("cmd", 100, &OdomVisualization::cmdCallback, this);
  posePub_ = nh_.advertise<geometry_msgs::PoseStamped>("pose", 100, true);
  pathPub_ = nh_.advertise<nav_msgs::Path>("path", 100, true);
  velPub_ = nh_.advertise<visualization_msgs::Marker>("velocity", 100, true);
  covPub_ = nh_.advertise<visualization_msgs::Marker>("covariance", 100, true);
  covVelPub_ = nh_.advertise<visualization_msgs::Marker>("covariance_velocity", 100, true);
  trajPub_ = nh_.advertise<visualization_msgs::Marker>("trajectory", 100, true);
  sensorPub_ = nh_.advertise<visualization_msgs::Marker>("sensor", 100, true);
  meshPub_ = nh_.advertise<visualization_msgs::Marker>("robot", 100, true);
  heightPub_ = nh_.advertise<sensor_msgs::Range>("height", 100, true);
}

OdomVisualization::~OdomVisualization()
{
  // 析构函数
}

void OdomVisualization::odomCallback(const nav_msgs::Odometry::ConstPtr& msg)
{
  if (msg->header.frame_id == "null")
    return;

  colvec pose(6);
  pose(0) = msg->pose.pose.position.x;
  pose(1) = msg->pose.pose.position.y;
  pose(2) = msg->pose.pose.position.z;
  colvec q(4);
  q(0) = msg->pose.pose.orientation.w;
  q(1) = msg->pose.pose.orientation.x;
  q(2) = msg->pose.pose.orientation.y;
  q(3) = msg->pose.pose.orientation.z;
  pose.rows(3, 5) = R_to_ypr(quaternion_to_R(q));
  colvec vel(3);
  vel(0) = msg->twist.twist.linear.x;
  vel(1) = msg->twist.twist.linear.y;
  vel(2) = msg->twist.twist.linear.z;

  if (origin_ && !isOriginSet_)
  {
    isOriginSet_ = true;
    poseOrigin_ = pose;
  }
  if (origin_)
  {
    vel = trans(ypr_to_R(pose.rows(3, 5))) * vel;
    pose = pose_update(pose_inverse(poseOrigin_), pose);
    vel = ypr_to_R(pose.rows(3, 5)) * vel;
  }

  // 发布位姿
  poseROS_.header = msg->header;
  poseROS_.header.frame_id = "world";
  poseROS_.pose.position.x = pose(0);
  poseROS_.pose.position.y = pose(1);
  poseROS_.pose.position.z = pose(2);
  q = R_to_quaternion(ypr_to_R(pose.rows(3, 5)));
  poseROS_.pose.orientation.w = q(0);
  poseROS_.pose.orientation.x = q(1);
  poseROS_.pose.orientation.y = q(2);
  poseROS_.pose.orientation.z = q(3);
  posePub_.publish(poseROS_);

  // Velocity
  colvec yprVel(3);
  yprVel(0) =  atan2(vel(1), vel(0));
  yprVel(1) = -atan2(vel(2), norm(vel.rows(0,1),2));
  yprVel(2) = 0;
  q = R_to_quaternion(ypr_to_R(yprVel));    
  velROS_.header.frame_id = string("world");
  velROS_.header.stamp = msg->header.stamp;
  velROS_.ns = string("velocity");
  velROS_.id = 0;
  velROS_.type = visualization_msgs::Marker::ARROW;
  velROS_.action = visualization_msgs::Marker::ADD;
  velROS_.pose.position.x = pose(0);
  velROS_.pose.position.y = pose(1);
  velROS_.pose.position.z = pose(2);
  velROS_.pose.orientation.w = q(0);
  velROS_.pose.orientation.x = q(1);
  velROS_.pose.orientation.y = q(2);
  velROS_.pose.orientation.z = q(3);      
  velROS_.scale.x = norm(vel, 2); 
  velROS_.scale.y = 0.05;
  velROS_.scale.z = 0.05;
  velROS_.color.a = 1.0;
  velROS_.color.r = color_r_;
  velROS_.color.g = color_g_;
  velROS_.color.b = color_b_;
  velPub_.publish(velROS_);

  // Path
  static ros::Time prevt = msg->header.stamp;
  if ((msg->header.stamp - prevt).toSec() > 0.1)
  {
    prevt = msg->header.stamp;
    pathROS_.header = poseROS_.header;
    pathROS_.poses.push_back(poseROS_);
    pathPub_.publish(pathROS_);
  }

  // Covariance color
  double r = 1;
  double g = 1;
  double b = 1;
  bool G = msg->twist.covariance[33];
  bool V = msg->twist.covariance[34];
  bool L = msg->twist.covariance[35];
  if (cov_color_)
  {
    r = G;
    g = V;
    b = L;
  }
  
  // Covariance Position
  if (cov_pos_)
  {
    mat P(6,6);
    for (int j = 0; j < 6; j++)
      for (int i = 0; i < 6; i++)
        P(i,j) = msg->pose.covariance[i+j*6];
    colvec eigVal;
    mat    eigVec;
    eig_sym(eigVal, eigVec, P.submat(0,0,2,2));
    if (det(eigVec) < 0)
    {
      for (int k = 0; k < 3; k++)
      {
        mat eigVecRev = eigVec;
        eigVecRev.col(k) *= -1;
        if (det(eigVecRev) > 0)
        {
          eigVec = eigVecRev;
          break;
        }
      }
    }
    covROS_.header.frame_id = string("world");
    covROS_.header.stamp = msg->header.stamp;
    covROS_.ns = string("covariance");
    covROS_.id = 0;
    covROS_.type = visualization_msgs::Marker::SPHERE;
    covROS_.action = visualization_msgs::Marker::ADD;
    covROS_.pose.position.x = pose(0);
    covROS_.pose.position.y = pose(1);
    covROS_.pose.position.z = pose(2);
    q = R_to_quaternion(eigVec);
    covROS_.pose.orientation.w = q(0);
    covROS_.pose.orientation.x = q(1);
    covROS_.pose.orientation.y = q(2);
    covROS_.pose.orientation.z = q(3);      
    covROS_.scale.x = sqrt(eigVal(0))*cov_scale_;
    covROS_.scale.y = sqrt(eigVal(1))*cov_scale_;
    covROS_.scale.z = sqrt(eigVal(2))*cov_scale_;
    covROS_.color.a = 0.4;
    covROS_.color.r = r * 0.5;
    covROS_.color.g = g * 0.5;
    covROS_.color.b = b * 0.5;
    covPub_.publish(covROS_);
  }

  // Covariance Velocity
  if (cov_vel_)
  {
    mat P(3,3);
    for (int j = 0; j < 3; j++)
      for (int i = 0; i < 3; i++)
        P(i,j) = msg->twist.covariance[i+j*6];
    mat R = ypr_to_R(pose.rows(3,5));
    P = R * P * trans(R);
    colvec eigVal;
    mat    eigVec;
    eig_sym(eigVal, eigVec, P);
    if (det(eigVec) < 0)
    {
      for (int k = 0; k < 3; k++)
      {
        mat eigVecRev = eigVec;
        eigVecRev.col(k) *= -1;
        if (det(eigVecRev) > 0)
        {
          eigVec = eigVecRev;
          break;
        }
      }
    }
    covVelROS_.header.frame_id = string("world");
    covVelROS_.header.stamp = msg->header.stamp;
    covVelROS_.ns = string("covariance_velocity");
    covVelROS_.id = 0;
    covVelROS_.type = visualization_msgs::Marker::SPHERE;
    covVelROS_.action = visualization_msgs::Marker::ADD;
    covVelROS_.pose.position.x = pose(0);
    covVelROS_.pose.position.y = pose(1);
    covVelROS_.pose.position.z = pose(2);
    q = R_to_quaternion(eigVec);
    covVelROS_.pose.orientation.w = q(0);
    covVelROS_.pose.orientation.x = q(1);
    covVelROS_.pose.orientation.y = q(2);
    covVelROS_.pose.orientation.z = q(3);      
    covVelROS_.scale.x = sqrt(eigVal(0))*cov_scale_;
    covVelROS_.scale.y = sqrt(eigVal(1))*cov_scale_;
    covVelROS_.scale.z = sqrt(eigVal(2))*cov_scale_;
    covVelROS_.color.a = 0.4;
    covVelROS_.color.r = r;
    covVelROS_.color.g = g;
    covVelROS_.color.b = b;
    covVelPub_.publish(covVelROS_);
  }

  // Color Coded Trajectory
  static colvec ppose = pose;
  static ros::Time pt = msg->header.stamp;
  ros::Time t = msg->header.stamp;
  if ((t - pt).toSec() > 0.5)
  {
    trajROS_.header.frame_id = string("world");
    trajROS_.header.stamp    = ros::Time::now();
    trajROS_.ns              = string("trajectory");
    trajROS_.type            = visualization_msgs::Marker::LINE_LIST;
    trajROS_.action          = visualization_msgs::Marker::ADD;  
    trajROS_.pose.position.x    = 0;
    trajROS_.pose.position.y    = 0;
    trajROS_.pose.position.z    = 0;  
    trajROS_.pose.orientation.w = 1;  
    trajROS_.pose.orientation.x = 0;  
    trajROS_.pose.orientation.y = 0;  
    trajROS_.pose.orientation.z = 0;
    trajROS_.scale.x = 0.1;
    trajROS_.scale.y = 0;
    trajROS_.scale.z = 0;
    trajROS_.color.r = 0.0;
    trajROS_.color.g = 1.0;
    trajROS_.color.b = 0.0;
    trajROS_.color.a = 0.8;  
    geometry_msgs::Point p;          
    p.x = ppose(0);
    p.y = ppose(1);
    p.z = ppose(2);
    trajROS_.points.push_back(p);   
    p.x = pose(0);
    p.y = pose(1);
    p.z = pose(2);
    trajROS_.points.push_back(p);    
    std_msgs::ColorRGBA color;
    color.r = r;
    color.g = g;
    color.b = b;
    color.a = 1;
    trajROS_.colors.push_back(color);
    trajROS_.colors.push_back(color);
    ppose = pose;
    pt = t;
    trajPub_.publish(trajROS_);
  }

  // Sensor availability
  sensorROS_.header.frame_id = string("world");
  sensorROS_.header.stamp    = msg->header.stamp;
  sensorROS_.ns              = string("sensor");
  sensorROS_.type            = visualization_msgs::Marker::TEXT_VIEW_FACING;
  sensorROS_.action          = visualization_msgs::Marker::ADD;  
  sensorROS_.pose.position.x = pose(0);
  sensorROS_.pose.position.y = pose(1);
  sensorROS_.pose.position.z = pose(2) + 1.0;
  sensorROS_.pose.orientation.w = q(0);
  sensorROS_.pose.orientation.x = q(1);
  sensorROS_.pose.orientation.y = q(2);
  sensorROS_.pose.orientation.z = q(3);      
  string strG = G?string(" GPS "):string("");
  string strV = V?string(" Vision "):string("");
  string strL = L?string(" Laser "):string("");
  sensorROS_.text = "| " + strG + strV + strL + " |";
  sensorROS_.color.a = 1.0;
  sensorROS_.color.r = 1.0;
  sensorROS_.color.g = 1.0;
  sensorROS_.color.b = 1.0;
  sensorROS_.scale.z = 0.5;
  sensorPub_.publish(sensorROS_);

  // Laser height measurement
  double H = msg->twist.covariance[32];
  heightROS_.header.frame_id = string("height");
  heightROS_.header.stamp = msg->header.stamp;
  heightROS_.radiation_type = sensor_msgs::Range::ULTRASOUND;
  heightROS_.field_of_view = 5.0 * M_PI / 180.0;
  heightROS_.min_range = -100;
  heightROS_.max_range =  100;
  heightROS_.range     =  H; 
  heightPub_.publish(heightROS_);

  // Mesh model                                                  
  meshROS_.header.frame_id = frame_id_;
  meshROS_.header.stamp = msg->header.stamp; 
  meshROS_.ns = "mesh";
  meshROS_.id = 0;
  meshROS_.type = visualization_msgs::Marker::MESH_RESOURCE;
  meshROS_.action = visualization_msgs::Marker::ADD;
  meshROS_.pose.position.x = msg->pose.pose.position.x;
  meshROS_.pose.position.y = msg->pose.pose.position.y;
  meshROS_.pose.position.z = msg->pose.pose.position.z;
  q(0) = msg->pose.pose.orientation.w;
  q(1) = msg->pose.pose.orientation.x;
  q(2) = msg->pose.pose.orientation.y;
  q(3) = msg->pose.pose.orientation.z;
  if (cross_config_)
  {
    colvec ypr = R_to_ypr(quaternion_to_R(q));
    ypr(0)    += 45.0*PI/180.0;
    q          = R_to_quaternion(ypr_to_R(ypr)); 
  }  
  meshROS_.pose.orientation.w = q(0);
  meshROS_.pose.orientation.x = q(1);
  meshROS_.pose.orientation.y = q(2);
  meshROS_.pose.orientation.z = q(3);
  meshROS_.scale.x = scale_;
  meshROS_.scale.y = scale_;
  meshROS_.scale.z = scale_;
  meshROS_.color.a = color_a_;
  meshROS_.color.r = color_r_;
  meshROS_.color.g = color_g_;
  meshROS_.color.b = color_b_;
  meshROS_.mesh_resource = mesh_resource_;
  meshPub_.publish(meshROS_);                                                  

  // TF for raw sensor visualization
  if (tf45_)
  {
    tf::Transform transform;
    transform.setOrigin(tf::Vector3(pose(0), pose(1), pose(2)));
    transform.setRotation(tf::Quaternion(q(1), q(2), q(3), q(0)));

    tf::Transform transform45;
    transform45.setOrigin(tf::Vector3(0, 0, 0));
    colvec y45 = zeros<colvec>(3);
    y45(0) = 45.0 * M_PI/180;
    colvec q45 = R_to_quaternion(ypr_to_R(y45));  
    transform45.setRotation(tf::Quaternion(q45(1), q45(2), q45(3), q45(0)));  

    tf::Transform transform90;
    transform90.setOrigin(tf::Vector3(0, 0, 0));
    colvec p90 = zeros<colvec>(3);
    p90(1) = 90.0 * M_PI/180;
    colvec q90 = R_to_quaternion(ypr_to_R(p90));  
    transform90.setRotation(tf::Quaternion(q90(1), q90(2), q90(3), q90(0)));  

    string base_s   = drone_id_ == -1 ? string("base")   : string("base")  +std::to_string(drone_id_);
    string laser_s  = drone_id_ == -1 ? string("laser")  : string("laser") +std::to_string(drone_id_);
    string vision_s = drone_id_ == -1 ? string("vision") : string("vision")+std::to_string(drone_id_);
    string height_s = drone_id_ == -1 ? string("height") : string("height")+std::to_string(drone_id_);


    broadcaster_.sendTransform(tf::StampedTransform(transform,   msg->header.stamp, string("world"), base_s));      
    broadcaster_.sendTransform(tf::StampedTransform(transform45, msg->header.stamp, base_s, laser_s));          
    broadcaster_.sendTransform(tf::StampedTransform(transform45, msg->header.stamp, base_s, vision_s));          
    broadcaster_.sendTransform(tf::StampedTransform(transform90, msg->header.stamp, base_s, height_s));          
  } 
}

void OdomVisualization::cmdCallback(const quadrotor_msgs::PositionCommand& cmd)
{
  if (cmd.header.frame_id == "null")
    return;

  colvec pose(6);
  pose(0) = cmd.position.x;
  pose(1) = cmd.position.y;
  pose(2) = cmd.position.z;
  colvec q(4, fill::zeros);
  q(0) = 1.0;
  pose.rows(3, 5) = R_to_ypr(quaternion_to_R(q));

  // 发布网格模型
  meshROS_.header.frame_id = frame_id_;
  meshROS_.header.stamp = cmd.header.stamp;
  meshROS_.ns = "mesh";
  meshROS_.id = 0;
  meshROS_.type = visualization_msgs::Marker::MESH_RESOURCE;
  meshROS_.action = visualization_msgs::Marker::ADD;
  meshROS_.pose.position.x = cmd.position.x;
  meshROS_.pose.position.y = cmd.position.y;
  meshROS_.pose.position.z = cmd.position.z;

  if (cross_config_)
  {
    colvec ypr = R_to_ypr(quaternion_to_R(q));
    ypr(0) += 45.0 * M_PI / 180.0;
    q = R_to_quaternion(ypr_to_R(ypr));
  }
  meshROS_.pose.orientation.w = q(0);
  meshROS_.pose.orientation.x = q(1);
  meshROS_.pose.orientation.y = q(2);
  meshROS_.pose.orientation.z = q(3);
  meshROS_.scale.x = 2.0;
  meshROS_.scale.y = 2.0;
  meshROS_.scale.z = 2.0;
  meshROS_.color.a = color_a_;
  meshROS_.color.r = color_r_;
  meshROS_.color.g = color_g_;
  meshROS_.color.b = color_b_;
  meshROS_.mesh_resource = mesh_resource_;
  meshPub_.publish(meshROS_);
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "odom_visualization");
  OdomVisualization ov;
  ros::spin();
  return 0;
}
