#include <ros/ros.h>
#include <obstacle_decy/ObstacleArray.h>

int main(int argc, char** argv) {
    ros::init(argc, argv, "obstacle_node");
    ros::NodeHandle nh;

    ros::Publisher obstacle_pub =
        nh.advertise<obstacle_decy::ObstacleArray>("obstacle_info", 10);

    // 示例障碍物数据
    obstacle_decy::Obstacle obs1;
    obs1.position_x = 15.0;
    obs1.position_y = 15.0;
    obs1.radius = 2.5;
    obs1.time_stamp = ros::Time::now().toSec();

    obstacle_decy::Obstacle obs2;
    obs2.position_x =  -10.0;
    obs2.position_y = -5.0;
    obs2.radius = 2.5;
    obs2.time_stamp = ros::Time::now().toSec();

    obstacle_decy::Obstacle obs3;
    obs3.position_x =  5.0;
    obs3.position_y =  5.0;
    obs3.radius = 2.5;
    obs3.time_stamp = ros::Time::now().toSec();

    obstacle_decy::Obstacle obs4;
    obs4.position_x =   10.0;
    obs4.position_y = -5.0;
    obs4.radius = 2.5;
    obs4.time_stamp = ros::Time::now().toSec();

    obstacle_decy::Obstacle obs5;
    obs5.position_x = -10.0;
    obs5.position_y = 15.0;
    obs5.radius = 3.0;
    obs5.time_stamp = ros::Time::now().toSec();

    obstacle_decy::ObstacleArray obstacle_array;
    obstacle_array.obstacles.push_back(obs1);
    obstacle_array.obstacles.push_back(obs2);
    obstacle_array.obstacles.push_back(obs3);
    obstacle_array.obstacles.push_back(obs4);
    obstacle_array.obstacles.push_back(obs5);

    // 发布障碍物信息
    obstacle_pub.publish(obstacle_array);


    ros::Rate rate(1); // 设置发布频率为1Hz
    while (ros::ok()) {
        // 更新时间戳
        for (auto& obs : obstacle_array.obstacles) {
            obs.time_stamp = ros::Time::now().toSec();
        }

        // 发布障碍物信息
        obstacle_pub.publish(obstacle_array);



        ros::spinOnce();
        rate.sleep();
    }

    ros::spin();
    return 0;
}