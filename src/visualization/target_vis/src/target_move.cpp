#include <vector>
#include <ros/ros.h>
#include <target_decy/Target.h>
#include <target_decy/TargetArray.h>




int main(int argc, char** argv) {
    ros::init(argc, argv, "target_move");
    ros::NodeHandle nh;

    // 发布者：话题 "target_info"，消息类型 TargetArray
    ros::Publisher target_pub = nh.advertise<target_decy::TargetArray>("target_info", 10);

    ros::Rate loop_rate(1); // 设置循环频率为1Hz

    while (ros::ok()) {
        // 构造示例目标数据
        target_decy::Target target1;
        target1.position_x = 10;
        target1.position_y = 15;
        target1.grid_x = 3.0;
        target1.grid_y = 4.0;
        target1.time_stamp = ros::Time::now().toSec();

        target_decy::Target target2;
        target2.position_x = -18;
        target2.position_y = 15;
        target2.grid_x = 7.0;
        target2.grid_y = 8.0;
        target2.time_stamp = ros::Time::now().toSec();

       
        target_decy::Target target3;
        target3.position_x = -15;
        target3.position_y = -18;
        target3.grid_x = 7.0;
        target3.grid_y = 8.0;
        target3.time_stamp = ros::Time::now().toSec();

        target_decy::TargetArray target_array;
        target_array.targets.push_back(target1);
        target_array.targets.push_back(target2);
        target_array.targets.push_back(target3);

        // 发布目标信息
        target_pub.publish(target_array);

        ros::spinOnce();
        loop_rate.sleep();
    }

    return 0;
}
