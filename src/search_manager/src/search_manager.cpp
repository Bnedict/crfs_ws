#include "search_manager/search_manager.h"
#include "ros/ros.h"
#include "custom_msgs/AgentState.h"
#include "custom_msgs/CommunicationData.h"
#include "custom_msgs/TargetInfo.h"
#include "custom_msgs/AgentStateList.h"
#include "search_env/search_environment.h"
#include "dmpc/dmpc.h"
#include <tf/tf.h>


SearchManager::SearchManager() {}
SearchManager::~SearchManager() {}

// 设定上次回调的时间
ros::Time last_agent_msg_time(0);
ros::Time last_odom_msg_time(0);

void SearchManager::init(ros::NodeHandle &nh) {
    ros::NodeHandle nh_("~");
    //读取AgentParam参数
    nh_.getParam("agent_id", agent_param_.agent_id_);
    nh_.getParam("agent_num", agent_param_.agent_num_);
    nh_.getParam("agent_type", agent_param_.agent_type_);
    nh_.getParam("agent_task", agent_param_.agent_task_);
    nh_.getParam("history_size", agent_param_.history_size_);
    nh_.getParam("agent_range", agent_param_.agent_range_);
    agent_param_.agent_id_ = agent_param_.agent_id_ -1;
    

    // 打印参数
    ROS_INFO("agent_id: %d", agent_param_.agent_id_);
    ROS_INFO("agent_num: %d", agent_param_.agent_num_);
    ROS_INFO("agent_type: %d", agent_param_.agent_type_);
    ROS_INFO("agent_task: %d", agent_param_.agent_task_);
    ROS_INFO("history_size: %d", agent_param_.history_size_);
    ROS_INFO("agent_range: %f", agent_param_.agent_range_);

    //初始化无人机自身消息的发布者
    agent_msg_pub_ = nh_.advertise<custom_msgs::CommunicationData>("/drone_"+std::to_string(agent_param_.agent_id_ + 1)+"_communication_data", 10);
    //初始化订阅其他无人机消息的订阅者
    for (int i = 0; i < agent_param_.agent_num_; ++i) 
    {
        if(i != agent_param_.agent_id_)
        {
            std::string topic_name = "/drone_" + std::to_string(i + 1) + "_communication_data";
            ROS_INFO("Subscribing to topic: %s", topic_name.c_str()); // 添加打印
            agent_msg_subs_.emplace_back(nh_.subscribe(topic_name, 10, &SearchManager::agentMsgCallback, this));
        }
    }

    //初始化无人机里程计信息订阅者
    odom_sub_ = nh_.subscribe("odom", 100, &SearchManager::agentOdomCallback, this);
    //初始化目标点订阅者
    target_sub_ = nh_.subscribe("/inner/information/object_computation", 10, &SearchManager::targetMsgCallback, this);
    //向飞控发送路径点
    //traj_plan_pub_ = nh.advertise<eometry_msgs::PoseArray>("/trajectory", 10);
    //初始化env
    env = std::make_shared<SearchEnvironment>();
    //传递指针给env：
    env->setAgentsStateHistory(&agents_state_history_);
    env->setTargetsInfo(&targets_info_); 
    env->setAgentParam(&agent_param_);
    env->initEnv(nh_); 
    //初始化sensor_porperty
    //sensor_porperty_ = std::make_shared<SensorPorperty>(nh_);
    //初始化dmpc
    dmpc = std::make_unique<DMPC>();
    //传递指针给dmpc：
    dmpc->setAgentsStateHistory(&agents_state_history_);
    dmpc->setAgentParam(&agent_param_);
    dmpc->setEnvironment(env);
    dmpc->initDmpc(nh_);
    //初始化存储无人机历史数据的数组
    agents_state_history_.resize(agent_param_.agent_num_, std::deque<AgentState>(agent_param_.history_size_));
    for (int i = 0; i < agent_param_.agent_num_; ++i) {
        for (int t = 0; t < agent_param_.history_size_; ++t) {
            agents_state_history_[i][t].position = Eigen::Vector3d(0, 0, 0);
            agents_state_history_[i][t].grid = Eigen::Vector3i(0, 0, 0);
            agents_state_history_[i][t].velocity = Eigen::Vector3d(0, 0, 0);
            agents_state_history_[i][t].yaw = 0.0;
            agents_state_history_[i][t].time_stamp = ros::Time::now();  // 初始化为无效时间戳
        }
    }
    history_index_.resize(agent_param_.agent_num_, 0);
    agents_state_history_.resize(agent_param_.agent_num_);
    comm_history_index_.resize(agent_param_.agent_num_, 0);
    //初始化target_info_（测试用） 这三个点和仿真的点位置一样
    // 创建并初始化3个目标点(实际坐标)
    std::vector<Eigen::Vector3d> positions = {
        {10, 15, 0},
        {-18, 15, 0},
        {-15, -18, 0}
    };
    for (const auto& pos : positions) {
        Target target;
        target.position = pos;
        env->posToIndex(pos, target.grid);
        target.time_stamp = ros::Time::now();
        targets_info_.push_back(target);
    }
    //初始化dmpc决策点发布者
    //dmpc_pub_ = nh.advertise<geometry_msgs::PointStamped>("/dmpc/decision_point", 10);
}


void SearchManager::targetMsgCallback(const custom_msgs::ObjectComputation::ConstPtr& msg){
    int target_num = msg->objs.size();

    for(int i = 0; i < target_num; i++){
        Target target;
        //将毫米转换为米
        double x = msg->objs[i].x / 1000.0;
        double y = msg->objs[i].y / 1000.0;
        double z = msg->objs[i].z / 1000.0;
        target.position = Eigen::Vector3d(x, y, z);
        env->posToIndex(target.position, target.grid);
        target.time_stamp = msg->header.stamp;
        targets_info_.push_back(target);
        ROS_INFO("Received target %d: pos(%.2f, %.2f, %.2f)", i, x, y, z);
    }
}
void SearchManager::agentMsgCallback(const custom_msgs::CommunicationData::ConstPtr& msg) {
    ros::Time now = ros::Time::now();
    if ((now - last_agent_msg_time).toSec() < 1.0) {
        return;  // 限制频率为 1Hz
    }
    last_agent_msg_time = now;

    int uav_id = agent_param_.agent_id_;
    int history_size = agent_param_.history_size_;

    //uav_com_type：0、1 0:只更新接收到消息的无人机的信息 1：从其他无人机那儿更新所有的信息
    if (msg->sender_id != uav_id) {
        ROS_INFO("Received CommunicationData from agent %d", msg->sender_id);

        // 遍历所有无人机 ID
    for (int agent_id = 0; agent_id < agent_param_.agent_num_; ++agent_id) {
        if (agent_id == uav_id) {
            continue;  // 跳过当前无人机 ID
        }

        // 1. 获取本地存储的最大时间戳 (time1)
        double time1 = 0.0;
        for (const auto& state : agents_state_history_[agent_id]) {
            if (state.time_stamp.toSec() > time1) {
                time1 = state.time_stamp.toSec();
            }
        }

        // 2. 获取通信数据中的最大时间戳 (time2)
        double time2 = 0.0;
        for (const auto& time_step : msg->agents_history) {
            for (const auto& received_state : time_step.history) {
                if (received_state.agent_id == agent_id && received_state.time_stamp.toSec() > time2) {
                    time2 = received_state.time_stamp.toSec();
                }
            }
        }

        // 3. 如果 time2 > time1，则更新本地存储 //当前无人机:agent_id
        if (time2 > time1) {
            ROS_INFO("Updating history for agent %d (time1: %f, time2: %f)", agent_id, time1, time2);
            std::deque<AgentState> updated_history; // 临时存储更新数据

            // 遍历 msg 里该无人机的所有历史时间步数据
            for (const auto& time_step : msg->agents_history) {
                for (const auto& received_state : time_step.history) {
                    if (received_state.agent_id == agent_id) {
                        AgentState new_state;
                        new_state.grid = Eigen::Vector3i(received_state.grid_x, received_state.grid_y, 0);
                        env->indexToPos(new_state.grid, new_state.position);
                        new_state.yaw = received_state.yaw;
                        new_state.time_stamp = received_state.time_stamp;
                        updated_history.push_back(new_state);
                    }
                }
            }

            if (!updated_history.empty()) {  // 只有当接收到数据时，才替换
                agents_state_history_[agent_id] = updated_history;
                while (agents_state_history_[agent_id].size() > history_size) {
                    agents_state_history_[agent_id].erase(agents_state_history_[agent_id].begin());  // 只移除多余的数据
                }
                ROS_INFO("Updated history for agent %d, total steps stored: %lu", agent_id, agents_state_history_[agent_id].size());
            } else {
                ROS_WARN("No valid data received for agent %d, keeping old data!", agent_id);
            }
        }
    }

        // 更新目标信息
        for (const auto& target : msg->targets_info) {
            bool updated = false;
            Eigen::Vector3i received_grid(target.grid_x, target.grid_y, 0);

            for (auto& local_target : targets_info_) {
                if (local_target.grid == received_grid) {
                    // 如果目标位置相同，按时间戳更新
                    if (target.grid_x == local_target.grid[0] && target.grid_y == local_target.grid[1]){
                    if (target.time_stamp > local_target.time_stamp) {
                        local_target.grid = received_grid;
                        env->indexToPos(received_grid, local_target.position);
                        local_target.time_stamp = target.time_stamp;
                    }
                    updated = true;
                    break;
                }
            }
            }

            if (!updated) {
                Target new_target;
                new_target.grid = received_grid;
                env->indexToPos(received_grid, new_target.position);
                new_target.time_stamp = target.time_stamp;
                targets_info_.push_back(new_target);
            }
        }
    //根据通信数据更新被探索的栅格区域：
    env->setOtherAgentsCoveredGrid();
}
}

//接收到本地无人机的里程计信息将信息存储到AgentState中
// void SearchManager::agentOdomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
//     ros::Time now = ros::Time::now();
//     if ((now - last_odom_msg_time).toSec() < 0.01) {
//         return;  // 限制频率为 1Hz
//     }
//     last_odom_msg_time = now;
//     int uav_id = agent_param_.agent_id_;
//     int history_size = agent_param_.history_size_;
//     Eigen::Vector3d odom_position(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
//     Eigen::Vector3d odom_velocity(msg->twist.twist.linear.x,msg->twist.twist.linear.y,msg->twist.twist.linear.z);
//     if (uav_id >= 0 && uav_id < agents_state_history_.size()) {
//         int index = history_index_[uav_id];
//         if (index < agents_state_history_[uav_id].size()) {
//         env->posToIndex(odom_position, agents_state_history_[uav_id][index].grid);
//         agents_state_history_[uav_id][index].position = odom_position;
//         agents_state_history_[uav_id][index].yaw = tf::getYaw(msg->pose.pose.orientation);
//         agents_state_history_[uav_id][index].velocity = odom_velocity;
//         agents_state_history_[uav_id][index].time_stamp = ros::Time::now();
//         }
//         history_index_[uav_id] = (index + 1) % history_size;
//     }
//     agentMsgPublish();
// }

void SearchManager::agentOdomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    ros::Time now = ros::Time::now();
    if ((now - last_odom_msg_time).toSec() < 0.01) {
        return;  // 限制频率为 1Hz
    }
    last_odom_msg_time = now;
    int uav_id = agent_param_.agent_id_;
    int history_size = agent_param_.history_size_;
    Eigen::Vector3d odom_position(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    Eigen::Vector3d odom_velocity(msg->twist.twist.linear.x,msg->twist.twist.linear.y,msg->twist.twist.linear.z);
    if (uav_id >= 0 && uav_id < agents_state_history_.size()) {
        AgentState new_state;
        env->posToIndex(odom_position, new_state.grid);
        new_state.position = odom_position;
        new_state.yaw = tf::getYaw(msg->pose.pose.orientation);
        new_state.velocity = odom_velocity;
        new_state.time_stamp = ros::Time::now();
        agents_state_history_[uav_id].push_back(new_state);
        if (agents_state_history_[uav_id].size() > history_size) {
            agents_state_history_[uav_id].pop_front();
        }
    }
    agentMsgPublish();
}

//目标信息回调函数（检测到目标将目标信息存储到TargetInfo数组)
//targetMsgCallback()
/*
void SearchManager::targetInfoCallback(){

}
*/


void SearchManager::agentMsgPublish() {
    //发布无人机的msg信息
    int uav_id = agent_param_.agent_id_;
    int history_size = agent_param_.history_size_;
    custom_msgs::CommunicationData msg;
    msg.sender_id = uav_id;
    // 发送存储所有无人机状态的数组
    msg.agents_history.resize(history_size);
    for (size_t t = 0; t < history_size; ++t) {
        msg.agents_history[t].history.resize(agents_state_history_.size());
        for (size_t agent_id = 0; agent_id < agents_state_history_.size(); ++agent_id) {
            msg.agents_history[t].history[agent_id].agent_id = agent_id;
            msg.agents_history[t].history[agent_id].grid_x = agents_state_history_[agent_id][t].grid[0];
            msg.agents_history[t].history[agent_id].grid_y = agents_state_history_[agent_id][t].grid[1];
            msg.agents_history[t].history[agent_id].yaw = agents_state_history_[agent_id][t].yaw;
            msg.agents_history[t].history[agent_id].time_stamp = agents_state_history_[agent_id][t].time_stamp;
        }
    }
    // 发送当前目标信息
    msg.targets_info.resize(targets_info_.size());
    for (size_t i = 0; i < targets_info_.size(); ++i) {
        msg.targets_info[i].grid_x = targets_info_[i].grid[0];
        msg.targets_info[i].grid_y = targets_info_[i].grid[1];
        msg.targets_info[i].time_stamp = targets_info_[i].time_stamp;
    }
    agent_msg_pub_.publish(msg);
    //ROS_INFO("Published CommunicationData from agent %d with full history.", uav_id);
}

void SearchManager::gridDataUpdate(){
    env->updateGridData();
}

void SearchManager::printAgentStateHistory() {
    ROS_INFO("==== Printing Agent State History ====");
    for (size_t agent_id = 0; agent_id < agents_state_history_.size(); ++agent_id) {
        ROS_INFO_STREAM("Agent ID: " << agent_id << ", Current Index: " << comm_history_index_[agent_id]);

        for (size_t t = 0; t < agents_state_history_[agent_id].size(); ++t) {
            const auto& state = agents_state_history_[agent_id][t];

            ROS_INFO_STREAM("  Time Step " << t 
                            << " | TimeStamp: " << state.time_stamp.toSec() 
                            << " | Grid: (" << state.grid(0) << ", " << state.grid(1) << ")" 
                            << " | Position: (" << state.position.x() << ", " << state.position.y() << ")"
                            << " | Yaw: " << state.yaw
                            << " | Velocity: (" << state.velocity.x() << ", " << state.velocity.y() << ", " << state.velocity.z() << ")");
        }
    }
}

void SearchManager::envGridDataPrint(){
    //ROS_INFO("Before calling printGridData()");
    env->printGridData();
    //ROS_INFO("After calling printGridData()");
}

const std::vector<GridData>& SearchManager::envGridDataGet(){
    return env->getGridData();
}

void SearchManager::executeDMPCDecision(bool use_next_target, const PredictState* next_target) {
    if (!dmpc) {
        ROS_WARN("DMPC pointer is null!");
        return;
    }
    
    //设置初始位置模式
    dmpc->setStartPositonMode(use_next_target, next_target);

    ROS_INFO("Starting DMPC decision...");
    std::vector<PredictState> new_trajectory = dmpc->RH_GA();
    
    // 使用互斥锁保护 latest_predict_state_ 的更新
    {
        std::lock_guard<std::mutex> lock(latest_predict_state_mutex_);
        latest_predict_state_ = new_trajectory;
    }
    
    ROS_INFO("DMPC returned trajectory with %zu points", new_trajectory.size());
    
    if (new_trajectory.empty()) {
        ROS_ERROR("DMPC returned empty trajectory!");
    } else {
        for (size_t i = 0; i < new_trajectory.size(); ++i) {
            const auto& pt = new_trajectory[i];
            ROS_INFO("Waypoint %zu: pos(%.2f, %.2f, %.2f), yaw=%.2f", 
                     i, pt.position.x(), pt.position.y(), pt.position.z(), pt.yaw);
        }
    }
}
//返回最新的决策路径点
std::vector<PredictState> SearchManager::latestPredictStateGet() {
    // 使用互斥锁保护 latest_predict_state_ 的读取
    std::lock_guard<std::mutex> lock(latest_predict_state_mutex_);
    return latest_predict_state_;
}
/*
const std::vector<PredictState>& SearchManager::getPredictTrajectory()
{
    return best_predict_sequence_;
}
*/

// const std::vector<std::deque<AgentState>>& SearchManager::agentsStateHistoryGet() const {
//     return agents_state_history_;
// }
const std::vector<std::deque<AgentState>>& SearchManager::agentsStateHistoryGet() const {
    return agents_state_history_;
}


const std::vector<Obstacle>& SearchManager::getObstacles() const {
    return env->obs;
};
