#ifndef SEARCH_MANAGER_H
#define SEARCH_MANAGER_H

#include <ros/ros.h>
#include <vector>
#include <memory>
#include <search_env/search_environment.h>
#include "dmpc/dmpc.h"
#include "custom_msgs/CommunicationData.h"
#include "custom_msgs/ObjectComputation.h"
#include "custom_msgs/ObjectLocation.h"
#include "nav_msgs/Odometry.h"
#include "geometry_msgs/PoseArray.h"
#include <Eigen/Eigen>
#include <Eigen/StdVector>
#include <deque>
#include <mutex>
//#include "SensorPorperty.h"


struct DesireState {
    Eigen::Vector3d position;
    Eigen::Vector3i grid;
    double yaw;
};

class SearchManager {
public:
    SearchManager();
    ~SearchManager();
    void init(ros::NodeHandle &nh);
    void agentMsgCallback(const custom_msgs::CommunicationData::ConstPtr& msg);
    void agentOdomCallback(const nav_msgs::Odometry::ConstPtr& msg);
    void agentMsgPublish();
    void gridDataUpdate();
    void printAgentStateHistory();
    void envGridDataPrint();
    const std::vector<GridData>& envGridDataGet();
    void executeDMPCDecision(bool use_next_target, const PredictState* next_target);// 执行一次 RH_GA 决策
    std::vector<PredictState> latestPredictStateGet();// 获取最新决策路径点
    //const std::vector<PredictState>& getPredictTrajectory();//获取决策的路径序列
    // 获取 agents_state_history_ 的常引用
    //const std::vector<std::vector<AgentState>>& agentsStateHistoryGet() const;
    const std::vector<std::deque<AgentState>>& agentsStateHistoryGet() const;
    // 获取env指针里面的障碍物
    const std::vector<Obstacle>& getObstacles() const;
    //获取指定agent的循环缓冲区索引
    int getHistoryIndex(int agent_id) const;
    // 获取历史缓冲区大小
    int getHistorySize() const;
    //目标点回调订阅函数
    void targetMsgCallback(const custom_msgs::ObjectComputation::ConstPtr& msg);

    

private:
    ros::Publisher agent_msg_pub_;
    std::vector<ros::Subscriber> agent_msg_subs_;
    ros::Subscriber odom_sub_;
    ros::Subscriber target_sub_;
    ros::Publisher traj_plan_pub_;
    std::shared_ptr<SearchEnvironment> env;
    //std::shared_ptr<SensorPorperty> sensor_porperty_; 
    std::unique_ptr<DMPC> dmpc;
    std::vector<int> history_index_; // 记录当前存储位置
    std::vector<int> comm_history_index_;  // 维护每个无人机的通信数据索引
    //std::vector<std::vector<AgentState>> agents_state_history_;
    std::vector<std::deque<AgentState>> agents_state_history_;
    std::vector<Target> targets_info_;
    //std::vector<DesireState> desire_state_;
    AgentParam agent_param_;
    std::vector<PredictState> latest_predict_state_;    // 存储最新的DMPC决策路径点
    mutable std::mutex latest_predict_state_mutex_;     // 保护 latest_predict_state_ 的互斥锁
    //std::vector<PredictState> best_predict_sequence_; //存储最优的dmpc决策序列
};

#endif // SEARCH_MANAGER_H