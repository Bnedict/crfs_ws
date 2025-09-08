#ifndef SEARCH_ENVIRONMENT_H
#define SEARCH_ENVIRONMENT_H

#include <ros/ros.h>
#include <vector>
#include <memory>
#include <mutex>
#include "geometry_msgs/Point.h"
#include "sensor_msgs/PointCloud2.h"
#include <Eigen/Eigen>
#include <Eigen/StdVector>
#include "SensorPorperty.h"
#include "GridData.h"
#include <deque>
#include <std_msgs/Float64.h>

struct AgentState {
    Eigen::Vector3d position;
    Eigen::Vector3i grid;
    Eigen::Vector3d velocity;
    double yaw;
    ros::Time time_stamp;
};

struct Target {
    Eigen::Vector3d position;
    Eigen::Vector3i grid;
    ros::Time time_stamp;
};

struct AgentParam {
    int agent_type_;
    int agent_task_;
    int agent_id_;
    int agent_num_;
    int history_size_;
    int agent_range_;
    double safe_uav_;                       //无人机机间的安全距离
    double safe_obs_;                       //无人机到障碍物的安全距离
    double apf_distance_;                   //人工势场的有效范围
    double apf_param1_, apf_param2_;        //人工势场参数1、2
    int predict_horizon_;                   //预测步长
    double w_jA1, w_jA2;                    //目标函数A权重
    double w_jB;                            //目标函数B权重
    double w_jC;                            //目标函数C权重
    double safe_margin_x_;                  //安全边界
    double safe_margin_y_;
    double k_wJA1 = 1.0;                    // jA1权重调整系数
    double k_wJA2 = 1.0;                    // jA2权重调整系数
    double k_wJB = 0.0;                     // jB权重调整系数
    double k_wJC = 1.0;                     // 碰撞权重系数
    double max_dt = 2.0;                    // 最大时间步长
    double velocity_threshold = 2.0;               // 搜索跳跃步长
    double search_jump = 1.0;                   // 搜索跳跃步长系数
    bool use_expert_system_;                //是否使用专家系统
    double dis_tar_warnning_;               //与目标点的距离警告阈值
};

struct PredictState {
    Eigen::Vector3d position;
    double yaw;
};

// 地图参数
struct MapParam {
    Eigen::Vector3d map_min_boundary_, map_max_boundary_;  // 地图实际坐标的边界(3维)
    Eigen::Vector3d map_origin_, map_size_; //地图原点和边长（实际坐标）地图原点:000
    Eigen::Vector3i map_voxel_num_;         // (3维度上有多少个栅格)体素个数
    double resolution_, resolution_inv_; //分辨率和分辨率的倒数
    double grid_size;
};

// 传感器参数
struct DetectionParam {
    int type;
    double pd;  // 探测概率
    double pf;  // 虚警概率
};

// 网格数据

// 障碍物数据
struct Obstacle {
    Eigen::Vector3d position; //障碍物中心的位置
    Eigen::Vector3i grid; //障碍物中心的栅格坐标
    Eigen::Vector3d velocity; //障碍物中心的速度
    double radius; //障碍物半径
};

class SearchEnvironment {
public:
    SearchEnvironment();
    ~SearchEnvironment();

    void initEnv(ros::NodeHandle &nh);
    //Eigen定义矢量 坐标：三维 网格坐标：三维 index:网格坐标(三维 z=0) address: 网格编号(int)
    //栅格坐标与栅格索引的转换
    inline int indexToAddress(const Eigen::Vector3i& id) {
        //return id(0) * mp_param_.map_voxel_num_(1) * mp_param_.map_voxel_num_(2) + id(1) * mp_param_.map_voxel_num_(2) + id(2);
        return id(1) * map_param_.map_voxel_num_(0) + id(0);
    }
    inline void addressToIndex(int i, Eigen::Vector3i& id)
    {
        //id[0] = i / (mp_param_.map_voxel_num_(1) * mp_param_.map_voxel_num_(2));
        //id[1] = (i % mp_param_.map_voxel_num_(1) * mp_param_.map_voxel_num_(2)) / mp_param_.map_voxel_num_(2);
        id[0] = i % map_param_.map_voxel_num_(0);
        id[1] = i / map_param_.map_voxel_num_(0);
        id[2] = 0;
    }

    //实际坐标与栅格坐标的转换***
    inline void posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id) {
        for (int i = 0; i < 3; ++i) id(i) = floor((pos(i) - map_param_.map_min_boundary_(i)) * map_param_.resolution_inv_);
    }
    inline void indexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos) {
        for (int i = 0; i < 3; ++i) pos(i) = id(i) * map_param_.resolution_ + map_param_.map_min_boundary_(i);
    }
    void updateGridData(); //更新环境信息
    //根据该栅格是否存在目标更新它的目标存在概率
    inline double getUpdateProbability(double proba, double pd, double pf, bool target_flag) {
        double numerator, denominator;
        if (target_flag) {
            numerator = pd * proba;
            denominator = numerator + pf * (1 - proba); //如果target_flag为true，目标存在概率变为1
        } else {
            numerator = (1 - pd) * proba;
            denominator = numerator + (1 - pf) * (1 - proba);
        }
        return (denominator > 0) ? (numerator / denominator) : 0.0;
    }
    // 设置指向 SearchManager 数据的指针
    //void setAgentsStateHistory(std::vector<std::vector<AgentState>>* agents_history)
    void setAgentsStateHistory(std::vector<std::deque<AgentState>>* agents_history) {
        agents_state_history_ = agents_history;
    }

    void setTargetsInfo(std::vector<Target>* targets) {
        targets_info_ = targets;
    }

     // 获取目标信息引用
     const std::vector<Target>& getTargetsInfoRef() const {
        if (!targets_info_) {
            static std::vector<Target> empty_targets;
            return empty_targets;
        }
        return *targets_info_;
    }

    void setAgentParam(AgentParam* agent_param)
    {
        agent_param_ = agent_param;
    }
    void printGridData();
    //获取grid_data_数据
    const std::vector<GridData>& getGridData() const {
        return grid_data_;
    }    
    std::vector<int> getGridInPredictState(const std::vector<PredictState>& perdict_state_);//获取预测序列所覆盖的栅格编号（需要去重处理)
    std::pair<double, double> calculateSearchBenefit(std::vector<int> grid_id); //计算预测序列上目标不确定度总和和环境不确定度总和
    MapParam map_param_; //地图参数
    std::vector<Obstacle> obs; //障碍物
    //根据通信数组agents_state_history_获取其他无人机30个时间步上的所有覆盖栅格（去重处理后，并将对应的栅格置为无效
    void setOtherAgentsCoveredGrid();
    std::vector<GridData> grid_data_; //一维

    ros::Publisher uncertainty_pub_;
    ros::Publisher probability_pub_;


private:

    std::mutex grid_data_mutex;  // 互斥锁
    DetectionParam detect_param_;
    AgentParam* agent_param_ = nullptr;

    //std::vector<GridData> grid_data_; //一维
    //std::vector<Obstacle> obstacle_data_;
    //std::shared_ptr<double> search_benefit_;
    std::vector<std::deque<AgentState>>* agents_state_history_ = nullptr;  // 指针存储 SearchManager 的数据
    std::vector<Target>* targets_info_ = nullptr;  // 指针存储 SearchManager 的数据
    std::shared_ptr<SensorPorperty> sensor_porperty_; 
};

#endif  // SEARCH_ENVIRONMENT_H