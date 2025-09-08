#ifndef SEARCH_NODE_H
#define SEARCH_NODE_H

#include "ros/ros.h"
#include <quadrotor_msgs/PositionCommand.h>
#include <Eigen/Eigen>
#include <vector>
#include <memory>
#include <thread>
#include <sstream>

// 前向声明
class SearchManager;
class PredictState;
class State2d;

//状态机
enum class Phase {
    TO_INITIAL_POSITION,                      //初始化阶段
    PLANNING_AND_TRACKING,                    //任务阶段
    RETURN_TO_INITIAL_POSITION,               //返航阶段
    LANDING                                   //降落阶段
};

struct TaskParam{
    int max_trajectory_iterations;          // 最大轨迹生成迭代次数
    double rhoMin;                          // 最小转弯半径
    int path_points_per_execution;          // 每次执行选取的路径点数量
    double ga_start_time;                   // 遗传算法开始计算时间
    double distance_to_next_target;         // 到下一个目标点的距离
    double max_task_time;                    // 最大任务时间
    ros::Time task_start_time;               // 任务开始时间
};

struct InitMapParam{
    double map_x;                           // 地图X边界
    double map_y;                           // 地图Y边界
};
// 轨迹控制器类，封装所有状态和功能
class TrajectoryController {
    private:
        SearchManager* manager_;    //搜索管理器
        ros::Publisher& cmd_pub_;   //发布器
        int agent_id_;              //agent id
        TaskParam task_param_;      //任务参数
        InitMapParam map_param_;                                //地图参数
        
        // 状态变量
        Phase phase_;
        bool need_new_plan_;                                //是否需要新规划
        std::vector<State2d> dubins_path_; 
        std::vector<std::vector<State2d>> dubins_path_all_; //所有dubins路径
        size_t path_index_;                                 //当前路径索引
        double rhoMin_;                                     //最小转弯半径
        std::vector<PredictState> current_trajectory_;      //当前轨迹
        size_t trajectory_index_;                           //当前轨迹索引
        ros::Time last_plan_time_;                          //最后规划时间
        double trajectory_progress_;                        //轨迹进度
        bool ga_calculate_in_progress_;                     //遗传算法计算状态
        std::thread ga_thread_;                             //遗传算法线程
        std::vector<PredictState> next_trajectory_;         //下一段轨迹
        bool has_next_trajectory_;                          //是否有下一段轨迹
        int trajectory_count_;                              //轨迹计数

        // 性能优化：引用别名，避免重复访问结构体成员
        const int& max_trajectory_iterations;
        const double& rhoMin;
        const int& path_points_per_execution;
        const double& ga_start_time;
        const double& distance_to_next_target;
    
    public:
    // 带参数的构造函数，使用成员初始化列表
    TrajectoryController(SearchManager* manager, ros::Publisher& cmd_pub, int agent_id, TaskParam& task_param, InitMapParam& map_param)
        : manager_(manager), 
          cmd_pub_(cmd_pub), 
          agent_id_(agent_id),
          task_param_(task_param),
          map_param_(map_param),
          max_trajectory_iterations(task_param.max_trajectory_iterations),
          rhoMin(task_param.rhoMin),
          path_points_per_execution(task_param.path_points_per_execution),
          ga_start_time(task_param.ga_start_time),
          distance_to_next_target(task_param.distance_to_next_target),
          phase_(Phase::TO_INITIAL_POSITION),   // 初始阶段
          need_new_plan_(true),                // 需要新规划
          path_index_(0),                      // 路径索引
          rhoMin_(1.0),                        // 最小转弯半径
          trajectory_index_(0),                // 轨迹索引
          last_plan_time_(ros::Time::now()),   // 最后规划时间
          trajectory_progress_(0.0),           // 轨迹进度
          ga_calculate_in_progress_(false),    // 遗传算法计算状态
          has_next_trajectory_(false),                              // 是否有下一段轨迹
          trajectory_count_(0)                                      // 轨迹计数
          {
            // 在构造函数体内预留空间
            // 成员初始化列表中不能调用成员函数，放到构造函数体内
            current_trajectory_.reserve(15);  // 预留空间
            next_trajectory_.reserve(15);     // 预留空间
          }
          
        // 主要控制函数
        void executeLoop(double init_x, double init_y, double init_z);
        
    private:
        // 私有辅助函数
        void handleInitialPositionPhase(const Eigen::Vector3d& cur_pos, double init_x, double init_y, double init_z);
        void handlePlanningAndTrackingPhase(const Eigen::Vector3d& cur_pos, double cur_yaw, double init_z);
        void handleReturnToInitialPositionPhase(const Eigen::Vector3d& cur_pos, double cur_yaw, 
                                              double init_x, double init_y, double init_z);
        void executeTrajectoryTracking(const Eigen::Vector3d& cur_pos, double cur_yaw, double init_z);
        void handleGAThreadCompletion();
        void executeDMPCDecision();
        void startPredictiveGACalculation();
        void publishPositionCommand(const PredictState& target, double init_z);
        
        // 内联函数，减少函数调用开销
        inline void publishPositionCommandInline(const PredictState& target, double init_z) {
            quadrotor_msgs::PositionCommand cmd;
            cmd.position.x = target.position.x();
            cmd.position.y = target.position.y();
            cmd.position.z = init_z;
            cmd.yaw = target.yaw;
            cmd.header.stamp = ros::Time::now();
            cmd_pub_.publish(cmd);
        }
        
        inline double calculateDistance(const Eigen::Vector3d& pos1, const Eigen::Vector3d& pos2) {
            double dx = pos1.x() - pos2.x();
            double dy = pos1.y() - pos2.y();
            return std::sqrt(dx * dx + dy * dy);
        }
        
        inline double calculateTrajectoryProgress() {
            if(trajectory_index_ + 1 < current_trajectory_.size()) {
                return static_cast<double>(trajectory_index_) / static_cast<double>(current_trajectory_.size() - 1);
            } else {
                return 1.0;
            }
        }
        
        inline bool shouldStartGACalculation() {
            return !ga_calculate_in_progress_ && !has_next_trajectory_ && 
                   calculateTrajectoryProgress() >= ga_start_time;
        }
        
        inline bool isWaypointReached(const Eigen::Vector3d& cur_pos, const PredictState& target) {
            return calculateDistance(cur_pos, target.position) < distance_to_next_target;
        }
        
        inline void resetTrajectoryIndices() {
            trajectory_index_ = 0;
            path_index_ = 0;
        }
        
    public:
        // 添加便捷方法
        void setPhase(Phase phase) { phase_ = phase; }
        void clearTrajectory() { 
            current_trajectory_.clear(); 
            path_index_ = 0; 
            trajectory_index_ = 0; 
        }
    };

// 函数声明
bool getLatestAgentPosition(const SearchManager& manager, int agent_id, Eigen::Vector3d& position_out, double& yaw_out);
void controlExecutionLoop(SearchManager* manager, ros::Publisher& cmd_pub, double init_x, double init_y, double init_z, int agent_id, TaskParam& task_param_, InitMapParam& map_param_);
bool getLatestAgentPosition(const SearchManager& manager, int agent_id, Eigen::Vector3d& position_out, double& yaw_out);
bool isPathSafe(const Eigen::Vector2d& start, const Eigen::Vector2d& end, const std::vector<Obstacle>& obstacles);
void adjustTrajectoryForSafety(std::vector<PredictState>& trajectory, const std::vector<Obstacle>& obstacles, double init_z);
void gridDataUpdateCallback(const ros::TimerEvent& event, SearchManager* manager);
bool isOutOfTaskArea(const Eigen::Vector3d& cur_pos, double map_x, double map_y);
bool isReachMaxTaskTime(const ros::Time& start_time, double max_task_time);

#endif