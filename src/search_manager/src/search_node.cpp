#include "search_manager/search_manager.h"
#include "search_manager/search_node.h"
#include "ros/ros.h"
#include "GridData_visualization.h"
#include <quadrotor_msgs/PositionCommand.h>
#include "DubinsManeuver2d.hpp"
#include <cmath>
#include <memory>
#include <thread>
#include <sstream>

// 获取指定 agent_id 的最新位置，如果成功返回 true，否则返回 false
bool getLatestAgentPosition(const SearchManager& manager, int agent_id, Eigen::Vector3d& position_out, double& yaw_out) {
    const auto& history = manager.agentsStateHistoryGet();
    for (size_t i = 0; i < history.size(); ++i) {
        const auto& agent_traj = history[i];
        //ROS_INFO_STREAM("Agent " << i << " has " << agent_traj.size() << " states:");

        if (!agent_traj.empty()) {
            const AgentState& state = agent_traj.back();  // 打印最后一个状态
            //ROS_INFO_STREAM("  Latest position = " << state.position.transpose() << ", yaw = " << state.yaw);
        }

        for (size_t t = 0; t < agent_traj.size(); ++t) {
            const AgentState& state = agent_traj[t];
            // ROS_INFO_STREAM("  t = " << t 
            //                 << ", position = " << state.position.transpose()
            //                 << ", yaw = " << state.yaw);
        }
    }

    if (agent_id < 0 || agent_id >= static_cast<int>(history.size())) {
        ROS_WARN("Invalid agent_id: %d", agent_id);
        return false;
    }

    const auto& agent_history = history[agent_id];
    if (agent_history.empty()) {
        ROS_WARN("Agent %d has empty state history.", agent_id);
        return false;
    }

    const AgentState& latest_state = agent_history.back();
    position_out = latest_state.position;
    //ROS_INFO("position_out: %f %f %f", position_out.x(), position_out.y(), position_out.z());
    yaw_out = latest_state.yaw;
    return true;
}

bool isPathSafe(const Eigen::Vector2d& start, const Eigen::Vector2d& end, const std::vector<Obstacle>& obstacles){
    //检查路径是否安全
    const int num_samples = 50;
    for(int i = 0; i < num_samples; i++){
        double t = static_cast<double>(i) / num_samples;
        Eigen::Vector2d sample_point = start + t *(end - start);

        for(const auto& obs : obstacles){
            double dx = sample_point.x() - obs.position.x();
            double dy = sample_point.y() - obs.position.y();
            double d = std::sqrt(dx * dx + dy * dy);

            if(d <= (obs.radius + 0.5)){
                ROS_ERROR("Path is unsafe, distance: %f", d);
                return false;
            }
        }
    }
    return true;
}


// 控制执行主循环
void controlExecutionLoop1(SearchManager* manager, ros::Publisher& cmd_pub, double init_x, double init_y,double init_z, int agent_id) {
    static Phase phase = Phase::TO_INITIAL_POSITION;
    static bool need_new_plan = true;
    static std::vector<State2d> dubins_path;
    static std::vector<std::vector<State2d>> dubins_path_all;
    static size_t path_index = 0;
    static double rhoMin = 1.0;
    static std::vector<PredictState> current_trajectory;  // 当前轨迹
    static size_t trajectory_index = 0;  // 当前轨迹点索引
    static ros::Time last_plan_time = ros::Time::now();
    static double trajectory_progress = 0.0;

    //异步GA管理
    static bool ga_calculate_in_progress = false;
    static std::thread ga_thread;
    static std::vector<PredictState> next_trajectory;
    static bool has_next_trajectory = false;

    //轨迹生成次数计数器
    static int trajectory_count = 0;
    static int MAX_TRAJECTORY_GENERATION = 50;

    Eigen::Vector3d cur_pos;
    double cur_yaw;

    // 获取当前位置
    if (!getLatestAgentPosition(*manager, agent_id, cur_pos, cur_yaw)) {
        ROS_WARN("Cannot get current position for agent %d. Skipping this loop.", agent_id);
        return;
    }

    if (phase == Phase::TO_INITIAL_POSITION) {
        // 发布初始位置
        double dx = cur_pos.x() - init_x;
        double dy = cur_pos.y() - init_y;
        double dist = std::sqrt(dx * dx + dy * dy);

        if (dist < 0.3) {  // 到达初始点
            ROS_INFO("Reached initial position (%.2f, %.2f), start DMPC planning", init_x, init_y);
            phase = Phase::PLANNING_AND_TRACKING;
            need_new_plan = true;
            return;
        }

        // 继续引导到初始位置
        quadrotor_msgs::PositionCommand cmd;
        cmd.position.x = init_x;
        cmd.position.y = init_y;
        cmd.position.z = init_z;

        // 初始速度向量
        //Eigen::Vector3d vel_init(1.5, 1.5, 0.0);  // 设置一个初始速度，例如沿x方向移动
        //cmd.velocity.x = vel_init.x();
        //cmd.velocity.y = vel_init.y();
        //cmd.velocity.z = vel_init.z();
        cmd.yaw = 0.0;  // 初始yaw设为0
        cmd.header.stamp = ros::Time::now();
        cmd_pub.publish(cmd);
        return;
    }

    // --- 轨迹规划与执行 ---
    //1.检查GA计算是否完成
    if(ga_calculate_in_progress && ga_thread.joinable() && has_next_trajectory && trajectory_progress == 1.0 && need_new_plan == false){ //ga_thread线程可被join（即线程还在运行）
        ROS_INFO("=== WAITING FOR GA THREAD TO COMPLETE ============================================================");       
        ga_thread.join();  // 等待线程完成    
        ga_calculate_in_progress = false;
    
        if(has_next_trajectory){
            ROS_INFO("=== SWITCHING TO NEW TRAJECTORY ===");
            if(next_trajectory.size() > 1){
                next_trajectory.resize(3);
                current_trajectory = next_trajectory;
                trajectory_index = 0;
            } else {
                // GA计算失败，设置静止状态
                ROS_WARN("GA calculation failed, setting hover state");
                
                // 获取当前位置作为静止点
                Eigen::Vector3d current_pos;
                double current_yaw;
                if(getLatestAgentPosition(*manager, agent_id, current_pos, current_yaw)) {
                    current_trajectory.clear();
                    PredictState hover_state;
                    hover_state.position = current_pos;
                    hover_state.yaw = current_yaw;
                    current_trajectory.push_back(hover_state);
                    trajectory_index = 0;  // 重置为0，但只有一个点，所以会保持静止
                }
            };
            ROS_INFO("current_trajectory size: %zu", current_trajectory.size());
            std::ostringstream oss;
            oss << "New trajectory: ";
            for(size_t i = 0; i < current_trajectory.size(); ++i){
                const auto& pt = current_trajectory[i];
                oss << "(" << pt.position.x() << ", " << pt.position.y() << ", " << pt.position.z() << ", " << pt.yaw << ") ";
            }
            ROS_INFO_STREAM(oss.str());
            trajectory_index = 0;
            path_index = 0;
            has_next_trajectory = false;
        }
        has_next_trajectory = false;
    }
    

    //轨迹规划阶段
    if (need_new_plan) {
        ROS_INFO("Executing DMPC Decision...");
        // 记录开始时间
        ros::Time t_start = ros::Time::now();
        bool use_next_target = false;
        PredictState* next_target = nullptr;
        manager->executeDMPCDecision(use_next_target, next_target); // 执行一次 DMPC 决策
        // 记录结束时间
        ros::Time t_end = ros::Time::now();
        double duration = (t_end - t_start).toSec() * 1000.0; // 毫秒为单位
        ROS_INFO("[DMPC] Decision execution time: %.2f ms", duration);

        ROS_INFO("Executing DMPC Decision...");
        current_trajectory = manager->latestPredictStateGet(); // 获取 DMPC 决策目标点
        current_trajectory.resize(3);
        ROS_INFO("current_trajectory size: %zu", current_trajectory.size());


        // 打印轨迹信息
        if(agent_id==1)
        {
            for(size_t i = 0; i <current_trajectory.size(); ++i){
                const auto& pt = current_trajectory[i];
                ROS_INFO("[DMPC Decision] Waypoint %zu: Position (%.3f, %.3f, %.3f), Yaw: %.2f deg",
                    i, pt.position.x(), pt.position.y(), pt.position.z(), pt.yaw * 180.0 / M_PI);
            }
        }

        trajectory_index = 0;
        need_new_plan = false;
        last_plan_time = ros::Time::now();
    }

    //3.轨迹执行阶段

    //获取轨迹飞行进度
    if(trajectory_index + 1 < current_trajectory.size()){
        trajectory_progress =static_cast<double>(trajectory_index ) / static_cast<double>(current_trajectory.size() - 1);
    }else{
        trajectory_progress = 1.0;
    }
    ROS_INFO("trajectory_progress: %f", trajectory_progress);
    
    
    // 在轨迹执行阶段，简化版本
    if(trajectory_index < current_trajectory.size() && trajectory_count < MAX_TRAJECTORY_GENERATION){
        const PredictState& target = current_trajectory[trajectory_index];
        // // 检查从当前位置到目标点的路径是否安全
        // Eigen::Vector2d current_pos_2d(cur_pos.x(), cur_pos.y());
        // Eigen::Vector2d target_pos_2d(target.position.x(), target.position.y());
        
        // // 获取障碍物信息
        // const auto& obstacles = manager->getObstacles();
        
        // // 检查路径是否安全
        // if(!isPathSafe(current_pos_2d, target_pos_2d, obstacles)) {
        //     ROS_WARN("Agent %d: Direct path to target is unsafe, skipping this waypoint", agent_id);
            
        //     // 跳过这个不安全的轨迹点，直接进入下一个
        //     trajectory_index++;
            
        //     // 如果所有轨迹点都不安全，触发重新规划
        //     if(trajectory_index >= current_trajectory.size()) {
        //         ROS_WARN("Agent %d: All waypoints are unsafe, triggering re-planning", agent_id);
        //         need_new_plan = true;
        //     }
        //     return;
        // }
        
        // 检查是否到达当前目标点
        double dx = cur_pos.x() - target.position.x();
        double dy = cur_pos.y() - target.position.y();
        double dist = std::sqrt(dx * dx + dy * dy);
        
        if (dist < 0.5) {  // 到达阈值
            ROS_INFO("Agent %d: Reached waypoint %zu/%zu", agent_id, trajectory_index + 1, current_trajectory.size());
            trajectory_index++;

            //如果是单点轨迹而且已经到达，进入悬停/盘旋状态
            //注释以下if语句后，GA失败时会自动触发新的GA计算，飞机会继续运动
            // if(current_trajectory.size() == 1 && trajectory_index >=current_trajectory.size()){
            //     //不再触发新的GA计算，保持悬停/盘旋
            //     return;
            // }

            //if(trajectory_index + 1 >= current_trajectory.size() && current_trajectory.size() > 1){
            if(trajectory_index + 1 >= current_trajectory.size()){
                trajectory_count++;
                ROS_INFO("Trajectory generation count00000000000000000000000000000000000000000000000000000000000000000000000000000000000: %d", trajectory_count);
                if(trajectory_count >= MAX_TRAJECTORY_GENERATION){
                    phase = Phase::RETURN_TO_INITIAL_POSITION;
                }
            }
        }

    //     //4.预测性重规划，当进度达到50%时，开始异步计算
        if(!ga_calculate_in_progress && !has_next_trajectory){

            //判断进度是否大于50%,开始异步计算GA轨迹
            if(trajectory_progress >= 0.5){
                ROS_INFO("Progress reached %.1f%%, starting predictive GA calculation...", trajectory_progress * 100);
                ga_calculate_in_progress = true;
                ga_thread = std::thread([manager, &next_trajectory, &has_next_trajectory](){
                    ROS_INFO("=== BACKGROUND GA THREAD STARTED ===");
                    if(trajectory_index + 1 <= current_trajectory.size() || current_trajectory.size() == 1){ // current_trajectory.size() == 1 表示没有找到可行解，使用当前飞控位置作为目标点
                        // 使用下一个目标点作为起始位置
                        bool use_next_target = true;
                        const PredictState* next_target = &current_trajectory.back();
                        // ROS_INFO("next_target: (%.2f, %.2f, %.2f), yaw=%.2f", 
                        //     next_target->position.x(), next_target->position.y(), next_target->position.z(), next_target->yaw);
                        auto start_time = std::chrono::high_resolution_clock::now();
                        manager->executeDMPCDecision(use_next_target, next_target);
                        auto end_time = std::chrono::high_resolution_clock::now();
                        auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
                        ROS_INFO("GA calculation time: %ld milliseconds", duration.count()); 
                    } 
                    // else {
                    //     // 如果没有下一个目标点，使用当前位置（存在一定延时，先不使用）
                    //     bool use_next_target = false;
                    //     const PredictState* next_target = nullptr;
                    //     manager->executeDMPCDecision(use_next_target, next_target);
                    // }

                    next_trajectory = manager->latestPredictStateGet();
                    has_next_trajectory = true;
                    ROS_INFO("=== BACKGROUND GA THREAD COMPLETED ===");
                });
                ROS_INFO("Background thread launched, continuing flight...");
            }

        }

        // 直接发布目标点命令
        quadrotor_msgs::PositionCommand cmd;
        cmd.position.x = target.position.x();
        cmd.position.y = target.position.y();
        cmd.position.z = init_z;
        cmd.yaw = target.yaw;
        cmd.header.stamp = ros::Time::now();
        cmd_pub.publish(cmd);
        
        ROS_DEBUG("Agent %d: Flying to target %zu at (%.2f, %.2f, %.2f)", 
                agent_id, trajectory_index, target.position.x(), target.position.y(), target.position.z());
    }
    else {
        // 轨迹执行完毕，检查是否需要重新规划
        // if (!need_new_plan) {
        //     ros::Time now = ros::Time::now();
        //     ros::Duration wait_time = now - last_plan_time;
        //     ROS_INFO("Trajectory completed. Waited %.3f seconds since last planning.", wait_time.toSec());
        //     ROS_INFO("Triggering next DMPC decision...");
        //     need_new_plan = true;
        // }
        //ROS_INFO("ga_calculate_in_progress: %s", ga_calculate_in_progress ? "true" : "false");
        //ROS_INFO("has_next_trajectory: %s", has_next_trajectory ? "true" : "false");
        if(ga_calculate_in_progress && !has_next_trajectory){
            ROS_INFO("Trajectory completed, triggering new DMPC decision...");
            //need_new_plan = true;
        }
    }

    if(phase == Phase::RETURN_TO_INITIAL_POSITION){
        ROS_INFO("Return to initial position");
        // 发布初始位置
        double dx = cur_pos.x() - init_x;
        double dy = cur_pos.y() - init_y;
        double dist = std::sqrt(dx * dx + dy * dy);

        if (dist < 0.3) {  // 到达初始点
            ROS_INFO("Reached initial position (%.2f, %.2f), start DMPC planning", init_x, init_y);
            phase = Phase::LANDING;
            need_new_plan = true;
            return;
        }
        // 引导到初始位置
        quadrotor_msgs::PositionCommand cmd;
        cmd.position.x = init_x;
        cmd.position.y = init_y;
        cmd.position.z = init_z;
        cmd.yaw = 0.0;  // 初始yaw设为0
        cmd.header.stamp = ros::Time::now();
        cmd_pub.publish(cmd);
        return;

    }

    if(phase == Phase::LANDING){
        ROS_INFO("Landing");
        return;
    }
}


// 定义一个定时器回调函数，用于定时调用 gridDataUpdate()
void gridDataUpdateCallback(const ros::TimerEvent& event, SearchManager* manager) {
    //ROS_INFO("Grid data update !!!!!");
    manager->gridDataUpdate();  // 调用 gridDataUpdate() 函数
    // 打印 grid_data 的数据
    //manager->envGridDataPrint();
    //ROS_INFO("Grid data print_end !!!!!");
}

// 全局变量用于发布指令
ros::Publisher cmd_pub;
double init_z = 1.0;


int main(int argc, char** argv) {
    // 初始化ROS节点
    ros::init(argc, argv, "search_manager_node");
    ros::NodeHandle nh("~");

    // 创建 SearchManager 对象并初始化
    SearchManager manager;
    manager.init(nh);

    // 读取 "agent_id" 参数，并保存到变量
    // 将agent_id减1，映射到0-3
    int agent_id;
    nh.param("agent_id", agent_id, -1);
    agent_id = agent_id - 1;
    //读取设置的初始位置***
    nh.param("init_z_", init_z, 1.0);  // 飞行高度

    // 读取无人机初始位置（平面位置）
    double init_x, init_y;
    nh.param("init_x_", init_x, 0.0);
    nh.param("init_y_", init_y, 0.0);
    ROS_INFO("Initial position: x = %.2f, y = %.2f, z = %.2f", init_x, init_y, init_z);

    // 读取地图边界参数
    InitMapParam map_param_;
    nh.param("map/map_size_x", map_param_.map_x, 60.0);  // 默认100米
    nh.param("map/map_size_y", map_param_.map_y, 60.0);  // 默认100米
    //ROS_INFO("Task area boundaries: x = ±%.1f m, y = ±%.1f m", map_param_.map_x/2.0, map_param_.map_y/2.0);
        

    //读取任务参数
    TaskParam task_param_;
    nh.param("task_param/max_trajectory_iterations", task_param_.max_trajectory_iterations, 10);
    nh.param("task_param/rhoMin", task_param_.rhoMin, 1.0);
    nh.param("task_param/path_points_per_execution", task_param_.path_points_per_execution, 3);
    nh.param("task_param/ga_start_time", task_param_.ga_start_time, 0.5);
    nh.param("task_param/distance_to_next_target", task_param_.distance_to_next_target, 0.5);
    nh.param("task_param/max_task_time", task_param_.max_task_time, 100.0);
    // 发布控制指令***
    cmd_pub = nh.advertise<quadrotor_msgs::PositionCommand>("position_cmd", 10);

    // 提前声明 visualizer 对象
    std::unique_ptr<GaussianPlaneVisualizer> visualizer;

    //可视化agent_id为0的无人机的grid_data数据
    if (agent_id == 0) {
        // 创建 GridData_visualization 对象
        visualizer = std::make_unique<GaussianPlaneVisualizer>(nh,"/gaussian_plane_marker");
        visualizer->initGrid(nh);
        const std::vector<GridData>* convertedGrids = &manager.envGridDataGet();
        //visualizer->updateGrid(convertedGrids); //这句加上会使得无人机0在rviz显示里面走得慢
        if (convertedGrids != nullptr) {
            ROS_INFO("convertedGrids is not nullptr");
            ROS_INFO("convertedGrids is not nullptr");
            ROS_INFO("convertedGrids is not nullptr");
        } else {
            ROS_INFO("convertedGrids is nullptr");
            ROS_INFO("convertedGrids is nullptr");
            ROS_INFO("convertedGrids is nullptr");
        }
        // startTimer(1.0) 在构造函数里已经调用
    }

    // 设置发布频率（例如：20Hz）
    ros::Rate rate(20);  // 20Hz

    // 创建定时器，设置 0.5Hz 的回调频率，更新环境数据
    ros::Timer timer = nh.createTimer(ros::Duration(0.1), boost::bind(&gridDataUpdateCallback, _1, &manager));


    // 持续发布数据
    while (ros::ok()) {
        if (agent_id == 0) {
            std::lock_guard<std::mutex> lock(visualizer->getGridMutex());
        }
        manager.agentMsgPublish();  // 发布话题
        task_param_.task_start_time = ros::Time::now();
        controlExecutionLoop1(&manager, cmd_pub, init_x, init_y, init_z, agent_id);//执行决策和控制

        ros::spinOnce();  // 处理ROS回调队列
        
        rate.sleep();  // 根据设置的频率休眠
    }

    return 0;
}