#include "search_env/search_environment.h"
#include <unordered_map>
#include <fstream>
#include <iostream>
#include <random>
#include <unordered_set>
SearchEnvironment::SearchEnvironment() {}
SearchEnvironment::~SearchEnvironment() {}

void SearchEnvironment::initEnv(ros::NodeHandle& nh) {
    
    //读取rosparam参数，初始化环境和Grid_Data
    double x_size, y_size, z_size;
    nh.param("map/resolution", map_param_.resolution_, -1.0);
    nh.param("map/map_size_x", x_size, -1.0);
    nh.param("map/map_size_y", y_size, -1.0);
    nh.param("map/map_size_z", z_size, -1.0);
    nh.param("sensor/type", detect_param_.type, 0);
    nh.param("sensor/pd", detect_param_.pd, -1.0);
    nh.param("sensor/pf", detect_param_.pf, -1.0);
    // 初始化存储先验目标信息的数组
    std::vector<Target> target_prior_(3);  // 预分配 3 个目标点
    bool use_target_prior_;

    std::vector<double> target_x(3, -1.0), target_y(3, -1.0);
    nh.param("target0_x", target_x[0], -1.0);
    nh.param("target0_y", target_y[0], -1.0);
    nh.param("target1_x", target_x[1], -1.0);
    nh.param("target1_y", target_y[1], -1.0);
    nh.param("target2_x", target_x[2], -1.0);
    nh.param("target2_y", target_y[2], -1.0);
    nh.param("use_target_prior", use_target_prior_, false);

    //初始化发布者
    int uav_id = agent_param_->agent_id_ + 1;
    uncertainty_pub_ = nh.advertise<std_msgs::Float64>("/uav" + std::to_string(uav_id) + "/uncertainty_data", 10);
    probability_pub_ = nh.advertise<std_msgs::Float64>("/uav" + std::to_string(uav_id) + "/probability_data", 10);

    //初始化mapParam里面的参数
    map_param_.resolution_inv_ = 1 / map_param_.resolution_;
    map_param_.map_origin_ = Eigen::Vector3d(0, 0, 0); //地图原点为000
    map_param_.map_size_ = Eigen::Vector3d(x_size, y_size, z_size);

    for (int i = 0; i < 3; ++i){
        map_param_.map_voxel_num_(i) = ceil(map_param_.map_size_(i) / map_param_.resolution_);
        map_param_.map_min_boundary_(i) = map_param_.map_origin_(i) - ceil(map_param_.map_size_(i) / 2); //地图xyz方向最小的坐标
        map_param_.map_max_boundary_(i) = map_param_.map_origin_(i) + ceil(map_param_.map_size_(i) / 2); //地图xyz方向最大的坐标
    }

    int grid_count = map_param_.map_voxel_num_(0) * map_param_.map_voxel_num_(1);
    //初始化栅格数据,目标存在概率：高斯分布  环境不确定度：1.0
    double c_n = 0.3;  // 目标存在概率峰值
    double v_n = 10.0; // 目标存在概率峰值宽度
    grid_data_.resize(grid_count, {0, 0, 0});
    // 打印 grid_data_ 的大小
    //ROS_INFO_STREAM("grid_data_ initialized with size: " << grid_data_.size());
    for (size_t i = 0; i < target_prior_.size(); ++i) {
        target_prior_[i].position = Eigen::Vector3d(target_x[i], target_y[i], 0);
        // 通过 env->posToIndex 转换栅格坐标
        posToIndex(target_prior_[i].position, target_prior_[i].grid);
        // 记录当前时间
        target_prior_[i].time_stamp = ros::Time::now();
    }

    for (size_t i = 0; i < grid_data_.size(); ++i) {
        //根据栅格索引计算栅格坐标和实际坐标
        Eigen::Vector3i index;
        Eigen::Vector3d position; 
        //根据栅格索引转换为栅格坐标index
        addressToIndex(i , index);
        //将栅格坐标index转换为位置坐标position
        indexToPos(index , position);
        double x = position(0);
        double y = position(1);
        if(use_target_prior_){
            for (size_t k = 0; k < target_prior_.size(); ++k) {
                double x_t = target_prior_[k].position[0];
                double y_t = target_prior_[k].position[1];
                grid_data_[i].probability_ += c_n * exp(-((x - x_t) * (x - x_t) + (y - y_t) * (y - y_t)) / (v_n * v_n));
            }
        }
        grid_data_[i].uncertainty_ = 1.0; // 初始化环境不确定度为 1.0
        grid_data_[i].detect_num_ = 0; //初始化检测次数为0
    }
    //初始化sensor_porperty_
    sensor_porperty_ = std::make_shared<SensorPorperty>(nh);

    //初始化障碍物信息
    Obstacle obs1;
    obs1.position = Eigen::Vector3d(15.0, 15.0, 0.0);            // 实际坐标位置
    obs1.velocity = Eigen::Vector3d(0.0, 0.0, 0.0);            // 静态障碍物
    obs1.radius = 2.5;
    // 计算障碍物在栅格坐标下的位置
    posToIndex(obs1.position,obs1.grid);
    obs.push_back(obs1);

    Obstacle obs2;
    obs2.position = Eigen::Vector3d(-10.0, -5.0, 0.0);
    obs2.velocity = Eigen::Vector3d(0.0, 0.0, 0.0);
    obs2.radius = 2.5;
    posToIndex(obs2.position,obs2.grid);
    obs.push_back(obs2);

    Obstacle obs3;
    obs3.position = Eigen::Vector3d(5.0, 5.0, 0.0);
    obs3.velocity = Eigen::Vector3d(0.0, 0.0, 0.0);
    obs3.radius = 2.5;
    posToIndex(obs3.position,obs3.grid);
    obs.push_back(obs3);

    Obstacle obs4;
    obs4.position = Eigen::Vector3d(10.0, -5.0, 0.0);
    obs4.velocity = Eigen::Vector3d(0.0, 0.0, 0.0);
    obs4.radius = 2.5;
    posToIndex(obs4.position,obs4.grid);
    obs.push_back(obs4);

    Obstacle obs5;
    obs5.position = Eigen::Vector3d(-10.0, 15.0, 0.0);
    obs5.velocity = Eigen::Vector3d(0.0, 0.0, 0.0);
    obs5.radius = 3.0;
    posToIndex(obs5.position,obs2.grid);
    obs.push_back(obs5);

}


// 更新栅格目标存在概率和环境不确定度（根据通信信息矩阵 AgentState 和TargetInfo 
void SearchEnvironment::updateGridData() {
    //ROS_WARN("Entering gridDataUpdate()");
    std::lock_guard<std::mutex> lock(grid_data_mutex);  // 进入函数时加锁，退出时自动解锁
    //ROS_WARN("Mutex acquired!");
    if (!agents_state_history_ || agents_state_history_->empty()) {
        return;  // 直接返回，避免空数据操作
    }
    if (!targets_info_) {
        return;
    }


    // 记录最新的时间戳
    std::unordered_map<int, ros::Time> latest_time_stamp;
    ros::Time self_latest_time_stamp;

    int uav_id = agent_param_->agent_id_;
    int history_size = agent_param_->history_size_;

    // 遍历自身无人机的30个时间步，找到最新的时间戳
    for (const auto& state : (*agents_state_history_)[uav_id]) {
        if (state.time_stamp > self_latest_time_stamp) {
            self_latest_time_stamp = state.time_stamp;
        }
    }
    // 处理自身无人机最新数据
    for (const auto& state : (*agents_state_history_)[uav_id]) {
        if (state.time_stamp == self_latest_time_stamp) {
            Eigen::Vector2d position(state.position.x(), state.position.y());
            double theta = state.yaw;

            // 计算 FOV 覆盖范围
            std::vector<Eigen::Vector2i> affected_grids = sensor_porperty_->seekerForward(position, theta);
            //ROS_WARN_STREAM("seekerForward affected grids: " << affected_grids.size());
            // 遍历并打印每个栅格的编号和坐标
            //for (size_t i = 0; i < affected_grids.size(); ++i) {
            //    ROS_WARN_STREAM("Grid " << i << ": (" << affected_grids[i].x() << ", " << affected_grids[i].y() << ")");
            //

            for (const auto& grid : affected_grids) {
                Eigen::Vector3i grid_index(grid[0],grid[1],0);
                int grid_address = indexToAddress(grid_index);
                if (grid_address >= 0 && grid_address < grid_data_.size()) {
                    grid_data_[grid_address].uncertainty_ *= 0.5;
                    grid_data_[grid_address].detect_num_ += 1;

                    bool target_flag = false;
                    for (const auto& target : *targets_info_) {
                        if (target.grid[0] == grid.x() && target.grid[1] == grid.y()) {
                            target_flag = true;
                            ROS_INFO_STREAM("self_target_flag!!!!!!:" << target_flag <<"; grid_x: " << grid.x()<<";grid_y:"<<grid.y()
                                <<"; proba: " << grid_data_[grid_address].probability_<<"; grid_address: " << grid_address
                                <<"; position_x: " << target.position[0]<<";position_y:"<<target.position[1]
                                <<"--detect_num:"<< grid_data_[grid_address].detect_num_);
                            break;
                        }
                    }

                    // 1. 创建随机数生成器
                    std::random_device rd;  // 用于获取随机种子
                    std::mt19937 gen(rd()); // 梅森旋转算法，种子为 rd()
                    // 2. 创建 [0,1] 区间上的均匀分布
                    std::uniform_real_distribution<> dis(0.0, 1.0);
                    double rand_val = dis(gen);  // 生成一个 0~1 的随机数
                    if (target_flag) {
                        if(rand_val < detect_param_.pd)
                        {
                            grid_data_[grid_address].probability_ = getUpdateProbability(
                                grid_data_[grid_address].probability_, detect_param_.pd, detect_param_.pf, 1);
                        }
                        else
                        {
                            grid_data_[grid_address].probability_ = getUpdateProbability(
                                grid_data_[grid_address].probability_, detect_param_.pd, detect_param_.pf, 0);

                        }
                    } 
                    else 
                    {
                        if(rand_val < detect_param_.pf)
                        {
                            grid_data_[grid_address].probability_ = getUpdateProbability(
                                grid_data_[grid_address].probability_, detect_param_.pd, detect_param_.pf, 1);
                        }
                        else
                        {
                            grid_data_[grid_address].probability_ = getUpdateProbability(
                                grid_data_[grid_address].probability_, detect_param_.pd, detect_param_.pf, 0);

                        }
                    }
                }
            }
        }
    }

    // 处理其他无人机数据
    for (int other_uav_id = 0; other_uav_id < agents_state_history_->size(); ++other_uav_id) {
        if (other_uav_id == uav_id) continue; // 跳过自身

        ros::Time& latest_time = latest_time_stamp[other_uav_id];

        for (const auto& state : (*agents_state_history_)[other_uav_id]) {
            if (state.time_stamp > latest_time) {
                latest_time = state.time_stamp;

                Eigen::Vector2d position(state.position.x(), state.position.y());
                double theta = state.yaw;

                // 计算 FOV 覆盖范围
                std::vector<Eigen::Vector2i> affected_grids = sensor_porperty_->seekerForward(position, theta);

                for (const auto& grid : affected_grids) {
                    Eigen::Vector3i grid_index(grid[0],grid[1],0);
                    int grid_address = indexToAddress(grid_index);
                    if (grid_address >= 0 && grid_address < grid_data_.size()) {
                        grid_data_[grid_address].uncertainty_ *= 0.5;
                        grid_data_[grid_address].detect_num_ += 1;

                        bool target_flag = false;
                        for (const auto& target : *targets_info_) {
                            if (target.grid[0] == grid.x() && target.grid[1] == grid.y()) {
                                target_flag = true;
                                ROS_INFO_STREAM("target_flag!!!!!!:" << target_flag <<"; grid_x: " << grid.x()<<";grid_y:"<<grid.y()
                                <<"; proba: " << grid_data_[grid_address].probability_<<"; grid_address: " << grid_address
                                <<"; position_x: " << target.position[0]<<";position_y:"<<target.position[1]
                                <<"--detect_num:"<< grid_data_[grid_address].detect_num_);
                                break;
                            }
                        }
                        //grid_data_[grid_address].probability_ = std::max(grid_data_[grid_address].probability_ - 0.1, 0.0);
                        grid_data_[grid_address].probability_ = getUpdateProbability(
                            grid_data_[grid_address].probability_, detect_param_.pd, detect_param_.pf, target_flag);
                    }
                }
            }
        }
    }

    //ROS_WARN("Exiting gridDataUpdate()");
}

// 打印输出grid_data结果
void SearchEnvironment::printGridData() {
    std::lock_guard<std::mutex> lock(grid_data_mutex);  // 自动管理锁，作用域结束后解锁
    //ROS_INFO("Calling printGridData()");
    //size_t step = 50;  // 每50个栅格打印一次 //grid_data_.size()
    // for (size_t i = 0; i < 500; i ++) {
    //     ROS_INFO_STREAM("Grid " << i << " - Uncertainty: " << grid_data_[i].uncertainty_
    //                     << ", Probability: " << grid_data_[i].probability_
    //                     << ", Detect Num: " << grid_data_[i].detect_num_);
    // }
    double total_uncertainty = 0.0;
    double total_probability = 0.0;
    for(size_t i = 0; i < grid_data_.size(); i++){
        if(grid_data_[i].detect_num_ != -1){
            total_uncertainty += grid_data_[i].uncertainty_;
            total_probability += grid_data_[i].probability_;
        }
    }

    std_msgs::Float64 uncertainty_msg;
    std_msgs::Float64 probability_msg;
    uncertainty_msg.data = total_uncertainty;
    probability_msg.data = total_probability;
    uncertainty_pub_.publish(uncertainty_msg);
    probability_pub_.publish(probability_msg);
    //ROS_INFO_STREAM("Total Uncertainty:" << total_uncertainty << ", Total Probability:" << total_probability);
}

//获取预测路径上的栅格并去重处理
std::vector<int> SearchEnvironment::getGridInPredictState(const std::vector<PredictState>& perdict_state) {
    std::set<int> unique_grid_ids;

    for (const auto& state : perdict_state) {
        Eigen::Vector2d position(state.position.x(), state.position.y());
        double yaw = state.yaw;

        // 获取当前预测状态下的覆盖格子（返回的是Eigen::Vector2i坐标）
        std::vector<Eigen::Vector2i> affected_grids = sensor_porperty_->seekerForward(position, yaw);

        for (const auto& grid_coord : affected_grids) {
            //边界检测
            if(grid_coord[0] >= 0 && grid_coord[0] < map_param_.map_voxel_num_(0) && grid_coord[1] >= 0 && grid_coord[1] < map_param_.map_voxel_num_(1))
            {
                Eigen::Vector3i id;
                id << grid_coord[0], grid_coord[1], 0;
                int index = indexToAddress(id);
                unique_grid_ids.insert(index);
            }
        }
    }

    // 转换为vector<int>
    std::vector<int> result(unique_grid_ids.begin(), unique_grid_ids.end());
    return result;
}
//根据传入的栅格id计算栅格环境不确定度和目标存在概率的总和 - 优化版本
std::pair<double, double> SearchEnvironment::calculateSearchBenefit(std::vector<int> grid_id) {
    double total_probability = 0.0;
    double total_uncertainty = 0.0;
    
    // 优化：使用引用避免重复访问
    const auto& grid_data = grid_data_;
    size_t grid_data_size = grid_data.size();
    
    for (int id : grid_id) {
        if (id >= 0 && id < grid_data_size && grid_data[id].detect_num_ != -1) {
            total_probability += grid_data[id].probability_;
            total_uncertainty += grid_data[id].uncertainty_;
        }
    }
    
    return std::make_pair(total_probability, total_uncertainty);
}

//根据通信矩阵反算其他无人机的FOV覆盖区域，并在自己的grid_data地图里将这些覆盖区域置-1，计算JA的时候跳过这些栅格
void SearchEnvironment::setOtherAgentsCoveredGrid() {
    if (!agents_state_history_ || !sensor_porperty_ || !agent_param_) {
        ROS_WARN("SearchEnvironment::setOtherAgentsCoveredGrid: Missing pointers.");
        return;
    }

    int self_id = agent_param_->agent_id_;
    std::unordered_set<int> covered_grid_ids;

    for (size_t agent_idx = 0; agent_idx < agents_state_history_->size(); ++agent_idx) {
        if (static_cast<int>(agent_idx) == self_id) continue;  // 排除自身（别排除自身）

        const auto& history = agents_state_history_->at(agent_idx);
        for (const auto& state : history) {
            Eigen::Vector2d position(state.position.x(), state.position.y());
            double yaw = state.yaw;

            // 获取该位置下的 FOV 覆盖区域
            std::vector<Eigen::Vector2i> fov_grids = sensor_porperty_->seekerForward(position, yaw);

            for (const auto& grid_coord : fov_grids) {
                Eigen::Vector3i id;
                id << grid_coord[0], grid_coord[1], 0;

                int index = indexToAddress(id);
                covered_grid_ids.insert(index);
            }
        }
    }

    // 遍历所有被其他无人机探索过的格子索引，标记为已被探测
    for (int index : covered_grid_ids) {
        if (index >= 0 && index < static_cast<int>(grid_data_.size())) {
            grid_data_[index].detect_num_ = -1;
        }
    }

    // 打印输出被其他无人机探索过的栅格信息
    ROS_INFO_STREAM("Other agents covered grid indices and detect_num values:");
    for (int index : covered_grid_ids) {
        if (index >= 0 && index < static_cast<int>(grid_data_.size())) {
            //ROS_INFO_STREAM("Index: " << index << ", detect_num: " << grid_data_[index].detect_num_);
        }
    }
}




