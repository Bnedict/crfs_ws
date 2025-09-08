#include "dmpc/dmpc.h"
#include <sstream>


DMPC::DMPC() {
}

DMPC::~DMPC() {
    // 析构函数
}

//初始化函数，初始化读取roslaunch参数/初始化ga和专家系统
void DMPC::initDmpc(ros::NodeHandle& nh)
{
    nh.param("dmpc/safe_uav", agent_param_->safe_uav_,1.0); //无人机之间的安全距离
    nh.param("dmpc/safe_obs", agent_param_->safe_obs_,1.0); //无人机与障碍物之间的安全距离
    nh.param("dmpc/apf_distance", agent_param_->apf_distance_,1.0);
    nh.param("dmpc/apf_param1", agent_param_->apf_param1_,1.0);
    nh.param("dmpc/apf_param2", agent_param_->apf_param2_,1.0);
    nh.param("dmpc/predict_horizon", agent_param_->predict_horizon_,1);
    nh.param("dmpc/w_jA1", agent_param_->w_jA1,1.0);
    nh.param("dmpc/w_jA2", agent_param_->w_jA2,1.0);
    nh.param("dmpc/w_jB", agent_param_->w_jB,1.0);
    nh.param("dmpc/w_jC", agent_param_->w_jC,1.0);
    nh.param("dmpc/k_wJA1",agent_param_->k_wJA1,1.0);
    nh.param("dmpc/k_wJA2",agent_param_->k_wJA2,1.0);
    nh.param("dmpc/k_wJB",agent_param_->k_wJB,0.0);
    nh.param("dmpc/k_wJC",agent_param_->k_wJC,1.0);
    nh.param("dmpc/safe_margin_x",agent_param_->safe_margin_x_,0.0);
    nh.param("dmpc/safe_margin_y",agent_param_->safe_margin_y_,0.0);
    nh.param("dmpc/use_expert_system",agent_param_->use_expert_system_,true);
    nh.param("dmpc/dis_tar_warnning",agent_param_->dis_tar_warnning_,5.0);
    nh.param("dmpc/max_dt",agent_param_->max_dt,2.0);
    nh.param("dmpc/velocity_threshold",agent_param_->velocity_threshold,2.0);
    nh.param("dmpc/search_jump",agent_param_->search_jump,1.0);

    //初始化predict_state_
    int predict_horizon = agent_param_->predict_horizon_;
    if (predict_horizon <= 0) {
        ROS_ERROR("Invalid prediction horizon: %d", predict_horizon);
        return;
    }
    predict_state_.clear();
    predict_state_.resize(predict_horizon);
    for (int i = 0; i < predict_horizon; ++i) {
        predict_state_[i].position = Eigen::Vector3d::Zero();
        predict_state_[i].yaw = 0.0;
    }
    ROS_INFO("DMPC initialized with prediction horizon = %d", predict_horizon);
}

static double action_to_yaw(int action, bool use_large_angles = false) {
    if (use_large_angles) {
        // 大角度模式：-90°, 0°, 90°（单位：弧度）
        static const double yaw_options_large[3] = { -90.0 * M_PI / 180.0, 0.0, 90.0 * M_PI / 180.0 };
        if (action < 0) action = 0;
        if (action > 2) action = 2;
        return yaw_options_large[action];
    } else {
        // 默认模式：-30°, 0°, 30°（单位：弧度）
        static const double yaw_options[3] = { -30.0 * M_PI / 180.0, 0.0, 30.0 * M_PI / 180.0 };
        if (action < 0) action = 0;
        if (action > 2) action = 2;
        return yaw_options[action];
    }
}


//dmpc求解主函数---每次调用一次这个函数则决策一次，生成一个位置点
std::vector<PredictState> DMPC::RH_GA() {
    ROS_INFO("RH_GA start!");
    ros::NodeHandle nh;
    init(nh);
    //init(20,5,0.5,0.5,5,2,predict_state_.size());
    std::vector<PredictState> best_state = solve();
    //std::cout<<best_state.yaw<<std::endl;
    //std::cout<<best_state.position<<std::endl;
    return best_state; 
    //return best_sequence;
}

//计算目标函数jA: 搜索收益 - 优化版本
std::pair<double, double> DMPC::jA() {
    if (!env_) {
        ROS_WARN("DMPC: Environment pointer is null.");
        return std::make_pair(0.0, 0.0);
    }

    std::string current_hash = generateTrajectoryHash(predict_state_);
    
    // 直接检查缓存，无需 last_trajectory_hash_ 比较
    if (grid_cache_.find(current_hash) != grid_cache_.end()) {
        return grid_cache_[current_hash].benefit;
    }
    
    // 计算新结果
    std::vector<int> covered_grids = env_->getGridInPredictState(predict_state_);
    std::pair<double, double> benefit = env_->calculateSearchBenefit(covered_grids);
    
    // 更新缓存
    GridCache cache_entry;
    cache_entry.covered_grids = covered_grids;
    cache_entry.benefit = benefit;
    cache_entry.valid = true;
    grid_cache_[current_hash] = cache_entry;
    
    return benefit;
}

// 生成轨迹哈希值
std::string DMPC::generateTrajectoryHash(const std::vector<PredictState>& trajectory) {
    std::ostringstream oss;
    for (const auto& state : trajectory) {
        oss << std::fixed << std::setprecision(2) 
            << state.position.x() << "," << state.position.y() << "," << state.yaw << ";";
    }
    return oss.str();
}

double DMPC::jB(const std::vector<PredictState>& predictStates) {
    int m = predictStates.size();

    if (m <= 1) {
        return 0.0;
    }

    double sum_maneuver = 0.0;

    // yaw 差值代价
    for (int i = 0; i < m - 1; ++i) {
        sum_maneuver += std::abs(predictStates[i + 1].yaw - predictStates[i].yaw);
    }

    double maneuver_cost = sum_maneuver / static_cast<double>(m - 1);

    // 穿越探索过区域的惩罚
    double explored_penalty = 0.0;
    std::vector<PredictState> pred_seq = predictStates;

    for (const auto& state : pred_seq) {
         // 检查该位置是否已被其他无人机探索
        Eigen::Vector3i pos_id;
        env_->posToIndex(state.position, pos_id);
        int index = env_->indexToAddress(pos_id);
        if (index >= 0 && index < env_->grid_data_.size()) {
            if (env_->grid_data_[index].detect_num_ == -1) {
                explored_penalty += 100.0;  // 每次穿越已探索区域就加惩罚（可调）
            }
        }
    }

    return maneuver_cost + explored_penalty;
}


//计算目标函数jC：避碰代价
double DMPC::jC() {
    const double d_max = agent_param_->apf_distance_;
    const double miu = agent_param_->apf_param1_;
    const double k = agent_param_->apf_param2_;

    const int pt_num = predict_state_.size();
    if (pt_num == 0 || agents_state_history_ == nullptr) return 0.0;

    const int uav_num = agents_state_history_->size();
    const int uav_id = agent_param_->agent_id_;
    double apf_value = static_cast<double>(uav_num - 1);

    for (int i = 0; i < pt_num; ++i) {
        const Eigen::Vector3d& pred_pos = predict_state_[i].position;
        Eigen::Vector2d field_sum(0.0, 0.0);

        for (int j = 0; j < uav_num; ++j) {
            if (j == uav_id) continue;  // 排除自身

            const std::deque<AgentState>& history = (*agents_state_history_)[j];
            if (history.empty()) continue;

            const Eigen::Vector3d& teammate_pos = history.back().position;
            Eigen::Vector2d diff = (pred_pos - teammate_pos).head<2>();
            double dist = diff.norm();

            if (dist < d_max && dist > 1e-6) {
                field_sum += k * std::exp(-miu * dist) * (diff / dist);
            }
        }

        apf_value -= field_sum.norm() / static_cast<double>(pt_num);
    }

    return apf_value;
}


//=============================================
//遗传算法
// void DMPC::init(int population_size, int generation_max, 
//                         double crossover_fraction, double mutation_rate,
//                         int best_stall_max, int elite_count,int max_steps) {
//     // 参数校验
//     if (population_size <= 0) throw std::invalid_argument("Population size must be positive");
//     if (generation_max <= 0) throw std::invalid_argument("Max generations must be positive");
//     if (crossover_fraction < 0.0 || crossover_fraction > 1.0) 
//         throw std::invalid_argument("Crossover fraction must be between 0 and 1");
//     if (mutation_rate < 0.0 || mutation_rate > 1.0)
//         throw std::invalid_argument("Mutation rate must be between 0 and 1");
//     if (best_stall_max <= 0) throw std::invalid_argument("Best stall max must be positive");
//     if (elite_count < 0) throw std::invalid_argument("Elite count cannot be negative");

//     // 存储参数（实际使用时会传递给EA）
//     params_ = {
//         population_size,
//         generation_max,
//         crossover_fraction,
//         mutation_rate,
//         best_stall_max,
//         elite_count,
//         max_steps
//     };
// }
void DMPC::init(ros::NodeHandle &nh){
    //ros::NodeHandle nh; 
    nh.param("population_size", ga_params_.population_size, 50);      // 从50减少到20
    nh.param("generation_max", ga_params_.generation_max, 20);        // 从200减少到50
    nh.param("crossover_fraction", ga_params_.crossover_fraction, 0.8); // 从0.7增加到0.8
    nh.param("mutation_rate", ga_params_.mutation_rate, 0.15);        // 从0.1增加到0.15
    nh.param("best_stall_max", ga_params_.best_stall_max, 3);         // 从10减少到3
    nh.param("elite_count", ga_params_.elite_count, 1);               // 从2减少到1
    nh.param("max_steps", ga_params_.max_steps, 10);

    // 参数校验
    if (ga_params_.population_size <= 0) throw std::invalid_argument("Population size must be positive");
    if (ga_params_.generation_max <= 0) throw std::invalid_argument("Max generations must be positive");
    if (ga_params_.crossover_fraction < 0.0 || ga_params_.crossover_fraction > 1.0) 
        throw std::invalid_argument("Crossover fraction must be between 0 and 1");
    if (ga_params_.mutation_rate < 0.0 || ga_params_.mutation_rate > 1.0)
        throw std::invalid_argument("Mutation rate must be between 0 and 1");
    if (ga_params_.best_stall_max <= 0) throw std::invalid_argument("Best stall max must be positive");
    if (ga_params_.elite_count < 0) throw std::invalid_argument("Elite count cannot be negative");
    
}

std::vector<PredictState> DMPC::solve() {

    // 在开始优化前调用专家系统，调整参数
    if (agent_param_->use_expert_system_ && !Expert_System()) {
        ROS_WARN("Expert System failed, using default parameters");
    }

    int horizon = agent_param_->predict_horizon_;
    if (horizon <= 0) {
        ROS_ERROR("Invalid prediction horizon: %d", horizon);
        return {};
    }
    
    // 尝试不同的参数组合
    double max_dt = agent_param_->max_dt;
    std::vector<std::pair<double, bool>> param_combinations = {
        {max_dt, false},
        {max_dt/2, false},
        {max_dt/4, false},
        {max_dt/8, false},
        {max_dt/16, false}
        // {2.0, false},   // 默认：dt=2.0, 小角度
        // {1.0, false},   // dt=1.0, 大角度
        // {0.5, false},    // dt=0.5, 小角度
        // {0.5, true}     // dt=0.5, 大角度
    };
    
    for (const auto& params : param_combinations) {
        double dt = params.first;
        bool use_large_angles = params.second;
        
        ROS_INFO("Trying with dt=%.1f, large_angles=%s", dt, use_large_angles ? "true" : "false");
        
        // 配置GA引擎 - 优化CPU占用
        GA_Type ga_obj;
        ga_obj.problem_mode = EA::GA_MODE::SOGA;
        
        // === 核心计算参数优化 ===
        ga_obj.multi_threading = true;           // 关闭多线程 (最重要!)
        //ga_obj.dynamic_threading = false;         // 关闭动态线程
        //ga_obj.N_threads = 1;                     // 限制线程数为1
        
        // === 算法参数 ===
        ga_obj.population = ga_params_.population_size;
        ga_obj.generation_max = ga_params_.generation_max;
        ga_obj.crossover_fraction = ga_params_.crossover_fraction;
        ga_obj.mutation_rate = ga_params_.mutation_rate;
        ga_obj.best_stall_max = ga_params_.best_stall_max;
        ga_obj.elite_count = ga_params_.elite_count;
        
        // // === 早停参数优化 ===
        // ga_obj.tol_stall_best = 1e-3;             // 放宽最佳解容忍度
        // ga_obj.tol_stall_average = 1e-2;          // 放宽平均解容忍度
        
        // // === 系统参数优化 ===
        // ga_obj.verbose = false;                   // 关闭详细输出
        // ga_obj.idle_delay_us = 100;               // 减少空闲延迟
        // ga_obj.use_quick_sort = true;             // 使用快速排序
        
        // // === 多目标优化参数 ===
        // ga_obj.enable_reference_vectors = false;  // 关闭参考向量
        // ga_obj.reference_vector_divisions = 0;    // 关闭参考向量分割
        
        // 绑定回调函数
        ga_obj.init_genes = [this](MySolution& p, const std::function<double(void)>& rnd01) {
            this->init_genes(p, rnd01);
        };
        ga_obj.eval_solution = [this, dt, use_large_angles](const MySolution& p, MyMiddleCost &c) {
            return this->evaluateFitness(p, c, dt, use_large_angles);
        };
        
        ga_obj.mutate = [this](const MySolution& X_base, const std::function<double(void)> &rnd01, double shrink_scale) {
            return this->mutate(X_base, rnd01, shrink_scale);
        };
        ga_obj.crossover = [this](const MySolution& p1, const MySolution& p2, const std::function<double(void)>& rnd01) {
            return this->crossover(p1, p2, rnd01);
        };
        ga_obj.calculate_SO_total_fitness = [this](const GA_Type::thisChromosomeType &X) {
            return this->calculate_SO_total_fitness(X);
        };
        ga_obj.SO_report_generation = [this](int generation_number, const Generation_type &last_generation, const MySolution& best_genes) {
            return this->SO_report_generation(generation_number, last_generation, best_genes);
        };
        
        // 初始化种群并运行优化
        ga_obj.solve();
        
        // 获取最优解
        auto& best_chromosome = ga_obj.last_generation.chromosomes[ga_obj.last_generation.best_chromosome_index];
        double best_reward = best_chromosome.middle_costs.total_reward;
        
        // 检查是否找到可行解
        if (best_reward > -900) {
            ROS_INFO("Found feasible solution with dt=%.1f, large_angles=%s", dt, use_large_angles ? "true" : "false");
            
            const auto& best_solution = best_chromosome.middle_costs.predict_states;
            const auto& best_actions = best_chromosome.genes.actions;
            
            // 打印最终最佳动作序列和reward
            std::ostringstream oss;
            oss << "Final best actions: ";
            for (auto a : best_actions) oss << a << " ";
            oss << "| Final best total_reward: " << best_reward;
            ROS_INFO_STREAM(oss.str());
            
            std::vector<PredictState> best_yaws;
            best_yaws = best_solution;
            if (best_yaws.size() > 1){
                best_yaws.resize(3);
            };
            //ROS_INFO("best_yaws: %f", best_yaws[0].yaw);
            
            return best_yaws;
        } else {
            ROS_ERROR("No feasible solution found with dt=%.1f, large_angles=%s, trying next combination", 
                     dt, use_large_angles ? "true" : "false");
        }
    }
    
    // 如果所有参数组合都失败，返回默认解
    ROS_ERROR("No feasible solution found with any parameter combination, returning default");
    
    // 返回飞控当前位置作为目标点（异步GA与主线程存在一定延时，只是返回了一个default_trajectory数据，实际只使用了size()，没有使用里面的数据）
    std::vector<PredictState> default_trajectory;
    PredictState default_state;
    int uav_id = agent_param_->agent_id_;
    const std::deque<AgentState>& state_history = (*agents_state_history_)[uav_id];
    default_state.position = state_history.back().position;
    default_state.yaw = state_history.back().yaw;
    default_trajectory.push_back(default_state);
    
    ROS_INFO("Returning default trajectory with 1 point");
    return default_trajectory;
}

void DMPC::init_genes(MySolution& p, const std::function<double(void)>& rnd01) {
     p.actions.resize(ga_params_.max_steps);
    for (int& a : p.actions) {
        // 生成随机动作（rnd01()范围[0,3)）
        a = static_cast<int>(rnd01() * 3);
    }
}

std::vector<PredictState> DMPC::generatePredictState(std::vector<double> yaw_seq, double dt, bool use_next_target, const PredictState* next_target) {
    std::vector<PredictState> predict_states;

    // 安全检查
    if (!agent_param_ || !agents_state_history_ || agents_state_history_->size() <= agent_param_->agent_id_) {
        ROS_WARN("DMPC: Invalid agent parameters or state history.");
        return predict_states;
    }

    int uav_id = agent_param_->agent_id_;
    const std::deque<AgentState>& state_history = (*agents_state_history_)[uav_id];

    if (state_history.empty()) {
        ROS_WARN("DMPC: Agent %d has empty state history.", uav_id);
        return predict_states;
    }

    Eigen::Vector3d pos;
    double yaw;

    if(use_next_target && next_target != nullptr){
        // 异步GA计算：使用下一个目标点作为起始位置
        pos = next_target->position;
        yaw = next_target->yaw;
        //ROS_INFO("DMPC: Using next target as start point: (%.2f, %.2f, %.2f), yaw=%.2f", 
            //pos.x(), pos.y(), pos.z(), yaw);
    } else {
        // 正常规划：使用飞控当前位置
        const AgentState& current = state_history.back();
        // ROS_INFO("generatePredictState: %f %f %f", current.position.x(), current.position.y(), current.position.z());
        pos = current.position;
        yaw = current.yaw;  // 当前yaw角（单位：弧度）
        ROS_INFO("DMPC: Using current position as start point: (%.2f, %.2f, %.2f), yaw=%.2f", 
            pos.x(), pos.y(), pos.z(), yaw);
    }

    // double v = current.velocity.norm();
    // double v = 2.0; //速度,但这个速度应当是无人机的当前速度...***
    // double dt = 2.0;  // 可替换为参数：预测步长间隔
    double velocity_threshold = agent_param_->velocity_threshold;
    double search_jump = agent_param_->search_jump;

    for (double delta_yaw : yaw_seq) {
        yaw += delta_yaw;  // 相对角度累加，得到当前预测角度

        Eigen::Vector3d delta;
        delta << search_jump * velocity_threshold * dt * cos(yaw),
                 search_jump * velocity_threshold * dt * sin(yaw),
                 0.0;

        pos += delta;


        PredictState ps;
        ps.position = pos;
        ps.yaw = yaw;

        predict_states.push_back(ps);
    }

    return predict_states;
}

const std::vector<Target>& DMPC::getLatestTargetsInfo() const{
    if(!env_){
        static std::vector<Target> empty_targets;
        return empty_targets;
    }
    return env_->getTargetsInfoRef();
}
bool DMPC::Expert_System(){
    //获取最新的目标信息
    const std::vector<Target>& targets_info = getLatestTargetsInfo();
    ROS_INFO("targets_info: %d", targets_info.size());
    int target_num = targets_info.size();

    if(target_num == 0){
        ROS_WARN("Expert_System: No targets info available");
        return false;
    }

    double dis_min = 1e8;
    double dis_warn = agent_param_->dis_tar_warnning_;

    //获取当前无人机位置

    //获取无人机id
    int uav_id = agent_param_->agent_id_;
    const std::deque<AgentState>& state_history = (*agents_state_history_)[uav_id];

    if(state_history.empty()){
        ROS_WARN("Expert_System: Empty state history for UAV %d", uav_id);
        return false;
    }

    Eigen::Vector3d current_pos = state_history.back().position;//当前无人机位置

    //计算专家系统1的输入：无人机与目标之间的最小距离
    for(int i = 0; i< target_num; i++){
        double dis = sqrt(pow(current_pos.x() - targets_info[i].position.x(), 2) + 
                   pow(current_pos.y() - targets_info[i].position.y(), 2));
        if (dis < dis_min){
            dis_min = dis;
        }
    }
    double E1 = dis_min / dis_warn;

    //计算专家系统2的输入：目标的探测概率
    double E2 = 0.0;
    // 遍历所有栅格，检查概率 > 0.8 的栅格数量
    if(env_ && !env_->getGridData().empty()){
        int tar_find = 0;
        const std::vector<GridData>& grid_data = env_->getGridData();
        for(int i = 0; i < grid_data.size(); i++){
            if(grid_data[i].probability_ > 0.8){
                tar_find++;
            }
        }
        E2 = static_cast<double>(tar_find) / target_num;
    }

    // 根据专家系统输出调整参数
    // 专家系统1：根据距离调整搜索跳跃和碰撞权重
    if (E1 < 1.0) {
        // 当接近目标时，减小搜索范围，增加碰撞权重
        agent_param_->search_jump = 0.4;  // 减小跳跃网格数
        agent_param_->k_wJC = 2.0;      // 增加碰撞权重系数
    } else if (E1 >= 1.0 && E1 < 2.0) {
        agent_param_->search_jump = 0.6;
        agent_param_->k_wJC = 1.0;
    } else {
        agent_param_->search_jump = 1.0;
        agent_param_->k_wJC = 0.8;
    }
    
    // 专家系统2：根据发现概率调整权重和基因长度
    if (E2 < 0.75) {
        agent_param_->k_wJA1 = 1.0;
        agent_param_->k_wJA2 = 1.0;
        //ga_params_.max_steps = 8;
    } else if (E2 >= 0.75 && E2 < 1.0) {
        agent_param_->k_wJA1 = 0.8;
        agent_param_->k_wJA2 = 1.2;
        //ga_params_.max_steps = 10;
    } else {
        agent_param_->k_wJA1 = 0.4;
        agent_param_->k_wJA2 = 1.6;
        //ga_params_.max_steps = 12;
        //agent_param_->search_jump = 4;  // 重新调整搜索跳跃
    }
    
    ROS_INFO("Expert System: E1=%.3f, E2=%.3f, k_wJC=%.2f, k_wJA1=%.2f, k_wJA2=%.2f, max_steps=%d", 
             E1, E2, agent_param_->k_wJC, 
             agent_param_->k_wJA1, agent_param_->k_wJA2, ga_params_.max_steps);
    
    return true;
}

// 
bool DMPC::isLineIntersectingCircle(const Eigen::Vector2d& line_start, const Eigen::Vector2d& line_end, const Eigen::Vector3d& circle_center, double circle_radius) {
    // 将线段转换为向量形式
    Eigen::Vector2d line_vec = line_end - line_start;
    Eigen::Vector2d center_to_start = Eigen::Vector2d(circle_center.x(), circle_center.y()) - line_start;

    // 计算线段长度的平方
    double line_length_sq = line_vec.squaredNorm();

    // 如果线段长度为0，检查起点是否在圆内
    if (line_length_sq < 1e-10) {
    return center_to_start.norm() <= circle_radius;
    }

    // 计算投影参数 t (0 <= t <= 1 表示在线段上)
    double t = center_to_start.dot(line_vec) / line_length_sq;

    // 限制 t 在 [0,1] 范围内
    t = std::max(0.0, std::min(1.0, t));

    // 计算圆中心到线段上最近点的向量
    Eigen::Vector2d closest_point = line_start + t * line_vec;
    Eigen::Vector2d center_to_closest = Eigen::Vector2d(circle_center.x(), circle_center.y()) - closest_point;

    // 检查最近点是否在圆内
    //return center_to_closest.norm() <= circle_radius;
    return center_to_closest.norm() <= (circle_radius + 1.0);

}

bool DMPC::evaluateFitness(const MySolution& p, MyMiddleCost& c, double dt, bool use_large_angles) {
    c.total_reward = 0.0;  // 初始化为0
    std::vector<PredictState> predict_states;
    predict_states.clear();

    // 1. 将基因序列转换为yaw角度
    std::vector<double> yaw_seq;
    for(auto a : p.actions) yaw_seq.push_back(action_to_yaw(a, use_large_angles));

    // 2. 生成预测轨迹
    predict_states = generatePredictState(yaw_seq, dt, use_next_target_, next_target_);
    c.predict_states = predict_states;
    predict_state_ = predict_states;
    
    // 边界安全检查
    double x_min = env_->map_param_.map_min_boundary_.x();
    double x_max = env_->map_param_.map_max_boundary_.x();
    double y_min = env_->map_param_.map_min_boundary_.y();
    double y_max = env_->map_param_.map_max_boundary_.y();
    
    double x_margin = agent_param_->safe_margin_x_;
    double y_margin = agent_param_->safe_margin_y_;
    double safe_obs = agent_param_->safe_obs_;
    double safe_uav = agent_param_->safe_uav_;
    
    // 获取障碍物列表
    const std::vector<Obstacle>& obstacles = env_->obs;
    
    bool flag = false;  // 安全标志，false表示安全，true表示不安全
    
// 检查预测轨迹的安全性
for (size_t i = 0; i < predict_state_.size(); i++) {
    const auto& state = predict_state_[i];
    Eigen::Vector2d position(state.position.x(), state.position.y());
    
    // 检查是否超出地图边界
    if(position.x() < x_min || position.x() > x_max || position.y() < y_min || position.y() > y_max)
    {
       // ROS_WARN("Boundary violation detected: pos(%.2f, %.2f), bounds[%.2f,%.2f]x[%.2f,%.2f]", 
                //  position.x(), position.y(), x_min, x_max, y_min, y_max);
        flag = true;
        c.total_reward =- 1000;  // 直接设为-1000，不计算搜索收益
        break;
    }
    
    // 检查是否超出安全边界
    if((position.x() >= x_min && position.x() < x_min + x_margin) ||
       (position.x() > x_max - x_margin && position.x() <= x_max) ||
       (position.y() >= y_min && position.y() < y_min + y_margin) ||
       (position.y() > y_max - y_margin && position.y() <= y_max))
    {
        c.total_reward -= 50;
    }
    
    // 计算避障代价
    for (const auto& obs : obstacles) {
        double dx = position.x() - obs.position.x();
        double dy = position.y() - obs.position.y();
        double d = std::sqrt(dx * dx + dy * dy);

        if (d <= (obs.radius + 0.5)) {
            ROS_WARN("Obstacle collision detected: distance=%.2f, radius=%.2f", d, obs.radius);
            flag = true;
            c.total_reward = -1000;  // 碰撞也设为-1000
            break;
        }
        if (d > (obs.radius + 0.5) && d < (obs.radius + safe_obs)) {
            c.total_reward -= 5;  // 接近障碍物的小惩罚
        }
    }

    //检查路径连续性
    if (i > 0){
        const auto& prev_state = predict_state_[i-1];
        Eigen::Vector2d prev_position(prev_state.position.x(), prev_state.position.y());
        
        //判断是否路径穿过障碍物
        // if(!isPathSafe(prev_position, position, obstacles)){
        //     flag = true;
        //     c.total_reward -= 1000;
        //     ROS_INFO("path safe violation detected111111111111111111111111111111111111111111111111111111111111111");
        //     break;
        // }

        for (const auto& obs : obstacles) {
            if (isLineIntersectingCircle(prev_position, position, obs.position, obs.radius)) {
                //flag = true;
                c.total_reward = c.total_reward-10;  // 路径穿过障碍物，收益设为-1000
                ROS_INFO("Path safety violation: path crosses through obstacle at step %zu", i);
                //break;
            }
        }
    }  
    if (flag) break;  // 如果发现违规，立即退出
}
    
    // 只有在安全的情况下才计算搜索收益
    if (!flag) {

        //使用临时变量，不修改原始权重
        double temp_w_jA1, temp_w_jA2, temp_w_jB, temp_w_jC;
        if(agent_param_->use_expert_system_){
            temp_w_jA1 = agent_param_->w_jA1 * agent_param_->k_wJA1;
            temp_w_jA2 = agent_param_->w_jA2 * agent_param_->k_wJA2;
            temp_w_jB = agent_param_->w_jB;  // 不需要乘以系数
            temp_w_jC = agent_param_->w_jC * agent_param_->k_wJC;
        }else{
            temp_w_jA1 = agent_param_->w_jA1;
            temp_w_jA2 = agent_param_->w_jA2;
            temp_w_jB = agent_param_->w_jB;
            temp_w_jC = agent_param_->w_jC;
        }
        // ROS_INFO("temp_w_jA1=%.2f, temp_w_jA2=%.2f, temp_w_jB=%.2f, temp_w_jC=%.2f", 
        //     temp_w_jA1, temp_w_jA2, temp_w_jB, temp_w_jC);
   
        // 使用临时变量计算目标函数值
        double jA_val = temp_w_jA1 * jA().first + temp_w_jA2 * jA().second;
        
        // 早期终止：如果jA值已经很小，可以早期终止
        if (jA_val < -500.0) {
            c.total_reward = jA_val;
            return true;  // 早期终止
        }
        
        double jB_val = temp_w_jB * jB(predict_states);
        double jC_val = temp_w_jC * jC();
        // ROS_INFO("jA_val=%.2f, jB_val=%.2f, jC_val=%.2f", jA_val, jB_val, jC_val);
        // ROS_INFO("JA.first=%.2f, JA.second=%.2f", jA().first, jA().second);
        //c.total_reward += jA_val + jB_val + jC_val;
        c.total_reward += jA_val - jB_val - jC_val;      

        // ROS_INFO("w_jA1=%.2f, w_jA2=%.2f, w_jB=%.2f, w_jC=%.2f, k_wJA1=%.2f, k_wJA2=%.2f, k_wJC=%.2f", 
        //          agent_param_->w_jA1, agent_param_->w_jA2, agent_param_->w_jB, agent_param_->w_jC, 
        //          agent_param_->k_wJA1, agent_param_->k_wJA2, agent_param_->k_wJC);

    }
    
    // 打印动作序列和总reward
    // std::ostringstream oss;
    // oss << "actions: ";
    // for (auto a : p.actions) oss << a << " ";
    // oss << " | total_reward: " << c.total_reward;
    // if (flag) {
    //     oss << " (VIOLATION)";
    // }
    // if (use_large_angles) {
    //     oss << " [LARGE_ANGLES]";
    // }
    // if (dt != 2.0) {
    //     oss << " [dt=" << dt << "]";
    // }
    // ROS_INFO_STREAM(oss.str());
    
    return true;
}

bool DMPC::isPathSafe(const Eigen::Vector2d& start, const Eigen::Vector2d& end, const std::vector<Obstacle>& obstacles){
    //检查路径是否安全
    const int num_samples = 20;
    for(int i = 0; i < num_samples; i++){
        double t = static_cast<double>(i) / num_samples;
        Eigen::Vector2d sample_point = start + t *(end - start);

        for(const auto& obs : obstacles){
            double dx = sample_point.x() - obs.position.x();
            double dy = sample_point.y() - obs.position.y();
            double d = std::sqrt(dx * dx + dy * dy);

            if(d <= (obs.radius + 0.3)){
                return false;
            }
        }
    }
    return true;
}

DMPC::MySolution DMPC::mutate(
    const MySolution& X_base, 
    const std::function<double(void)> &rnd01,
    double shrink_scale) 
{
     MySolution new_sol = X_base;
    double mu = 0.2 * shrink_scale;  // 变异概率（动态调整）
    for (int& a : new_sol.actions) {
        if (rnd01() < mu) {
            a = static_cast<int>(rnd01() * 3);  // 随机生成新动作
        }
    }
    return new_sol;
}

DMPC::MySolution DMPC::crossover(
    const MySolution& p1,
    const MySolution& p2,
    const std::function<double(void)>& rnd01) 
{
    MySolution new_sol;
    int cut_point = static_cast<int>(rnd01() * ga_params_.max_steps);  // 随机选择交叉点
    for (int i=0; i<ga_params_.max_steps; ++i) {
        // 前半部分取自父代1，后半部分取自父代2
        new_sol.actions.push_back(i < cut_point ? p1.actions[i] : p2.actions[i]);
    }
    return new_sol;
}

double DMPC::calculate_SO_total_fitness(const GA_Type::thisChromosomeType &X) {
    // OpenGA默认最小化目标，所以对奖励取负
    return -X.middle_costs.total_reward;
}

// 每代结果报告函数
void DMPC::SO_report_generation(int generation_number, const Generation_type &last_generation, const MySolution& best_genes) {
    // 获取最佳个体的reward
    const auto& best_chromosome = last_generation.chromosomes[last_generation.best_chromosome_index];
    double best_reward = best_chromosome.middle_costs.total_reward;

    // 打印最佳动作序列和reward
    // std::ostringstream oss;
    // oss << "Generation [" << generation_number << "], Best actions: ";
    // for (auto a : best_genes.actions) oss << a << " ";
    // oss << "| Best total_reward: " << best_reward;
    // ROS_INFO_STREAM(oss.str());
    
    
    // //控制台输出
    // std::cout << "Generation [" << generation_number << "], "
    //      << "Best=" << last_generation.best_total_cost << ", "
    //      << "Average=" << last_generation.average_cost << ", "
    //      << "Best genes=" << best_genes.to_string() << "\n"
    //      << "Path: ";
    
    // for (size_t i = 0; i < best_path.size(); ++i) {
    //     std::cout << "(" << best_path[i].first << "," << best_path[i].second << ")";
    //     if (i != best_path.size() - 1) std::cout << " -> ";
    // }
    // std::cout << std::endl;
    // std::cout << "\nExe_time=" << last_generation.exe_time << std::endl;
}

