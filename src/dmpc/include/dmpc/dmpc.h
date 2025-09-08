#ifndef DMPC_H
#define DMPC_H

#include <memory>
#include <vector>
#include <unordered_map>
#include <string>
#include <sstream>
#include <iomanip>
#include <search_env/search_environment.h>
#include"openGA.hpp"



class DMPC {
public:
    DMPC();
    ~DMPC();

    void initDmpc(ros::NodeHandle &nh); //dmpc初始化，负责读取ros参数等
    void init(ros::NodeHandle &nh);
    std::vector<PredictState> RH_GA();  // dmpc求解主函数：执行滚动优化，将决策点发给控制器执行(或者在search_manager的主函数中)
    //std::vector<PredictState> generatePredictState(std::vector<double> yaw_seq, double dt, bool use_next_target, const PredictState* next_target);  // 根据传入的yaw序列生成预测路径序列
    std::pair<double, double> jA();  // 计算目标函数A，计算预测的路径上目标存在概率和环境不确定度
    double jB(const std::vector<PredictState>& predictStates);  // 目标函数B：机动成本 根据yaw序列（-30度 0度 30度）计算
    //JB函数输入:yaw序列 输出：该yaw序列的机动cost
    double jC();  // 计算目标函数C，根据预测状态序列和其他无人机位置输出APF值
    //JC函数输入: state_history_ 、 预测状态序列 输出：APF值

    // 设置指向 SearchManager 数据的指针
    void setAgentsStateHistory(std::vector<std::deque<AgentState>>* agents_history) {
        agents_state_history_ = agents_history;
    }
    // 设置指向 agent_param_ 的指针
    void setAgentParam(AgentParam* agent_param)
    {
        agent_param_ = agent_param;
    }
    //设置共享指针env_
    void setEnvironment(std::shared_ptr<SearchEnvironment> env) {
        env_ = env;
    }

    //设置是否使用next_target
    void setStartPositonMode(bool use_next_target, const PredictState* next_target){
        use_next_target_ = use_next_target;
        next_target_ = next_target;
    }

    //检查路径是否安全
    bool isPathSafe(const Eigen::Vector2d& start, const Eigen::Vector2d& end, const std::vector<Obstacle>& obstacles);
    bool isLineIntersectingCircle(const Eigen::Vector2d& line_start, const Eigen::Vector2d& line_end, const Eigen::Vector3d& circle_center, double circle_radius);

    
    // //遗传算法
    // void init(int population_size = 500, int generation_max = 2000, 
    //           double crossover_fraction = 0.1, double mutation_rate = 0.9,
    //           int best_stall_max = 50, int elite_count = 10,int max_steps=10);  //种群大小,最大迭代次数,交叉概率,变异概率,最佳解停滞次数上限,每代保留的精英数量
    
    // 执行优化，返回最优的yaw序列
    std::vector<PredictState> solve();
    //遗传算法
    struct GA_Params{
        int population_size;
        int generation_max;
        double crossover_fraction;
        double mutation_rate;
        int best_stall_max;
        int elite_count;
        int max_steps;
    };

    const std::vector<Target>& getLatestTargetsInfo() const;
    bool Expert_System();

private:
    // 成员变量
    //GA_Params param_GA_;
    //std::vector<std::vector<double>> obj_data_;
    //std::vector<std::vector<double>> proba_;
    //std::vector<std::vector<double>> uncer_;
    AgentParam* agent_param_ = nullptr;
    std::vector<std::deque<AgentState>>* agents_state_history_ = nullptr;  // 指针存储 SearchManager 的数据
    std::vector<PredictState> predict_state_; //预测状态序列(位置+偏航角)
    bool use_next_target_ = false;
    const PredictState* next_target_ = nullptr;

    //std::unique_ptr<ExpertSystem> Expertsystem_;
    //std::unique_ptr<GeneticAlgorithm> Ga_;

    std::shared_ptr<SearchEnvironment> env_;
    //void initGaPopulation();  // 初始化GA种群

    GA_Params ga_params_;
    
    // 缓存优化相关
    struct GridCache {
        std::vector<int> covered_grids;
        std::pair<double, double> benefit;
        bool valid = false;
    };
    
    std::unordered_map<std::string, GridCache> grid_cache_;
    std::string last_trajectory_hash_;
    
    // 生成轨迹哈希值
    std::string generateTrajectoryHash(const std::vector<PredictState>& trajectory);

    // 个体解决方案结构体
    struct MySolution {
        std::vector<int> actions;  // 动作序列
        // 将动作序列转换为字符串表示
        std::string to_string() const {
            std::string s = "[";
            for (size_t i=0; i<actions.size(); ++i) {
                s += std::to_string(actions[i]);
                if(i != actions.size()-1) s += ",";
            }
            s += "]";
            return s;
        }
    };

    // 中间成本结构体（用于记录路径信息）
    struct MyMiddleCost {
        double total_reward;  // 总奖励值
        std::vector<PredictState> predict_states;
    };

    typedef EA::Genetic<MySolution, MyMiddleCost> GA_Type;
    typedef EA::GenerationType<MySolution, MyMiddleCost> Generation_type;


    // 初始化基因（创建随机动作序列）
    void init_genes(MySolution& p, const std::function<double(void)>& rnd01);

    // 适应度函数
    bool evaluateFitness(const MySolution& p, MyMiddleCost &c, double dt = 2.0, bool use_large_angles = false);
    
    // 生成预测状态序列
    std::vector<PredictState> generatePredictState(std::vector<double> yaw_seq, double dt = 2.0, bool use_next_target = false, const PredictState* next_target = nullptr);
    
    // 变异操作（随机改变部分基因）
    MySolution mutate(const MySolution& X_base, const std::function<double(void)> &rnd01, double shrink_scale);

    // 交叉操作（单点交叉）
    MySolution crossover(const MySolution& p1, const MySolution& p2, const std::function<double(void)>& rnd01);

    // 计算总适应度（将奖励转换为最小化问题的成本）
    double calculate_SO_total_fitness(const GA_Type::thisChromosomeType &X);

    //每代输出报告
    void SO_report_generation(int generation_number, const Generation_type &last_generation, const MySolution& best_genes);
};

#endif // DMPC_H
