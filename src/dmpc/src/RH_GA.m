%**********************************************************************************
% 描述: 基于遗传算法计算无人机的动作序列
% 输入:        uav                     无人机结构
% 输入:        OBS                     障碍物结构数组
% 输出:       obj_data                用于记录目标函数值的矩阵
% 输出:       best_individual         最优动作序列
% 输出:       uav                     无人机结构
%***********************************************************************************

function [obj_data, best_individual, uav] = RH_GA(uav, OBS)
    mapgrid = size(uav.proba);                                    % 获取网格地图的行数和列数
    param = uav.param_GA;                                         % 获取遗传算法参数
    pop_num = param.population_num;                               % 获取种群数量
    obj_data = zeros(4, 4);                                        % 用于记录目标函数值的矩阵
    w_JA1 = uav.w_JA1 * uav.k_wJA1;                                 % JA1的修正系数
    w_JA2 = uav.w_JA2 * uav.k_wJA2;                                 % JA2的修正系数
    w_JB = uav.w_JB;                                              % JB的修正系数
    w_JC = uav.w_JC * uav.k_wJC;                                    % JC的修正系数
    JA1_max = -1000;  % 目标存在概率(JA1)的最大值和最小值，用于记录遗传算法迭代过程中的最优和最差值
    JA1_min = 1000; 
    JA2_max = -1000; % 环境不确定性(JA2)的最大值和最小值，用于记录遗传算法迭代过程中的最优和最差值
    JA2_min = 1000;
    JB_max = -1000;  % 机动代价(JB)的最大值和最小值，用于记录遗传算法迭代过程中的最优和最差值
    JB_min = 1000;
    JC_max = -1000; % 势函数值(JC)的最大值和最小值，用于记录遗传算法迭代过程中的最优和最差值
    JC_min = 1000;
    best_fit = -1000; % 遗传算法中记录的最优适应度值，初始值设为-1000表示初始时没有找到任何有效的解
    prior_action = [0, -1, 1]; % 无人机的可能动作集合：

    %% 使用遗传算法求解动作序列
    while best_fit < 0
        % 根据无人机任务类型选择不同的处理逻辑
        switch uav.task
            case 0  % 任务类型0：不考虑搜索收益计算固定翼无人机的动作序列
                % 设置迭代次数
                iteration = 100; %iteration的递增是在for循环中自动完成的
                
                % 根据搜索步长动态调整基因长度
                if uav.search_jump < 6
                    gene_length = uav.search_jump * 4;  % 小步长时使用较长的基因序列
                elseif uav.search_jump <= 8 && uav.search_jump >= 6
                    gene_length = uav.search_jump * 2;  % 中等步长时使用中等长度的基因序列
                else
                    gene_length = uav.search_jump * 1;  % 大步长时使用较短的基因序列
                end 
                
                % 初始化种群大小和种群矩阵
                pop_num = gene_length * 6;  % 种群数量为基因长度的6倍
                pop = zeros(pop_num, gene_length);  % 创建初始种群矩阵
                
                % 设计初始种群结构
                % 通过6种不同的动作组合方式初始化种群
                % 每种组合都包含prior_action中的动作[0, -1, 1]
                % 0: 保持当前方向
                % -1: 向左转
                % 1: 向右转
                
                % 开始遗传算法迭代
                for i = 1:iteration
                    % 计算每个个体的目标函数值
                    obj_value = zeros(pop_num, 1);
                    
                    % 对每个个体进行评估
                    for j = 1:pop_num
                        % 获取个体基因
                        individual = pop(j, :);%获取单个基因
                        
                        % 基于个体基因生成状态序列
                        [position_series, ~, flag] = Generate_Route(uav, individual); %只需要位置坐标
                        
                        % 检查状态安全性
                        for m = 1:gene_length
                            % 获取当前位置
                            xg = position_series(m, 1);
                            yg = position_series(m, 2);
                            
                            % 检查是否超出地图边界
                            if xg < 1 || xg > mapgrid(1) || yg < 1 || yg > mapgrid(2)
                                flag = 1;
                                obj_value(j, 1) = obj_value(j, 1) - 1000;
                                break;
                            end
                            
                            % 检查是否超出安全边界  % safe_xg无人机到地图x边界的安全网格数
                            if (xg >= 1 && xg < uav.safe_xg) ||...
                                    (xg > (mapgrid(1) - uav.safe_xg) && xg <= mapgrid(1)) ||...
                                    (yg >= 1 && yg < uav.safe_yg) ||...
                                    (yg > (mapgrid(2) - uav.safe_yg) && yg <= mapgrid(2)) %检查左右下上四个边界
                                flag = 1; %如果无人机进入安全边界区域，flag = 1表示不安全
                                obj_value(j, 1) = obj_value(j, 1) - 1; %惩罚值
                            end
                            
                            xr = uav.map_x_min + xg * uav.map_grid_size - 0.5 * uav.map_grid_size; %计算无人机中心点坐标
                            yr = uav.map_y_min + yg * uav.map_grid_size - 0.5 * uav.map_grid_size;
                            [~, obs_num] = size(OBS);

                            % 计算障碍物距离的代价
                            for k = 1:obs_num
                                % 计算当前网格位置到障碍物中心的欧氏距离
                                d = sqrt((xr - OBS(k).x)^2 + (yr - OBS(k).y)^2);            
                                
                                % 情况1：如果距离小于障碍物半径，表示发生碰撞
                                if d < OBS(k).r
                                    flag = 1;                                               % 设置不安全标志
                                    obj_value(j, 1) = obj_value(j, 1) - 100;               % 给予较大的惩罚值
                                    break;                                                  % 发生碰撞，直接退出循环
                                end
                                
                                % 情况2：如果距离在障碍物半径和安全距离之间
                                if d >= OBS(k).r && d < (OBS(k).r + uav.safe_obs)
                                    % 只有当搜索步长大于4时才进行惩罚
                                    % 这是因为大步长时更需要保持安全距离
                                    if uav.search_jump > 4
                                        flag = 1;                                          % 设置不安全标志
                                        obj_value(j, 1) = obj_value(j, 1) - 1;             % 给予较小的惩罚值
                                    end
                                end
                            end
                        end
                        
                        % 如果找到可行解，直接返回
                        if flag == 0 %如果flag = 0，表示无人机在搜索过程中没有遇到任何不安全的情况
                            best_individual = individual;
                            return;
                        end
                    end
                    
                    % 选择最优个体
                    [best_fit, index] = max(obj_value); %max返回最大值和最大值的索引
                    
                    % 如果找到满意解，返回结果
                    if best_fit > -100
                        best_individual = pop(index, :);
                        return;
                    % 如果未找到满意解且搜索步长较小，继续优化
                    elseif uav.search_jump < 8
                        pop = Selection_Champion(pop, obj_value);
                        pop = Mutation(pop, param.mp);
                        pop = Crossover(pop, param.cp);
                    end
                    
                    % 如果达到最大迭代次数且找到相对较好的解，返回结果
                    if i == iteration && uav.search_jump <= 5 && best_fit > -1000
                        best_individual = pop(index, :);
                        return;
                    end
                end
                
                % 如果未找到解，减小搜索步长
                if best_fit <= -100
                    uav.search_jump = uav.search_jump - 2;
                end
                
            case 1  % 任务类型1：计算旋翼无人机的动作序列
                % 初始化种群
                pop = randi([-1, 1], pop_num, param.gene_length);
                
                % 设计初始种群结构
                % 使用6种不同的动作组合方式初始化种群
                
                % 开始遗传算法迭代
                for i = 1:param.iteration
                    % 计算每个个体的目标函数值
                    obj_value = zeros(pop_num, 1);
                    
                    % 对每个个体进行评估
                    for j = 1:pop_num
                        % 获取个体基因并生成状态序列
                        individual = pop(j, :);
                        [position_series, yaw_series, flag] = Generate_Route(uav, individual); %需要位置坐标和航向
                        
                        % 检查状态安全性
                        for m = 1:param.gene_length
                            xg = position_series(m, 1);
                            yg = position_series(m, 2);
                            % 计算地图边界距离的代价
                            % 判断是否超出安全边界
                            if xg < 1 || xg > mapgrid(1) || yg < 1 || yg > mapgrid(2)
                                flag = 1;
                                break;
                            end
                            % 判断是否超出安全边界
                            if (xg >= 1 && xg < uav.safe_xg) ||...
                                    (xg > (mapgrid(1) - uav.safe_xg) && xg <= mapgrid(1)) ||...
                                    (yg >= 1 && yg < uav.safe_yg) ||...
                                    (yg > (mapgrid(2) - uav.safe_yg) && yg <= mapgrid(2))
                                obj_value(j, 1) = obj_value(j, 1) - 5;
                            end
                            xr = uav.map_x_min + xg * uav.map_grid_size - 0.5 * uav.map_grid_size;
                            yr = uav.map_y_min + yg * uav.map_grid_size - 0.5 * uav.map_grid_size;

                            % 计算障碍物距离的代价
                            [~, obs_num] = size(OBS);
                            for k = 1:obs_num
                                d = sqrt((xr - OBS(k).x)^2 + (yr - OBS(k).y)^2);            % 计算网格到障碍物的距离
                                if d < OBS(k).r
                                    flag = 1;
                                    break;
                                end
                                if d >= OBS(k).r && d < (OBS(k).r + uav.safe_obs)
                                    obj_value(j, 1) = obj_value(j, 1) - 5;
                                end
                            end

                            % 检查是否需要考虑其他无人机的预测轨迹
                            if uav.foresee_traj
                                % 获取预测轨迹的总数量
                                [total_foresee, ~] = size(uav.perdict_pos_other);
                                
                                % 遍历所有预测轨迹点
                                for k = 1:total_foresee
                                    % 计算当前无人机位置到预测轨迹点的欧氏距离
                                    d = sqrt((xr - uav.perdict_pos_other(k, 1))^2 +...
                                        (yr - uav.perdict_pos_other(k, 2))^2);
                                    
                                    % 如果距离小于安全距离，给予惩罚
                                    if d < uav.safe_uav
                                        obj_value(j, 1) = obj_value(j, 1) - 1;  % 减小目标函数值作为惩罚
                                    end
                                end
                            end
                        end
                        
                        % 计算状态序列收益
                        if flag == 1
                            obj_value(j, 1) = -1000;
                        else
                            detect_table = Detect_Cover_Grid(uav, position_series, yaw_series);       % 获取视场所覆盖的网格
                            [JA1, JA2] = J_A(detect_table);                            % 计算概率和不确定性
                            JB = J_B(individual);                                     % 计算机动代价
                            JC = J_C(uav, position_series);                            % 计算势函数值

                            obj_value(j, 1) = obj_value(j, 1) +...                       % 计算目标函数值
                                w_JA1 * JA1 + w_JA2 * JA2 + w_JB * JB + w_JC * JC;

                            [JA1_min, JA1_max] = Min_Max(JA1, JA1_min, JA1_max);
                            [JA2_min, JA2_max] = Min_Max(JA2, JA2_min, JA2_max);
                            [JB_min, JB_max] = Min_Max(JB, JB_min, JB_max);
                            [JC_min, JC_max] = Min_Max(JC, JC_min, JC_max);
                        end
                    end
                    
                    % 处理种群计算结果
                    [best_fit_new, index] = max(obj_value);
                    
                    % 更新最优解
                    if best_fit_new > best_fit
                        best_fit = best_fit_new;
                        best_individual = pop(index, :);
                    end
                    
                    % 如果找到满意解或达到最大迭代次数，退出
                    if (i == param.iteration || abs(best_fit_new - best_fit) < 0.2) && best_fit >= -900
                        [position_series, yaw_series, ~] =...                          % 基于个体基因生成状态序列
                            Generate_Route(uav, best_individual);
                        detect_table = Detect_Cover_Grid...                           % 获取视场所覆盖的网格
                            (uav, position_series, yaw_series);
                        [JA1, JA2] = J_A(detect_table);                                % 计算概率和不确定性
                        JB = J_B(best_individual);                                    % 计算机动代价
                        JC = J_C(uav, position_series);                                % 计算目标函数值

                        % 计算决策趋势
                        if sum(best_individual) > 0
                            uav.decision_trend = 1;
                        elseif sum(best_individual) < 0
                            uav.decision_trend = -1;
                        else
                            uav.decision_trend = 0;
                        end
                        % 如果状态超出边界且未计算结果
                        if JA1_min == 1000 || JA2_min == 1000 || JC_min == 1000
                            JA1_max = JA1; JA1_min = JA1;
                            JA2_max = JA2; JA2_min = JA2;
                            JC_max = JC; JC_min = JC;
                        end

                        obj_data = [JA1,  JA1_min,    JA1_max,    w_JA1;...
                            JA2,  JA2_min,    JA2_max,    w_JA2;...
                            JB,   JB_min,     JB_max,     w_JB;...
                            JC,   JC_min,     JC_max,     w_JC];
                        break;
                    % 否则继续优化
                    elseif uav.search_jump <= 8
                        pop = Selection_Champion(pop, obj_value);
                        pop = Mutation(pop, param.mp);
                        pop = Crossover(pop, param.cp);
                    end
                end
                
                % 如果未找到解，减小搜索步长
                if best_fit <= 0
                    uav.search_jump = uav.search_jump - 2;
                end
        end
        
        % 如果搜索步长小于1，报错
        if uav.search_jump < 1
            error('GA Solve failed');
        end
    end
end