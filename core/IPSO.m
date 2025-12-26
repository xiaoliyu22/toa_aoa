% 改进的粒子群优化算法(基于APSO-F原理)
function [Leader_score, Leader_pos, Convergence_curve] = IPSO(SearchAgents_no, Max_iter, lb, ub, dim, fobj, MS, BS, clockskew_std, tdoa_std)

    % 初始化参数
    Leader_pos = zeros(1, dim);
    Leader_score = inf;
    
    % APSO-F参数设置
    w_max = 0.9;    % 最大惯性权重
    w_min = 0.4;    % 最小惯性权重
    f1 = 0.01;      % 第一阶段适应度阈值
    f2 = 0.001;     % 第二阶段适应度阈值
    k_c = 1;        % k_l增量
    threshold = 0.0001; %收敛阈值

    % 初始化粒子位置和速度
    Positions = initialization(SearchAgents_no, dim, ub, lb);
    Velocities = zeros(SearchAgents_no, dim);
    
    % 初始化个体最优和全局最优
    pbest_pos = Positions;
    pbest_score = inf * ones(SearchAgents_no, 1);
    gbest_pos = Leader_pos;
    gbest_score = Leader_score;
    
    Convergence_curve = zeros(1, Max_iter);
    
    % 主循环
    for t = 1:Max_iter
        for i = 1:SearchAgents_no
            % 边界处理
            for j = 1:dim
                Flag4ub = Positions(i, j) > ub(j);
                Flag4lb = Positions(i, j) < lb(j);
                Positions(i, j) = (Positions(i, j) .* (~(Flag4ub + Flag4lb))) + ub(j) .* Flag4ub + lb(j) .* Flag4lb;
            end
            
            % 计算适应度值
            fitness = fobj(BS, MS, Positions(i, :), clockskew_std, tdoa_std);
            
            % 更新个体最优
            if fitness < pbest_score(i)
                pbest_pos(i, :) = Positions(i, :);
                pbest_score(i) = fitness;
            end
            
            % 更新全局最优
            if fitness < gbest_score
                gbest_pos = Positions(i, :);
                gbest_score = fitness;
                Leader_pos = gbest_pos;
                Leader_score = gbest_score;
            end
        end
        
        % APSO-F自适应参数调整
        for i = 1:SearchAgents_no
            % 计算比例系数k_l
            if gbest_score > f1
                k_l = (t / Max_iter) * (pbest_score(i) / gbest_score);
            elseif gbest_score > f2
                k_l = (t / Max_iter) * (pbest_score(i) / gbest_score) + k_c;
            else
                % 保持上一阶段的值
                if exist('k_l_prev', 'var')
                    k_l = k_l_prev(i);
                else
                    k_l = t / Max_iter;
                end
            end
            k_l_prev(i) = k_l; % 保存当前k_l值
            
            % 计算自适应参数
            w_i = w_max - (w_max - w_min) * k_l;
            t_l = pi * k_l;
            c1_i = 1.3 + 1.2 * cos(t_l);
            c2_i = 2.0 - 1.2 * cos(t_l);
            
            % 更新粒子速度和位置
            for j = 1:dim
                r1 = rand();
                r2 = rand();
                
                % 速度更新
                Velocities(i, j) = w_i * Velocities(i, j) + ...
                                  c1_i * r1 * (pbest_pos(i, j) - Positions(i, j)) + ...
                                  c2_i * r2 * (gbest_pos(j) - Positions(i, j));
                
                % 位置更新
                Positions(i, j) = Positions(i, j) + Velocities(i, j);
            end
        end
        
        % 记录收敛曲线
        Convergence_curve(t) = gbest_score;
        
        % 提前终止条件
        if gbest_score < threshold
            break;
        end
    end
end

% 初始化函数
function Positions = initialization(SearchAgents_no, dim, ub, lb)
    Positions = zeros(SearchAgents_no, dim);
    for i = 1:dim
        ub_i = ub(i);
        lb_i = lb(i);
        Positions(:, i) = rand(SearchAgents_no, 1) .* (ub_i - lb_i) + lb_i;
    end
end

