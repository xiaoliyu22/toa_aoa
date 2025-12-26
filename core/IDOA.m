function [Leader_score, Leader_pos, Convergence_curve] = IDOA(SearchAgents_no, Max_iter, lb, ub, dim, fobj, MS, BS, clockskew_std, tdoa_std)
% 改进的多目标蒲公英优化算法(IDOA)用于TDOA/AOA混合定位
% 输入参数：
%   SearchAgents_no: 种群数量
%   Max_iter: 最大迭代次数
%   lb, ub: 定位坐标的上下界
%   dim: 定位维度(2D或3D)
%   fobj: 目标函数(适应度函数)
%   MS: 目标位置矩阵
%   BS: 基站位置矩阵
%   clockskew_std: 时钟同步误差标准差
%   tdoa_std: TDOA测量误差标准差
% 输出参数：
%   Leader_score: 最优适应度值
%   Leader_pos: 优化的定位估计结果
%   Convergence_curve: 适应度随迭代变化曲线

% 初始化领导者
Leader_pos = zeros(1, dim);
Leader_score = inf;

% 初始化蒲公英种群
Positions = initialization(SearchAgents_no, dim, ub, lb);

% 收敛曲线
Convergence_curve = zeros(1, Max_iter);
t = 0; % 循环计数器

% 初始化个体最佳位置和得分
gscore = inf * ones(SearchAgents_no, 1);
gBest = Positions;

% IDOA算法参数（根据论文设置）
m_max = SearchAgents_no;     % 最大种群规模
m_min = ceil(SearchAgents_no * 0.3);  % 最小种群规模
U = norm(ub - lb) * 0.5;     % 最大播种半径
L = 1e-6;                    % 最小播种半径
r = 0.8;                     % 减少因子
e = 1.2;                     % 增加因子
eta = 0.5;                   % 权重初始值

% 存储上一代信息
f_mean_prev = 0;
R_core_prev = U;
R_aux_prev = U;
m_current = SearchAgents_no; % 当前种群规模

% 计算初始适应度
fitness_values = zeros(SearchAgents_no, 1);
for i = 1:SearchAgents_no
    fitness_values(i) = fobj(BS, MS, Positions(i, :), clockskew_std, tdoa_std);
    
    % 更新个体最佳
    gscore(i) = fitness_values(i);
    gBest(i, :) = Positions(i, :);
    
    % 更新全局最佳
    if fitness_values(i) < Leader_score
        Leader_score = fitness_values(i);
        Leader_pos = Positions(i, :);
    end
end

% 主循环
while t < Max_iter
    t = t + 1;
    
    % 1. 快速非支配排序（基于适应度值排序）
    [~, sorted_idx] = sort(fitness_values);
    
    % 2. 动态调整种群规模
    f_max = max(fitness_values);
    f_min = min(fitness_values);
    f_mean = mean(fitness_values);
    
    if t > 1
        if f_mean > f_mean_prev
            % 适应度变差，增加种群规模
            m_current = min(m_max, ceil(m_current * 1.1));
        else
            % 适应度改善，减少种群规模
            m_current = max(m_min, floor(m_current * 0.9));
        end
    end
    
    f_mean_prev = f_mean;
    
    % 3. 选择核心蒲公英和辅助蒲公英
    n_core = ceil(m_current * 0.5);  % 50%为核心蒲公英
    n_aux = m_current - n_core;     % 其余为辅助蒲公英
    
    core_idx = sorted_idx(1:n_core);
    aux_idx = sorted_idx(end-n_aux+1:end);
    
    core_positions = Positions(core_idx, :);
    aux_positions = Positions(aux_idx, :);
    
    % 4. 更新播种半径
    if t == 1
        R_core = U;
        R_aux = U;
    else
        % 核心蒲公英播种半径更新
        delta = (f_mean + 1e-6) / (f_mean_prev + 1e-6);
        if delta >= 1
            R_core = R_core_prev * r;
        else
            R_core = R_core_prev * e;
        end
        
        % 辅助蒲公英播种半径更新
        if ~isempty(core_positions)
            % 计算核心蒲公英的分布范围
            pos_range = max(core_positions) - min(core_positions);
            search_range = norm(ub - lb);
            R_aux = eta * R_aux_prev + 0.1 * search_range * (1 - t/Max_iter);
        else
            R_aux = R_aux_prev;
        end
        
        % 边界约束
        R_core = max(L, min(U, R_core));
        R_aux = max(L, min(U, R_aux));
    end
    
    R_core_prev = R_core;
    R_aux_prev = R_aux;
    
    % 5. 播种操作
    new_population = [];
    
    % 核心蒲公英播种（精英策略）
    for i = 1:size(core_positions, 1)
        current_pos = core_positions(i, :);
        
        % 正常播种
        for j = 1:3  % 每个核心蒲公英生成3个子代
            child = current_pos;
            for d = 1:dim
                child(d) = child(d) + R_core * (2*rand-1) * (ub(d)-lb(d));
                child(d) = max(lb(d), min(ub(d), child(d)));
            end
            new_population = [new_population; child];
        end
        
        % 变异播种
        mutant = current_pos;
        for d = 1:dim
            mutant(d) = mutant(d) + 0.1 * (ub(d)-lb(d)) * randn;
            mutant(d) = max(lb(d), min(ub(d), mutant(d)));
        end
        new_population = [new_population; mutant];
    end
    
    % 辅助蒲公英播种
    for i = 1:size(aux_positions, 1)
        current_pos = aux_positions(i, :);
        
        for j = 1:2  % 每个辅助蒲公英生成2个子代
            child = current_pos;
            for d = 1:dim
                child(d) = child(d) + R_aux * (2*rand-1) * (ub(d)-lb(d));
                child(d) = max(lb(d), min(ub(d), child(d)));
            end
            new_population = [new_population; child];
        end
    end
    
    % 6. 选择新一代种群
    n_new = size(new_population, 1);
    if n_new >= m_current
        % 如果新生个体多于目标数量，选择适应度最好的m_current个
        fitness_new = zeros(n_new, 1);
        for i = 1:n_new
            fitness_new(i) = fobj(BS, MS, new_population(i, :), clockskew_std, tdoa_std);
        end
        [~, idx] = sort(fitness_new);
        Positions = new_population(idx(1:m_current), :);
        fitness_values = fitness_new(idx(1:m_current));
    else
        % 如果新生个体不足，补充随机个体
        n_missing = m_current - n_new;
        random_individuals = initialization(n_missing, dim, ub, lb);
        Positions = [new_population; random_individuals];
        
        % 重新计算适应度
        for i = 1:m_current
            if i <= n_new
                fitness_values(i) = fobj(BS, MS, new_population(i, :), clockskew_std, tdoa_std);
            else
                fitness_values(i) = fobj(BS, MS, random_individuals(i-n_new, :), clockskew_std, tdoa_std);
            end
        end
    end
    
    % 7. 更新个体最佳和全局最佳
    for i = 1:m_current
        if fitness_values(i) < gscore(i)
            gscore(i) = fitness_values(i);
            gBest(i, :) = Positions(i, :);
        end
        
        if fitness_values(i) < Leader_score
            Leader_score = fitness_values(i);
            Leader_pos = Positions(i, :);
        end
    end
    
    % 8. 每10代执行一次TOPSIS排序（改进的选择策略）
    if mod(t, 10) == 0
        % 从当前种群中选择前20%的个体进行TOPSIS排序
        n_select = ceil(m_current * 0.2);
        [~, top_idx] = sort(fitness_values);
        top_positions = Positions(top_idx(1:n_select), :);
        top_fitness = fitness_values(top_idx(1:n_select));
        
        % 执行简化的TOPSIS排序
        [best_pos, best_score] = simple_topsis(top_positions, top_fitness, lb, ub);
        
        % 用TOPSIS选出的最优解替换当前最优解
        if best_score < Leader_score
            Leader_pos = best_pos;
            Leader_score = best_score;
        end
    end
    
    % 9. 更新权重因子
    eta = 0.5 * (1 - t/Max_iter) + 0.1;
    
    % 记录收敛曲线
    Convergence_curve(t) = Leader_score;
    
    % % 显示进度
    % if mod(t, 50) == 0 || t == 1
    %     fprintf('Iteration %d, Best Fitness: %.6f, Population Size: %d\n', ...
    %         t, Leader_score, m_current);
    % end
end

% fprintf('IDOA Optimization completed!\n');
% fprintf('Best position: [%s]\n', sprintf('%.4f ', Leader_pos));
% fprintf('Best fitness: %.6f\n', Leader_score);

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

% 简化的TOPSIS排序函数
function [best_pos, best_score] = simple_topsis(positions, fitness, lb, ub)
    n = size(positions, 1);
    dim = size(positions, 2);
    
    if n == 1
        best_pos = positions(1, :);
        best_score = fitness(1);
        return;
    end
    
    % 归一化决策矩阵
    norm_pos = zeros(n, dim);
    for d = 1:dim
        col = positions(:, d);
        col_min = min(col);
        col_max = max(col);
        if col_max - col_min > 0
            norm_pos(:, d) = (col - col_min) / (col_max - col_min);
        else
            norm_pos(:, d) = 0.5;
        end
    end
    
    % 归一化适应度
    norm_fitness = (fitness - min(fitness)) / (max(fitness) - min(fitness) + 1e-10);
    
    % 计算正负理想解
    positive_ideal = zeros(1, dim);
    negative_ideal = zeros(1, dim);
    
    for d = 1:dim
        % 对于位置坐标，理想解是使得适应度最小的值
        [~, min_idx] = min(abs(positions(:, d) - positions(find(norm_fitness == min(norm_fitness), 1), d)));
        positive_ideal(d) = positions(min_idx, d);
        
        [~, max_idx] = max(abs(positions(:, d) - positions(find(norm_fitness == min(norm_fitness), 1), d)));
        negative_ideal(d) = positions(max_idx, d);
    end
    
    % 计算到正负理想解的距离
    dist_positive = zeros(n, 1);
    dist_negative = zeros(n, 1);
    
    for i = 1:n
        dist_positive(i) = sqrt(sum((positions(i, :) - positive_ideal).^2));
        dist_negative(i) = sqrt(sum((positions(i, :) - negative_ideal).^2));
    end
    
    % 计算相对接近度
    relative_closeness = dist_negative ./ (dist_positive + dist_negative + 1e-10);
    
    % 选择最优解
    [best_score, best_idx] = max(relative_closeness);
    best_pos = positions(best_idx, :);
end