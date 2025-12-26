% 麻雀搜索算法
function [Leader_score,Leader_pos,Convergence_curve]=SSA(SearchAgents_no,Max_iter,lb,ub,dim,fobj, MS,BS ,clockskew_std, tdoa_std)

% 初始化麻雀搜索算法参数
PD = 0.7;      % 发现者比例
SD = 0.2;      % 警戒者比例
ST = 0.6;      % 安全阈值
R2 = 0.6;      % 预警值

% 计算各类麻雀的数量
n_p = round(SearchAgents_no * PD);  % 发现者数量
n_s = round(SearchAgents_no * SD);  % 警戒者数量
n_f = SearchAgents_no - n_p - n_s;  % 追随者数量

% 初始化领导者的位置向量和得分
Leader_pos = zeros(1,dim);
Leader_score = inf;

% 初始化搜索代理的位置
Positions = initialization(SearchAgents_no,dim,ub,lb);
fitness = zeros(1,SearchAgents_no);
Convergence_curve = zeros(1,Max_iter);

% 初始化每只麻雀的适应度
for i=1:SearchAgents_no
    % 返回超出搜索空间边界的搜索代理
    for j=1:dim
        Flag4ub = Positions(i,j) > ub(j);
        Flag4lb = Positions(i,j) < lb(j);
        Positions(i,j) = (Positions(i,j).*(~(Flag4ub+Flag4lb))) + ub(j).*Flag4ub + lb(j).*Flag4lb;
    end
    fitness(i) = fobj(BS,MS,Positions(i,:), clockskew_std, tdoa_std);
    
    % 更新领导者
    if fitness(i) < Leader_score
        Leader_score = fitness(i);
        Leader_pos = Positions(i,:);
    end
end

% 主循环
for t=1:Max_iter
    % 对麻雀的适应度进行排序
    [~, sorted_index] = sort(fitness);
    
    % 发现者位置更新
    for i=1:n_p
        r1 = rand();
        if r1 < ST
            % 安全状态，进行局部搜索
            for j=1:dim
                Positions(sorted_index(i),j) = Positions(sorted_index(i),j) * exp(-i / (rand() * Max_iter));
            end
        else
            % 危险状态，飞向安全区域
            for j=1:dim
                Positions(sorted_index(i),j) = Positions(sorted_index(i),j) + randn() * 0.5;
            end
        end
    end
    
    % 追随者位置更新
    for i=(n_p+1):(n_p+n_f)
        if i > n_p/2
            % 较差适应度的追随者
            for j=1:dim
                Positions(sorted_index(i),j) = randn() * exp((Positions(sorted_index(end),j) - Positions(sorted_index(i),j)) / i^2);
            end
        else
            % 较好适应度的追随者
            best_index = sorted_index(1);
            for j=1:dim
                Positions(sorted_index(i),j) = Positions(best_index,j) + abs(Positions(sorted_index(i),j) - Positions(best_index,j)) * (rand() - 0.5) * 2;
            end
        end
    end
    
    % 警戒者位置更新
    for i=(n_p+n_f+1):SearchAgents_no
        r2 = rand();
        if r2 < R2
            % 向最优位置移动
            best_index = sorted_index(1);
            for j=1:dim
                Positions(sorted_index(i),j) = Leader_pos(j) + randn() * abs(Positions(sorted_index(i),j) - Leader_pos(j));
            end
        else
            % 向当前位置移动
            for j=1:dim
                Positions(sorted_index(i),j) = Positions(sorted_index(i),j) + (2*rand()-1) * (abs(Positions(sorted_index(i),j) - Positions(sorted_index(1),j))) / (fitness(sorted_index(i)) - fitness(sorted_index(1)) + realmin);
            end
        end
    end
    
    % 边界处理并计算新适应度
    for i=1:SearchAgents_no
        % 边界检查
        for j=1:dim
            Flag4ub = Positions(i,j) > ub(j);
            Flag4lb = Positions(i,j) < lb(j);
            Positions(i,j) = (Positions(i,j).*(~(Flag4ub+Flag4lb))) + ub(j).*Flag4ub + lb(j).*Flag4lb;
        end
        
        % 计算新适应度
        new_fitness = fobj(BS,MS,Positions(i,:), clockskew_std, tdoa_std);
        
        % 贪婪选择
        if new_fitness < fitness(i)
            fitness(i) = new_fitness;
            
            % 更新领导者
            if new_fitness < Leader_score
                Leader_score = new_fitness;
                Leader_pos = Positions(i,:);
            end
        end
    end
    
    Convergence_curve(t) = Leader_score;
    
    % 显示迭代信息
    if mod(t, 50) == 0
        fprintf('迭代次数: %d, 最优适应度: %.6f\n', t, Leader_score);
    end
end
end

function Positions=initialization(SearchAgents_no,dim,ub,lb)
    Positions=zeros(SearchAgents_no,dim);
    for i=1:dim
        ub_i=ub(i);
        lb_i=lb(i);
        Positions(:,i)=rand(SearchAgents_no,1).*(ub_i-lb_i)+lb_i;
    end
end