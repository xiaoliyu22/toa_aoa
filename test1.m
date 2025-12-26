
close all;
clc;
addpath("analyze\");
addpath("core\");


% %% 测试参数设置
% % 基本参数
% SearchAgents_no = 30;    % 种群数量
% Max_iter = 40;          % 最大迭代次数
% dim = 3;                % 问题维度
% 
% % 搜索空间边界
% lb = -100 * ones(1, dim);  % 下界
% ub = 100 * ones(1, dim);   % 上界
% 
% % 目标函数参数（根据原函数需要）
% MS = [-10,20,0];          % 可根据实际需要设置
% BS = generate_BS(7,20,3);          % 可根据实际需要设置
% clockskew_std = 1;  % 时钟偏差标准差
% tdoa_std = 1;      % TDOA测量标准差
% 
% h_fobj_joint_equation = @joint_positioning_equation;
% 
% fprintf('\n开始运行麻雀搜索算法...\n');
% tic;
% 
% [best_score, best_pos, convergence_curve] = SSA(SearchAgents_no, Max_iter, ...
%     lb, ub, dim, h_fobj_joint_equation, MS, BS, clockskew_std, tdoa_std);
% 
% run_time = toc;
% 
% %% 结果显示
% fprintf('\n========== 优化结果 ==========\n');
% fprintf('运行时间: %.4f 秒\n', run_time);
% fprintf('最优适应度值: %.6e\n', best_score);
% fprintf('最优解位置:\n');
% for i = 1:dim % 只显示前5维
%     fprintf('  x%d = %.6f\n', i, best_pos(i));
% end


% 设置参数
pop_num = 60;
Max_iter = 100;
anglestation='BS1,BS2';
% 搜索空间边界
dim = 2;
lb = -100 * ones(1, dim);  % 下界
ub = 100 * ones(1, dim);   % 上界
% 目标函数参数（根据原函数需要）
MS = [10,20];          % 可根据实际需要设置
BS = generate_BS(7,20,2);          % 可根据实际需要设置
clockskew_std = 1;  % 时钟偏差标准差
tdoa_std = 1;      % TDOA测量标准差
angle_std = 1;
h_fobj_joint_equation = @joint_positioning_equation;
% 
% % 执行IPSO算法
% [Leader_score, Leader_pos, Convergence_curve] = IPSO(...
%     SearchAgents_no, Max_iter, lb, ub, dim, h_fobj_joint_equation, ...
%     MS, BS, clockskew_std, tdoa_std);

% 执行IDOA算法
[estimated_position,rough_error, error_final, fitness, R_val, gdop_val] = ...
         position_target(MS, BS, anglestation, pop_num, ...
         Max_iter, dim, angle_std, clockskew_std, tdoa_std, 4);