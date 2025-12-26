function [est_positions, rough_errors, errors, fitness,  Rs, gdop_vals] = ...
    position_multarget(targets, BS_b, BS_selection, pop_size, max_iter, varargin)
% 多目标定位函数
% 输入:
%   targets - N×3矩阵，每行是一个目标点的坐标[x, y, z]
%   BS_b - 基站坐标矩阵
%   BS_selection - 基站选择策略
%   pop_size - IWOA种群大小
%   max_iter - IWOA最大迭代次数
%   varargin - 其他参数
% 输出:
%   est_positions - N×3矩阵，估计的目标位置
%   rough_errors - N×1向量，粗定位误差
%   errors - N×1向量，精定位误差
%   meets002 - N×1逻辑向量，是否满足0.02R条件
%   Rs - N×1向量，各目标点的R值
%   gdop_vals - N×1向量，各目标点的GDOP值

    % 获取目标数量
    num_targets = size(targets, 1);
    dimension = size(BS_b, 2);
    % 初始化输出变量
    est_positions = zeros(num_targets, dimension);
    rough_errors = zeros(num_targets, 1);
    errors = zeros(num_targets, 1);
    Rs = zeros(num_targets, 1);
    gdop_vals = zeros(num_targets, 1);
    
    % % 显示开始信息
    % fprintf('开始处理 %d 个目标点的定位...\n', num_targets);
    % fprintf('============================================\n');
    
    % 对每个目标点进行定位
    for i = 1:num_targets
        target = targets(i, :);
        
        % 调用单目标定位函数
        [est_pos, rough_error, error, fitness, R, gdop_val] = ...
            position_target(target, BS_b, BS_selection, pop_size, max_iter, varargin{:});
        
        % 存储结果
        est_positions(i, :) = est_pos;
        rough_errors(i) = rough_error;
        errors(i) = error;
        Rs(i) = R;
        gdop_vals(i) = gdop_val;
        
        % % 显示单个目标点的定位结果
        % fprintf('目标点 %d/%d: ', i, num_targets);
        % fprintf('真实位置[%.1f,%.1f] -> ', target(1), target(2));
        % fprintf('估计位置[%.2f,%.2f] | ', est_pos(1), est_pos(2));
        % fprintf('粗误差:%.2fm, 精误差:%.2fm | ', rough_error, error);
        % fprintf('R:%.2fm, 满足0.02R:%d, GDOP:%.2f\n', R, gdop_val);
    end
    
    % % 显示统计信息
    % fprintf('============================================\n');
    % fprintf('定位完成统计:\n');
    % fprintf('目标点总数: %d\n', num_targets);
    % fprintf('平均粗定位误差: %.2fm\n', mean(rough_errors));
    % fprintf('平均精定位误差: %.2fm\n', mean(errors));
    % fprintf('满足0.02R条件的目标点: %d/%d\n', sum(meets002), num_targets);
    % fprintf('平均R值: %.2fm\n', mean(Rs));
    % fprintf('平均GDOP值: %.2f\n', mean(gdop_vals));
    
    % % 显示详细结果表格
    % fprintf('\n详细结果:\n');
    % fprintf('目标点\t X(m)\t Y(m)\t 粗误差(m)\t 精误差(m)\t R(m)\t GDOP\n');
    % fprintf('----------------------------------------------------------------------------\n');
    % for i = 1:num_targets
    %     fprintf('%d\t\t', i);
    %     fprintf('%.2f\t', est_positions(i, 1));
    %     fprintf('%.2f\t', est_positions(i, 2));
    %     fprintf('%.2f\t\t', rough_errors(i));
    %     fprintf('%.2f\t', errors(i));
    %     fprintf('%.2f\t\t', Rs(i));
    %     fprintf('%.2f\n', gdop_vals(i));
    % end
    % 
    % fprintf('定位该目标点的误差%.2f(m)\n', errors(i));
end