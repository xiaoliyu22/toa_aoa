
function [estimated_position, error_final] = ...
    chan_position_2d(target, BS, clockskew_std, tdoa_std)
% 使用经典Chan算法进行2D TDOA定位
% 输入参数:
%   target: 目标真实位置 [x, y] (2D)
%   BS_num: 基站数量
%   radius: 基站分布半径
%   clockskew_std: 基站时钟偏差标准差(ns)
%   tdoa_std: TDOA测量时间误差标准差(ns)
% 输出参数:
%   estimated_position: 估计的目标位置 [x, y]
%   error_final: 最终定位误差

% 参数设置
c = 299792458; % 光速 (m/s)
BS_num = size(BS,1);
% 计算真实距离（2D）
true_ranges = zeros(BS_num, 1);
for i = 1:BS_num
    true_ranges(i) = norm(target - BS(i, :));
end

% 生成TDOA测量值（带噪声）
tdoa_measurements = generate_tdoa_measurements_2d(true_ranges, clockskew_std, tdoa_std, c);

% 使用Chan算法进行2D定位

estimated_position = chan_algorithm_2d(BS, tdoa_measurements, c);

% 计算定位误差
error_final = norm(target - estimated_position);

% % 显示结果
% fprintf('==================================================\n');
% fprintf('2D Chan TDOA定位算法结果:\n');
% fprintf('真实位置: [%.2f, %.2f]\n', target(1), target(2));
% fprintf('估计位置: [%.2f, %.2f]\n', estimated_position(1), estimated_position(2));
% fprintf('chand定位该目标点的误差%.2f(m)\n', error_final);
% fprintf('==================================================\n');

end

function estimated_position = chan_algorithm_2d(BS, tdoa_measurements, c)
% 精简版2D Chan算法实现
    
    num_BS = size(BS, 1);
    
    % 将TDOA转换为距离差
    r_i1 = tdoa_measurements * c;  % r_i1 = r_i - r_1
    
    % 计算K值（各基站到原点的距离平方）
    K = zeros(num_BS, 1);
    for i = 1:num_BS
        K(i) = BS(i,1)^2 + BS(i,2)^2;
    end
    
    % 构建Ga矩阵（2D版本）
    Ga = zeros(num_BS-1, 3);
    for i = 1:num_BS-1
        Ga(i, 1) = BS(i+1, 1) - BS(1, 1);  % x_{i+1} - x_1
        Ga(i, 2) = BS(i+1, 2) - BS(1, 2);  % y_{i+1} - y_1
        Ga(i, 3) = r_i1(i);                % r_{i1}
    end
    
    % 构建h向量
    h = zeros(num_BS-1, 1);
    for i = 1:num_BS-1
        h(i) = 0.5 * (r_i1(i)^2 + K(1) - K(i+1));
    end
    
    % 使用标准最小二乘估计（去掉复杂的加权矩阵）
    theta = Ga \ h;
    
    % 提取估计位置
    estimated_position = -theta(1:2)';
    
    
    % 基本的结果检查
    if any(isnan(estimated_position)) || any(isinf(estimated_position))
        estimated_position = bs_center;  % 退回基站中心
    end
end
function tdoa_measurements = generate_tdoa_measurements_2d(true_ranges, clockskew_std, tdoa_std, c)
% 生成带噪声的2D TDOA测量值
    
    num_BS = length(true_ranges);
    
    % 生成时钟偏差（）
    clock_biases = clockskew_std * randn(num_BS, 1) * 1e-9;
    
    % 生成TDOA测量噪声（ns转换为秒）
    tdoa_noise = tdoa_std * 1e-9 * randn(num_BS-1, 1);
    
    % 计算真实TDOA（以第一个基站为参考）
    true_tdoa = (true_ranges(2:end) - true_ranges(1)) / c;
    
    % 添加时钟偏差影响
    clock_diff = clock_biases(2:end) - clock_biases(1);
    tdoa_with_clock_bias = true_tdoa + clock_diff .* true_tdoa;
    
    % 添加测量噪声
    tdoa_measurements = tdoa_with_clock_bias + tdoa_noise;
end


% % 测试函数
% function test_chan_2d()
% % 测试2D Chan算法
% 
%     % 测试参数
%     target = [100, -150];        % 目标位置 [x, y]
%     BS_num = 5;                % 基站数量
%     radius = 300;              % 基站分布半径
%     clockskew_std = 0.1;       % 时钟偏差标准差 (ppm)
%     tdoa_std = 1;             % TDOA测量标准差 (ns)
% 
%     % 运行定位算法
%     [estimated_pos, error] = chan_position_2d(target, BS_num, radius, clockskew_std, tdoa_std);
% 
%     % 可视化结果
%     figure;
%     hold on;
% 
%     % 绘制基站
%     BS = generate_BS(BS_num, radius, 2);
%     plot(BS(:,1), BS(:,2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
%     text(BS(:,1), BS(:,2), cellstr(num2str((1:BS_num)')), 'VerticalAlignment', 'bottom');
% 
%     % 绘制真实目标位置
%     plot(target(1), target(2), 'g*', 'MarkerSize', 12, 'LineWidth', 2);
% 
%     % 绘制估计目标位置
%     plot(estimated_pos(1), estimated_pos(2), 'b*', 'MarkerSize', 12, 'LineWidth', 2);
% 
%     % 绘制误差线
%     plot([target(1), estimated_pos(1)], [target(2), estimated_pos(2)], 'k--', 'LineWidth', 1);
% 
%     % 设置图形属性
%     grid on;
%     axis equal;
%     legend('基站', '真实位置', '估计位置', '误差', 'Location', 'best');
%     title(sprintf('2D Chan TDOA定位 (误差: %.2f m)', error));
%     xlabel('X坐标 (m)');
%     ylabel('Y坐标 (m)');
% 
%     hold off;
% end