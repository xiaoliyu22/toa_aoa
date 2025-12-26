function [estimated_position,rough_error, error_final, fitness, R_val, gdop_val] = ...
         position_target(target_position, BS, anglestation, pop_num, ...
         Max_iter, dim, angle_std, clockskew_std, tdoa_std, types)

%构建定位场景 在这里调用各种优化算法进行定位

bs_center = mean(BS, 1);
R_val = norm(target_position - bs_center); 
% 粗定位
rough_position = roughposition(BS, target_position, anglestation, angle_std);
rough_error = norm(rough_position - target_position);
rmse_rough = rough_error;  % 单点情况下RMSE即为该点误差
k_factor_M = 0.5;
M_parameter = k_factor_M * rmse_rough;

% 精定位

h_fobj_joint_equation = @joint_positioning_equation;
lb = target_position - M_parameter;
ub = target_position + M_parameter;

switch types
    case 1
        [~, estimated_position, fitness] = IWOA(pop_num, Max_iter, lb, ub, dim, ...
            h_fobj_joint_equation, target_position, BS, clockskew_std, tdoa_std);
    case 2
        [~, estimated_position, fitness] = SSA(pop_num, Max_iter, lb, ub, dim, ...
            h_fobj_joint_equation, target_position, BS, clockskew_std, tdoa_std);
    case 3
        [~, estimated_position, fitness] = IPSO(pop_num, Max_iter, lb, ub, dim, ...
            h_fobj_joint_equation, target_position, BS, clockskew_std, tdoa_std);
    case 4
        [~, estimated_position, fitness] = IDOA(60, Max_iter, lb, ub, dim, ...
            h_fobj_joint_equation, target_position, BS, clockskew_std, tdoa_std);
end
% 计算误差和判断标准
error_final = norm(target_position - estimated_position);  
gdop_val = calculate_gdop_at_point(BS, target_position);

end

function target_rough = roughposition(BS_b, MS, anglestation, angle_std)
% 粗糙位置估计函数 - 支持二维和三维AOA定位
% 输入参数:
%   BS_b: 所有基站坐标矩阵 [x1,y1,z1; x2,y2,z2; ...]
%   MS: 移动站真实坐标（用于模拟测量，实际应用中不需要）
%   anglestation: 测角站标识
%   angle_std: 角度测量误差标准差（度）

% 验证并提取数字
[isValid, numbers] = validateBSString(anglestation);

if isValid
    % 如果验证通过，执行矩阵操作
    BS = BS_b(numbers, :);  % 等价于 BS = BS_b([2,3], :);
else
    disp('测角站输入格式错误！');
    return;
end

% 检测输入坐标的维度（二维或三维）
dimension = size(BS, 2); % 通过基站坐标的列数判断维度

% 计算方向向量
dir1_l = MS - BS(1,:); 
dir2_l = MS - BS(2,:);  

if dimension == 3
    % ========== 三维定位处理 ==========
    % 计算方位角和俯仰角
    azimuth1 = atan2(dir1_l(2), dir1_l(1));  % 站点1的方位角
    elevation1 = atan2(dir1_l(3), sqrt(dir1_l(1)^2 + dir1_l(2)^2));  % 站点1的俯仰角
    
    azimuth2 = atan2(dir2_l(2), dir2_l(1));  % 站点2的方位角
    elevation2 = atan2(dir2_l(3), sqrt(dir2_l(1)^2 + dir2_l(2)^2));  % 站点2的俯仰角
    
    % 转换为度数
    azimuth1_deg = rad2deg(azimuth1);
    elevation1_deg = rad2deg(elevation1);
    azimuth2_deg = rad2deg(azimuth2);
    elevation2_deg = rad2deg(elevation2);
    
    angle_error_std_deg = angle_std;
    
    % 生成随机高斯误差
    err_az1 = angle_error_std_deg * randn();
    err_el1 = angle_error_std_deg * randn();
    err_az2 = angle_error_std_deg * randn();
    err_el2 = angle_error_std_deg * randn();
    
    % 添加误差的角度值
    theta1 = elevation1_deg + err_el1; % 站1的俯仰角
    phi1 = azimuth1_deg + err_az1;     % 站1的方位角
    theta2 = elevation2_deg + err_el2; % 站2的俯仰角
    phi2 = azimuth2_deg + err_az2;     % 站2的方位角
    
    % 转换为弧度
    theta1 = deg2rad(theta1);
    phi1 = deg2rad(phi1);
    theta2 = deg2rad(theta2);
    phi2 = deg2rad(phi2);
    
    % 计算三维方向向量
    dir1 = [cos(theta1) * cos(phi1), cos(theta1) * sin(phi1), sin(theta1)];
    dir2 = [cos(theta2) * cos(phi2), cos(theta2) * sin(phi2), sin(theta2)];
    
else
    % ========== 二维定位处理 ==========
    % 只计算方位角（忽略Z轴）
    azimuth1 = atan2(dir1_l(2), dir1_l(1));  % 站点1的方位角
    azimuth2 = atan2(dir2_l(2), dir2_l(1));  % 站点2的方位角
    
    % 转换为度数
    azimuth1_deg = rad2deg(azimuth1);
    azimuth2_deg = rad2deg(azimuth2);
    
    angle_error_std_deg = angle_std;
    
    % 生成随机高斯误差（只针对方位角）
    err_az1 = angle_error_std_deg * randn();
    err_az2 = angle_error_std_deg * randn();
    
    % 添加误差的角度值
    phi1 = azimuth1_deg + err_az1;  % 站1的方位角
    phi2 = azimuth2_deg + err_az2;  % 站2的方位角
    
    % 转换为弧度
    phi1 = deg2rad(phi1);
    phi2 = deg2rad(phi2);
    
    % 计算二维方向向量
    dir1 = [cos(phi1), sin(phi1)];
    dir2 = [cos(phi2), sin(phi2)];
end

% 根据维度调整基站坐标（二维情况下只取前两列）
if dimension == 2
    BS_adj = BS(:, 1:2);
else
    BS_adj = BS;
end

% 计算直线方程并求解最短距离点
% 直线1: P1 = station1 + t1 * dir1
% 直线2: P2 = station2 + t2 * dir2

% 建立方程组: A * [t1; t2] = B
A = [dot(dir1, dir1), -dot(dir1, dir2);
     dot(dir1, dir2), -dot(dir2, dir2)];

B = [dot(BS_adj(2,:) - BS_adj(1,:), dir1);
     dot(BS_adj(2,:) - BS_adj(1,:), dir2)];

% 求解参数t
t = A \ B;

% 计算最短距离对应的点
P1 = BS_adj(1,:) + t(1) * dir1;
P2 = BS_adj(2,:) + t(2) * dir2;

% 取中点作为目标位置估计
target_rough = (P1 + P2) / 2;

% 如果是二维定位，确保输出也是二维坐标
if dimension == 2 && length(target_rough) > 2
    target_rough = target_rough(1:2);
end

end

function [isValid, numbers] = validateBSString(inputValue)
% 验证输入字符串格式是否为'BS数字,BS数字'
% 输入: inputStr - 输入的字符串，如'BS2,BS3'
% 输出: isValid - 是否合法（true/false）
%       numbers - 提取的数字数组，如[2,3]

% 初始化输出
isValid = false;
numbers = [];
if iscell(inputValue)
    % 如果有多行，我们只取第一行（第一个元胞）
    if ~isempty(inputValue)
        inputStr = inputValue{1};
    else
        inputStr = '';
    end
else
    inputStr = inputValue;
end
% 基本检查：输入是否为空
if isempty(inputStr)
    fprintf('错误：输入字符串为空\n');
    return;
end

% 检查是否包含非法字符（只允许字母、数字、逗号）
if ~isempty(regexp(inputStr, '[^a-zA-Z0-9,]', 'once'))
    fprintf('错误：输入包含非法字符\n');
    return;
end

% 按逗号分割字符串
parts = strsplit(inputStr, ',');

    % 检查分割后的部分数量
    if length(parts) ~= 2
        fprintf('错误：必须恰好有两个部分，用逗号分隔。当前有%d个部分\n', length(parts));
        return;
    end

    % 初始化数字数组
    numbers = zeros(1, 2);

    % 检查每个部分
    for i = 1:2
        part = strtrim(parts{i}); % 去除前后空格

        % 检查是否以'BS'开头
        if length(part) < 3 || ~strcmp(part(1:2), 'BS')
            fprintf('错误：第%d部分"%s"不是以BS开头\n', i, part);
            return;
        end

        % 提取数字部分
        numStr = part(3:end);

        % 检查数字部分是否为空
        if isempty(numStr)
            fprintf('错误：第%d部分"%s"没有数字\n', i, part);
            return;
        end

        % 检查数字部分是否全是数字
        if ~all(isstrprop(numStr, 'digit'))
            fprintf('错误：第%d部分"%s"的数字部分包含非数字字符\n', i, part);
            return;
        end

        % 转换为数字
        num = str2double(numStr);

        % 检查转换是否成功
        if isnan(num)
            fprintf('错误：第%d部分"%s"无法转换为数字\n', i, part);
            return;
        end

        % 检查数字是否为正整数
        if num <= 0 || floor(num) ~= num
            fprintf('错误：第%d部分的数字必须是正整数\n', i);
            return;
        end

        numbers(i) = num;
    end

    % 如果所有检查都通过，则标记为合法
    isValid = true;
end
