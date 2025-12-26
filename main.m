
clear; clc; close all;
fprintf('仿真开始时间: %s\n', datetime("now"));
addpath("analyze\");addpath("core\");
%
% --- 0. 基本参数设置 ---


 monte_carlo_times = 1000;  % 蒙特卡洛实验次数

BS_num = 4:1:9;  %基站数类

com_radius = 500:500:3001; %通信间距

angle_std = 0.1:0.1:0.65; %测角误差 度

clockskew_std =  1:1:10.5;  %基站时钟同步偏差 ns

tdoa_std = 100:100:501;        %TDOA测量时间误差 ns

target = [50, 60];      % 目标点坐标

% --- 固定参数（其他变量取中间值） ---
fixed_params.pop_num = 60;
fixed_params.Max_iter = 20;
fixed_params.dim = 2;
fixed_params.clockskew_std = clockskew_std(5);

% %时钟偏差
% RMSE_skew = analyze_bias(clockskew_std, BS_num(4), com_radius(6), ...
%     angle_std(3), tdoa_std(1), fixed_params, monte_carlo_times);

% %适应度变换情况  绘制适应度时，目标只有一个
% fprintf('\n=== 适应度变换情况 ===\n');
% plot_fitness(target, BS_num(4), 'BS1,BS2', angle_std(3), tdoa_std(1), fixed_params);


%基站数量 RMSE
fprintf('\n=== 基站数量对定位精度的影响 ===\n');
RMSE_BS = analyze_BS_num_effect(BS_num, com_radius(6), ...
    angle_std(3), tdoa_std(1), ...
     fixed_params, monte_carlo_times);
% 
% %蜂窝基站间隔 RMSE
% fprintf('\n=== 通信半径对定位精度的影响 ===\n');
% RMSE_radius = analyze_radius_effect(com_radius, BS_num(4), ...
%     angle_std(3), tdoa_std(1), ...
%      fixed_params, monte_carlo_times);
% 
% %角度估计误差 RMSE
% fprintf('\n=== 测角误差对定位精度的影响 ===\n');
% RMSE_angle = analyze_angle_effect(angle_std, BS_num(4), ...
%     com_radius(6), tdoa_std(1), ...
%      fixed_params, monte_carlo_times);
% 
% % TDOA误差对RMSE的影响
% fprintf('\n=== TDOA测量误差对定位精度的影响 ===\n');
% RMSE_tdoa = analyze_tdoa_effect(tdoa_std, BS_num(4), ...
%     com_radius(6), angle_std(3), ...
%      fixed_params, monte_carlo_times);

rmpath("analyze\");rmpath("core\");