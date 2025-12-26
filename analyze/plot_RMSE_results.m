function plot_RMSE_results(BS_num_range, radius_range, angle_range, tdoa_range, ...
                          RMSE_BS, RMSE_radius, RMSE_angle, RMSE_tdoa)
    % 创建综合对比图
    figure('Position', [100, 100, 1200, 800]);
    
    subplot(2,2,1);
    plot(BS_num_range, RMSE_BS, 'b-o', 'LineWidth', 2, 'MarkerSize', 6);
    xlabel('基站数量');
    ylabel('RMSE (m)');
    title('基站数量对定位精度的影响');
    grid on;
    
    subplot(2,2,2);
    plot(radius_range, RMSE_radius, 'r-s', 'LineWidth', 2, 'MarkerSize', 6);
    xlabel('通信半径 (m)');
    ylabel('RMSE (m)');
    title('通信半径对定位精度的影响');
    grid on;
    
    subplot(2,2,3);
    plot(angle_range, RMSE_angle, 'g-^', 'LineWidth', 2, 'MarkerSize', 6);
    xlabel('测角误差 (度)');
    ylabel('RMSE (m)');
    title('测角误差对定位精度的影响');
    grid on;
    
    subplot(2,2,4);
    plot(tdoa_range, RMSE_tdoa, 'm-d', 'LineWidth', 2, 'MarkerSize', 6);
    xlabel('TDOA测量误差 (ns)');
    ylabel('RMSE (m)');
    title('TDOA误差对定位精度的影响');
    grid on;
    
    % 保存结果
    save('RMSE_analysis_results.mat', 'BS_num_range', 'radius_range', ...
         'angle_range', 'tdoa_range', 'RMSE_BS', 'RMSE_radius', ...
         'RMSE_angle', 'RMSE_tdoa');
end