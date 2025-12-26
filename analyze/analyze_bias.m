function RMSE_results = analyze_bias(clockskew_std_range, fixed_BS_num, ...
                                          fixed_radius, fixed_angle_std, ...
                                          fixed_tdoa_std, fixed_params, ...
                                          monte_carlo_times)

    curnum =2;
    RMSE_results = zeros(length(clockskew_std_range), curnum);
    target = zeros(1,2);

    % 生成固定的基站布局
    BS = generate_BS(fixed_BS_num, fixed_radius, 2);

    for i = 1:length(clockskew_std_range)
        current_clockskew = clockskew_std_range(i);
        
        % 蒙特卡洛实验统计
        errors_all = zeros(monte_carlo_times, curnum);
        
        for mc = 1:monte_carlo_times
            target(1,1) = (2*fixed_radius*rand()-fixed_radius);
            target(1,2)=(2*fixed_radius*rand()-fixed_radius);

            [~, ~, errors1, ~, ~, ~] = position_multarget(...
                target, BS, 'BS1,BS2', fixed_params.pop_num, ...
                fixed_params.Max_iter, fixed_params.dim, fixed_angle_std, ...
                current_clockskew, fixed_tdoa_std, 1);
            % 检查定位结果合理性
            if errors1 >= 0 && errors1 < 1000
                errors_all(mc,1) = errors1;
            else
                errors_all(mc,1) = NaN;
            end

            [~, ~, errors2, ~, ~, ~]= position_bias(...
                target, BS, 'BS1,BS2', fixed_params.pop_num, ...
                fixed_params.Max_iter, fixed_params.dim, fixed_angle_std, ...
                current_clockskew, fixed_tdoa_std);
            % 检查定位结果合理性
            if errors2 >= 0 && errors2 < 1000
                errors_all(mc,2) = errors2;
            else
                errors_all(mc,2) = NaN;
            end
           
        end
        
        % 计算RMSE（排除NaN值）
        for j = 1:curnum
            valid_errors = errors_all(:, j);
            valid_errors = valid_errors(~isnan(valid_errors));

            if ~isempty(valid_errors)
                RMSE_results(i, j) = sqrt(mean(valid_errors.^2));
            else
                RMSE_results(i, j) = NaN;
            end
        end
    end

    figure;    hold on;
    h1 = plot(clockskew_std_range, RMSE_results(:,1), 'r*:', 'LineWidth', 2);
    h2 = plot(clockskew_std_range, RMSE_results(:,2), 'bo:', 'LineWidth', 2);
    xlabel('Standard deviation of clock skew(us)');
    ylabel('RMSE(m)');
    legend([h1,h2], {'IWOA with clock bias eliminated','IWOA without clock bias eliminated '}, ...
        'Location', 'northeast', 'FontSize', 12);
    grid on;    hold off;

end