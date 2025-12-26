function RMSE_results = analyze_radius_effect(radius_range, fixed_BS_num, ...
    fixed_angle_std, fixed_tdoa_std, ...
    fixed_params, monte_carlo_times)

% 分析通信半径对RMSE的影响
curnum =5;
% 设置误差阈值
error_threshold = 50;
RMSE_results = zeros(length(radius_range), curnum);
target = zeros(1,2);targets = zeros(monte_carlo_times, 2);

for i = 1:length(radius_range)
    current_radius = radius_range(i);
    fprintf('正在测试通信半径: %dm\n', current_radius);

    errors_all = zeros(monte_carlo_times, curnum);
    for mc = 1:monte_carlo_times

        target(1,1) = (2*current_radius*rand()-current_radius);
        target(1,2)=(2*current_radius*rand()-current_radius);
        targets(mc,:) = target;
        % 生成基站布局
        BS = generate_BS(fixed_BS_num, current_radius, 2);

        [~, ~, errors1, ~, ~, ~] = position_multarget(target, BS, 'BS1,BS2', ...
            fixed_params.pop_num, fixed_params.Max_iter, fixed_params.dim, ...
            fixed_angle_std, fixed_params.clockskew_std, fixed_tdoa_std,1);
        if errors1 > error_threshold
            fprintf('IWOA超出阈值: %.2f > %.2f\n', errors1, error_threshold);
            errors1 = NaN;
        end


        [~, errors2] = ...
            chan_position_2d(target, BS, fixed_params.clockskew_std, fixed_tdoa_std);
        if errors2 > 200
            fprintf('chan超出阈值: %.2f > %.2f\n', errors2, error_threshold);
            errors2 = NaN;
        end

        [~, ~, errors3, ~, ~, ~] = position_multarget(target, BS, 'BS1,BS2', ...
            fixed_params.pop_num, fixed_params.Max_iter, fixed_params.dim, ...
            fixed_angle_std, fixed_params.clockskew_std, fixed_tdoa_std,2);
        if errors3 > error_threshold
            fprintf('SSA超出阈值: %.2f > %.2f\n', errors3, error_threshold);
            errors3 = NaN;
        end

        [~, ~, errors4, ~, ~, ~] = position_multarget(target, BS, 'BS1,BS2', ...
            fixed_params.pop_num, fixed_params.Max_iter, fixed_params.dim, ...
            fixed_angle_std, fixed_params.clockskew_std, fixed_tdoa_std,3);
        if errors4 > error_threshold
            fprintf('IPSO超出阈值: %.2f > %.2f\n', errors4, error_threshold);
            errors4 = NaN;
        end

        [~, ~, errors5, ~, ~, ~] = position_multarget(target, BS, 'BS1,BS2', ...
            fixed_params.pop_num, fixed_params.Max_iter, fixed_params.dim, ...
            fixed_angle_std, fixed_params.clockskew_std, fixed_tdoa_std,4);
        if errors5 > error_threshold
            fprintf('IDOA超出阈值: %.2f > %.2f\n', errors5, error_threshold);
            errors5 = NaN;
        end

        %% 数值检测
        errors_all(mc, 1) = errors1;
        errors_all(mc, 2) = errors2;
        errors_all(mc, 3) = errors3;
        errors_all(mc, 4) = errors4;
        errors_all(mc, 5) = errors5;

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


figure;hold on;
h1 = plot(radius_range, RMSE_results(:,1), 'r*--', 'LineWidth', 2);
h2 = plot(radius_range, RMSE_results(:,2), 'bo--', 'LineWidth', 2);
h3 = plot(radius_range, RMSE_results(:,3), 'gs--', 'LineWidth', 2);
h4 = plot(radius_range, RMSE_results(:,4), 'kd--', 'LineWidth', 2);
h5 = plot(radius_range, RMSE_results(:,5), 'cx--', 'LineWidth', 2);
xlabel('R(m)');
ylabel('RMSE(m)');
legend([h1,h2,h3,h4,h5], {'IWOA','chan','SSA','IPSO','IDOA'}, ...
    'Location', 'northeast', 'FontSize', 12);

grid on;
hold off;

end