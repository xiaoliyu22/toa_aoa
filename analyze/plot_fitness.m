function plot_fitness(target, BS_num, BS_select, angle_std, tdoa_std, fixed_params)

pop_num= fixed_params.pop_num;
Max_iter = fixed_params.Max_iter;
dim= fixed_params.dim;
clockskew_std= fixed_params.clockskew_std;

BS=generate_BS(BS_num, 1000, 2);
[~, ~, ~, fitness1, ~, ~] = ...
    position_multarget(target, BS, BS_select, pop_num, Max_iter, dim, ...
    angle_std, clockskew_std, tdoa_std, 1);
[~, ~, ~, fitness2, ~, ~] = ...
    position_multarget(target, BS, BS_select, pop_num, Max_iter, dim, ...
    angle_std, clockskew_std, tdoa_std, 2);
[~, ~, ~, fitness3, ~, ~] = ...
    position_multarget(target, BS, BS_select, pop_num, Max_iter, dim, ...
    angle_std, clockskew_std, tdoa_std, 3);
[~, ~, ~, fitness4, ~, ~] = ...
    position_multarget(target, BS, BS_select, pop_num, Max_iter, dim, ...
    angle_std, clockskew_std, tdoa_std, 4);

figure;hold on;
h1 = plot(0:Max_iter-1, fitness1(1:Max_iter), 'r*-', 'LineWidth', 2);
h2 = plot(0:Max_iter-1, fitness2(1:Max_iter), 'go-', 'LineWidth', 2);
h3 = plot(0:Max_iter-1, fitness3(1:Max_iter), 'kd-', 'LineWidth', 2);
h4 = plot(0:Max_iter-1, fitness4(1:Max_iter), 'cx-', 'LineWidth', 2);
xlabel('Generation', 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Fitness', 'FontSize', 12, 'FontWeight', 'bold');
legend([h1,h2,h3,h4], {'IWOA','SSA','IPSO', 'IDOA'}, ...
    'Location', 'northeast', 'FontSize', 12);
grid on;
hold off;


end