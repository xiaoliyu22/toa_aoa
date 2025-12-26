function BS_1 = generate_BS(BS_num, radius1, dim)
% 生成特定布局的基站位置二维矩阵
% 输入: BS_num - 基站数量(4~9)
% 输出: BS_positions - N×2的矩阵，每行表示一个基站的[x,y]坐标

    % 基站间距(单位:米)，参考文档中的通信半径3000m
    d = radius1; % 基站间理想距离
    % fprintf('=== 测%d个基站的中心对称布局 ===\n', BS_num);
    switch BS_num
        case 4
            % 4个基站: 正四面体布局
            BS_positions = [
                d*sqrt(3)/2, d/2;
               -d*sqrt(3)/2, -d/2;
                0, 0;
                d*sqrt(3)/2, -d/2;
            ];
            
        case 5
            % 5个基站: 正四边形+中心
             BS_positions = [
                d*sqrt(3)/2, d/2;
               -d*sqrt(3)/2, -d/2;
                0, 0;
                d*sqrt(3)/2, -d/2;
                -d*sqrt(3)/2, d/2;
            ];
            
        case 6
            % 6个基站: 正六边形
             BS_positions = [
                d*sqrt(3)/2, d/2;
               -d*sqrt(3)/2, -d/2;
                0, 0;
                d*sqrt(3)/2, -d/2;
               -d*sqrt(3)/2, d/2;
                0, -d
            ];
            
        case 7
            % 7个基站: 正六边形+中心(典型蜂窝结构)
             BS_positions = [
                d*sqrt(3)/2, d/2;
               -d*sqrt(3)/2, -d/2;
                0, 0;
                d*sqrt(3)/2, -d/2;
               -d*sqrt(3)/2, d/2;
                0,  d;
                0, -d
            ];
            
        case 8
            % 8个基站: 六边形+外层2个
             BS_positions = [
                d*sqrt(3)/2, d/2;
               -d*sqrt(3)/2, -d/2;
                0, 0;
                d*sqrt(3)/2, -d/2;
               -d*sqrt(3)/2, d/2;
                0,  d;
                0, -d;
                d*sqrt(3), 0
            ];
            
        case 9
            % 9个基站: 完整的两层蜂窝结构(文档中提到的9个接收机)
             BS_positions = [
                d*sqrt(3)/2, d/2;
               -d*sqrt(3)/2, -d/2;
                0, 0;
                d*sqrt(3)/2, -d/2;
               -d*sqrt(3)/2, d/2;
                0,  d;
                0, -d;
                d*sqrt(3), 0;
               -d*sqrt(3), 0
            ];
            
         
        otherwise
            error('不支持的基站数量! 请输入4-9之间的整数');
        
           
    end
    if (dim==2)
        BS_1 = BS_positions;
    else 
        if (dim==3)
            BS_1 = [BS_positions, zeros(size(BS_positions, 1), 1)];
        end
    end
    % % 验证布局中心在原点
    % center = mean(BS_positions);
    % if norm(center) > 1e-10
    %     warning('布局中心偏离原点: (%.6f, %.6f)，正在进行校正...', center(1), center(2));
    %     BS_positions = BS_positions - center;
    % end
    % 
    % % 可视化基站布局
    % visualizeLayout(BS_positions, BS_num, d);
end

function visualizeLayout(BS_positions, BS_num, d)
% 可视化函数
    figure;
    scatter(BS_positions(:,1), BS_positions(:,2), 150, 'filled', 'r');
    hold on;
    
    % 标记原点和基站编号
    plot(0, 0, 'k+', 'MarkerSize', 12, 'LineWidth', 2);
    text(0, 0, ' 原点', 'VerticalAlignment', 'bottom');
    
    for i = 1:size(BS_positions,1)
        text(BS_positions(i,1), BS_positions(i,2), sprintf('BS%d', i), ...
             'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
             'FontSize', 10, 'FontWeight', 'bold');
    end
    
    % 绘制蜂窝结构辅助线
    if BS_num >= 6
        % 绘制外接圆和六边形
        max_radius = max(sqrt(sum(BS_positions.^2, 2)));
        theta = linspace(0, 2*pi, 100);
        plot(max_radius*cos(theta), max_radius*sin(theta), 'b--', 'LineWidth', 1);
        
        % 绘制六边形轮廓
        hex_angles = 0:60:360;
        hex_x = max_radius * cosd(hex_angles);
        hex_y = max_radius * sind(hex_angles);
        plot([hex_x, hex_x(1)], [hex_y, hex_y(1)], 'g-', 'LineWidth', 2);
    end
    
    axis equal; grid on;
    title(sprintf('%d个基站的中心对称蜂窝布局', BS_num), 'FontSize', 12);
    xlabel('X坐标 (米)'); ylabel('Y坐标 (米)');
    
    % 添加距离标注
    if BS_num == 7
        text(d/2, d/2, sprintf('d = %.0fm', d), 'BackgroundColor', 'white');
    end
    
    % 设置坐标轴范围
    padding = d * 1.2;
    xlim([-padding, padding]);
    ylim([-padding, padding]);


end