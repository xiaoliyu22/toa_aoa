function gdop = calculate_gdop_at_point(BS, target_pos)
    % 计算给定目标位置的GDOP (Geometric Dilution of Precision)
    % 支持二维和三维坐标自动适配
    % 
    % 输入参数:
    %   BS: 基站坐标矩阵 (num_base_stations x 2 或 num_base_stations x 3)
    %   target_pos: 目标坐标 (1 x 2 或 1 x 3)
    %
    % 输出参数:
    %   gdop: 几何精度因子值[1,4](@ref)
    
    % 检测输入坐标的维度
    dimension = size(BS, 2);
    num_base_stations = size(BS, 1);
    
    % 验证输入数据的维度一致性
    if length(target_pos) ~= dimension
        error('目标位置维度与基站坐标维度不一致');
    end
    
    % 根据维度设置几何矩阵的列数
    % 二维定位: 2列 (x,y方向导数) + 1列钟差项（对于TOA）
    % 三维定位: 3列 (x,y,z方向导数) + 1列钟差项（对于TOA）
    if dimension == 2
        H = zeros(num_base_stations, 3);  % 二维定位几何矩阵[4](@ref)
    else
        H = zeros(num_base_stations, 4);  % 三维定位几何矩阵[3](@ref)
    end
    
    valid_point = true;
    
    % 构建几何矩阵H[3,4](@ref)
    for n = 1:num_base_stations
        bs_pos = BS(n, :);
        diff_vec = target_pos - bs_pos;
        
        % 计算距离
        if dimension == 2
            dist = norm(diff_vec(1:2));
        else
            dist = norm(diff_vec);
        end
        
        % 避免除零错误
        if dist < 1e-9
            valid_point = false;
            break;
        end
        
        % 填充几何矩阵
        if dimension == 2
            % 二维定位：方向余弦 + 钟差项[4](@ref)
            H(n, 1) = diff_vec(1) / dist;  % x方向导数
            H(n, 2) = diff_vec(2) / dist;  % y方向导数  
            H(n, 3) = 1;                   % 钟差项（对于TOA定位）
        else
            % 三维定位：方向余弦 + 钟差项[3](@ref)
            H(n, 1) = diff_vec(1) / dist;  % x方向导数
            H(n, 2) = diff_vec(2) / dist;  % y方向导数
            H(n, 3) = diff_vec(3) / dist;  % z方向导数
            H(n, 4) = 1;                   % 钟差项（对于TOA定位）
        end
    end
    
    % 计算GDOP[1,4](@ref)
    if valid_point
        % 检查几何矩阵是否满秩
        if dimension == 2
            min_rank = 3;  % 二维定位需要至少3个基站
        else
            min_rank = 4;  % 三维定位需要至少4个基站
        end
        
        if num_base_stations >= min_rank && rank(H' * H) == min_rank
            % 计算精度矩阵 (Fisher信息矩阵的逆)[1](@ref)
            Q = inv(H' * H);
            gdop = sqrt(trace(Q));  % GDOP = sqrt(tr(Q))
        else
            % 基站数量不足或几何配置不佳时返回Inf[6](@ref)
            gdop = Inf;
        end
    else
        % 目标点与基站重合或距离过近
        gdop = Inf;
    end
end