function jointEquationValue = joint_positioning_equation(BS,MS,P, clockskew_std, tdoa_std)


c = 3*10^8;
% 初始化TDOA相关变量
% 检测输入坐标的维度（二维或三维）
dimension = size(BS, 2); % 通过基站坐标的列数判断维度
s=size(BS,1);%基站个数
distance = zeros(s, 1);%测距
% 计算每个基站与目标之间的距离和TOA
if dimension == 3
    for i = 1:s
        distance(i) = sqrt((MS(1) - BS(i, 1))^2 +...
            (MS(2) - BS(i, 2))^2 +...
            (MS(3) - BS(i, 3))^2);
    end
else
    for i = 1:s
        distance(i) = sqrt((MS(1) - BS(i, 1))^2 +...
            (MS(2) - BS(i, 2))^2);
    end

end
TOF_ideal =  distance/c;

% disp(target_rough);
random_array = randi([1, 10], 1, s);
clockskew_actual = random_array*clockskew_std*10^-6;

%消除异步
T = 0.1;
timestamp_transmit_1 = 1;
timestamp_transmit_2 = timestamp_transmit_1 + T;
for i = 1:s
    idealtimestamp_receive_1(i) = TOF_ideal(i) + timestamp_transmit_1;
end
for i = 1:s
    idealtimestamp_receive_2(i) = TOF_ideal(i) + timestamp_transmit_2;
end
r_noise_power=tdoa_std*10^-9;%高斯噪声标准差

actualtimestamps_receive_1 = idealtimestamp_receive_1.*(1+clockskew_actual);
actualtimestamps_receive_2 = idealtimestamp_receive_2.*(1+clockskew_actual);

for i=1:s-1
    clockskew(i) = (actualtimestamps_receive_2(i+1) - actualtimestamps_receive_1(i+1) - actualtimestamps_receive_2(1) + actualtimestamps_receive_1(1))/(actualtimestamps_receive_2(1) - actualtimestamps_receive_1(1));
end

% 建立TDOA方程组
tdoa_distance=zeros(s-1,1);
for i = 1:s-1
    tdoa_distance(i) = ((actualtimestamps_receive_2(i+1) - (1+clockskew(i))*actualtimestamps_receive_2(1))/(1+clockskew(i)));

end
for i = 1:s-1
    ideal_tdoa_distance(i) = idealtimestamp_receive_2(i+1)-idealtimestamp_receive_2(1);
end
noise_lj = ideal_tdoa_distance-tdoa_distance';
% 添加测量噪声
tdoa_distance_noise = tdoa_distance*c + r_noise_power * randn(size(tdoa_distance))*c;


r=zeros(s,1);
tdoa_r=zeros(s-1,1);


for i=1:s
    r(i)=norm(P-BS(i,:));
end
for i = 1:s-1
    tdoa_r(i) = r(i+1)-r(1);
end
jointEquationValue=norm(tdoa_r-tdoa_distance_noise);
end

