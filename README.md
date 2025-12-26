# Matlab TDOA DOA联合定位优化仿真
基于MATLAB开发的无线定位性能分析与评估平台。项目专注于研究在复杂环境中，基于到达时间（TOA）和到达角度（AOA）的混合定位算法的性能表现，系统通过蒙特卡洛仿真评估多种因素对定位精度的影响。

编译环境: MATLAB 2024B

## 作者声明

**任何商业机构或个人未经作者【微信号：c15252850284】许可，不得将本项目配套代码用于 "打包贩卖、出书和卖课" 等商业用途，一经发现，全网声讨，并使用法律手段维护作者权益。再次感谢各位读者的监督和反馈。**

## 项目介绍

**目标：**
本研究利用了TDOA差分同步提高了站点间的同步率，并在两战点测角，多站点测距的条件下使用鲸鱼优化算法IWOA，实现最终定位。
此外，分析TOA与AOA混合定位系统的误差来源及其影响程度；评估不同智能优化算法在定位问题中的性能；研究基站部署策略、测距测角误差等因素对定位精度的影响；为实际定位系统部署提供理论依据和参数优化建议；

**系统函数：**
文件夹core中存放了所有定位算法和优化算法：

多点定位函数position_multarget.m,单点定位函数position_target.m 
可以在单点定位函数position_target中选择需要的优化方法；

本方案的优化算法（改进鲸鱼优化算法（IWOA.m））

传统算法：Chan算法（chan_position_2d.m）

改进粒子群优化算法（IPSO.m）

麻雀搜索算法（SSA.m）

改进蒲公英优化算法（IDOA.m）

未使用同步优化的IWOA优化定位（position_bias.m）

文件夹analyze中存放了所有对比实验函数：

基站数量效应分析：研究基站数量对定位精度的影响analyze_BS_num_effect.m

通信半径分析：分析通信距离对定位性能的影响analyze_radius_effect.m

测角误差分析：评估AOA测量误差对定位精度的影响analyze_angle_effect.m

时钟偏差分析：研究基站间时钟同步误差的影响analyze_bias.m

TDOA误差分析：评估时差测量误差的影响analyze_tdoa_effect.m

还有其他辅助函数：

生成指定点数的蜂窝布局基站generate_BS.m

计算GDOP calculate_gdop_at_point.m

优化算法的目标函数或损失函数 joint_positioning_equation.m

进行所有对比实验的主程序 main.c 
