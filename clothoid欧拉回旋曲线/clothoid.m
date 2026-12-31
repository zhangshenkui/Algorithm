%% Clothoid 候选路径束（Tentacle）Matlab 复现代码
% 复现 B 站图中**绿色一簇回旋曲线**的效果，纯 Matlab 基础函数实现，无需额外工具箱
% 核心原理：曲率随弧长线性变化 \(\kappa(s) = \kappa_0 + \alpha\cdot s\)，两次积分得到坐标
clear;clc;close all;

%% ===================== 参数配置 =====================
L = 20;                 % 单条路径最大弧长，单位 m
ds = 0.1;               % 弧长采样步长，单位 m
num_tentacle = 15;      % 候选路径总数量
alpha_min = -0.025;     % 最小锐度 (曲率变化率)，负 = 向左转弯，单位 rad/m²
alpha_max = 0.025;      % 最大锐度，正 = 向右转弯，单位 rad/m²

% 自车初始位姿（自车坐标系原点在后轴中心）
x0 = 0;
y0 = 0;
theta0 = 0;             % 初始航向，单位 rad
kappa0 = 0;             % 初始曲率，对应方向盘回正状态

%% ===================== 批量生成候选束 =====================
s = 0:ds:L;              % 弧长离散序列
alpha_list = linspace (alpha_min, alpha_max, num_tentacle);

figure;
hold on;
axis equal;
grid on;
xlabel ('X 向前 (m)');
ylabel ('Y 向左 (m)');
title ('Clothoid 候选路径束 (Tentacle 采样)');

for i = 1:num_tentacle
alpha = alpha_list(i);

% 计算单条 clothoid 的坐标、航向、曲率
[x, y, theta, kappa] = clothoid_generate (s, x0, y0, theta0, kappa0, alpha);

% 绘制绿色候选路径（对应图中绿色触手）
plot (x, y, 'g-', 'LineWidth', 0.8);

end

%% 绘制基准参考线（α=0 直线行驶），对应图中红色参考示意
alpha_ref = 0;
[x_ref, y_ref, ~, ~] = clothoid_generate (s, x0, y0, theta0, kappa0, alpha_ref);
plot (x_ref, y_ref, 'r-', 'LineWidth', 1.5);

%% 标记自车起点
plot (x0, y0, 'bo', 'MarkerSize', 8, 'MarkerFaceColor','b');

%% ===================== 核心子函数 =====================
function [x, y, theta, kappa] = clothoid_generate (s, x0, y0, theta0, kappa0, alpha)
% CLOTHOID_GENERATE 数值积分生成回旋曲线
% 输入：
%   s       : 弧长序列，单位 m
%   x0,y0   : 起点坐标
%   theta0  : 起点航向，单位 rad
%   kappa0  : 起点曲率，单位 rad/m
%   alpha   : 锐度，曲率变化率，单位 rad/m²
% 输出：
%   x,y     : 路径坐标点列
%   theta   : 各点航向角，单位 rad
%   kappa   : 各点曲率，单位 rad/m

% 1. 曲率沿弧长线性分布（Clothoid 定义）
kappa = kappa0 + alpha * s;

% 2. 航向角 = 初始航向 + 曲率对弧长的积分
%    θ(s) = θ0 + ∫ κ(τ) dτ = θ0 + κ0・s + ½・α・s²
theta = theta0 + kappa0 * s + 0.5 * alpha * s.^2;

% 3. 坐标 = 起点 + 航向余弦 / 正弦对弧长的积分
%    用 cumtrapz 做数值积分，无需菲涅尔积分工具箱
x = x0 + cumtrapz (s, cos (theta));
y = y0 + cumtrapz (s, sin (theta));

end