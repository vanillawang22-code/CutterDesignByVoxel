function [theta_array, s_uniform] = GenerateUniformSpacingOnInvolute(theta_min, theta_max, N, r_b)
% GenerateUniformSpacingOnInvolute
% 在给定的渐开线角区间 [theta_min, theta_max] 上按渐开线弧长均匀采样，生成 theta_array
% 输入：
%   theta_min, theta_max : 渐开线角范围（单位：弧度）
%   N                    : 希望生成的点数
%   r_b                  : 基圆半径
% 输出：
%   theta_array          : 使得在渐开线上弧长分布尽量均匀的 theta 值数组
%   s_uniform            : 对应的等弧长分布 s 值

    % 高精度 theta 细分用于积分
    theta_dense = linspace(theta_min, theta_max, 10000);

    % 对 sqrt(1 + t^2) 执行数值积分，计算真实渐开线弧长（从 theta_min 起）
    s_dense = r_b * cumtrapz(theta_dense, sqrt(1 + theta_dense.^2));

    % 在线性弧长上均匀采样，并反插出 theta
    s_uniform = linspace(s_dense(1), s_dense(end), N);
    theta_array = interp1(s_dense, theta_dense, s_uniform);

    % ===== 可视化验证每段间距是否均匀 =====
    % delta_s = diff(s_uniform);
    % delta_theta = diff(theta_array);

    % figure;
    % subplot(2,1,1);
    % plot(delta_s, '-o'); grid on;
    % title('相邻渐开线弧长间距 \Deltas');
    % xlabel('Index'); ylabel('\Delta s (mm)');
    % 
    % subplot(2,1,2);
    % plot(delta_theta, '-o'); grid on;
    % title('相邻 \theta_i 增量');
    % xlabel('Index'); ylabel('\Delta\theta (rad)');

    % ===== 可视化渐开线轨迹及划分点间距箭头 =====
    % x_involute = r_b * (sin(theta_array) - theta_array .* cos(theta_array));
    % y_involute = r_b * (cos(theta_array) + theta_array .* sin(theta_array));

    % figure; hold on;
    % plot(x_involute, y_involute, 'b.-'); axis equal; grid on;
    % quiver(x_involute(1:end-1), y_involute(1:end-1), ...
    %        diff(x_involute), diff(y_involute), 0, 'r');
    % title('渐开线轨迹及等弧长分段');
    % xlabel('x (mm)'); ylabel('y (mm)');
    % legend('渐开线轨迹','段间向量');
end