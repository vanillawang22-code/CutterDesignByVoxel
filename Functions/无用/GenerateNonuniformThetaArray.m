function theta_s_array = GenerateNonuniformThetaArray(theta_s_min, theta_s_max, ...
                                                        m_theta, ratio, plot_flag, r_b)
% GenerateNonuniformThetaArray
% 生成三段区间长度相等、采样密度不同的 theta_s 数组
% 并可选进行渐开线可视化
%
% 参数：
%   theta_s_min : theta 最小值
%   theta_s_max : theta 最大值
%   m_theta     : 总采样点数（必须能整除 ratio 总和）
%   ratio       : 三段密度比例（如 [1, 2, 3]）
%   plot_flag   : 是否进行可视化（true/false，可选，默认 false）
%   r_b         : 基圆半径，仅在 plot_flag=true 时需要（可选）
%
% 返回：
%   theta_s_array : 非均匀密度采样数组

    % ===== 默认参数处理 =====
    if nargin < 5
        plot_flag = false;
    end

    if plot_flag && nargin < 6
        error('plot_flag = true 时必须提供基圆半径 r_b');
    end

    % ===== 参数检查 =====
    if length(ratio) ~= 3
        error('ratio 必须为长度为3的向量，例如 [1, 2, 3]');
    end

    ratio_sum = sum(ratio);
    if mod(m_theta, ratio_sum) ~= 0
        error('m_theta 必须能被 ratio 的总和整除');
    end

    % ===== 每段点数计算 =====
    m1 = m_theta * ratio(1) / ratio_sum;
    m2 = m_theta * ratio(2) / ratio_sum;
    m3 = m_theta * ratio(3) / ratio_sum;

    % ===== 区间划分（等长三段）=====
    total_range = theta_s_max - theta_s_min;
    segment_length = total_range / 3;

    seg1 = [theta_s_min, theta_s_min + segment_length];
    seg2 = [theta_s_min + segment_length, theta_s_min + 2 * segment_length];
    seg3 = [theta_s_min + 2 * segment_length, theta_s_max];

    % ===== 每段采样 =====
    part1 = linspace(seg1(1), seg1(2), m1 + 1);
    part2 = linspace(seg2(1), seg2(2), m2 + 1);
    part3 = linspace(seg3(1), seg3(2), m3);

    theta_s_array = [part1(1:end-1), part2(1:end-1), part3];

    % ===== 可视化功能（渐开线轨迹）=====
    if plot_flag
        % ---- 轨迹计算 ----
        x = r_b * (cos(theta_s_array) + theta_s_array .* sin(theta_s_array));
        y = r_b * (sin(theta_s_array) - theta_s_array .* cos(theta_s_array));

        % ---- 三段索引 ----
        idx1 = 1:m1;
        idx2 = m1+1 : m1+m2;
        idx3 = m1+m2+1 : m_theta;

        % ---- 绘图 ----
        figure; hold on; axis equal;
        title('渐开线轨迹及分段间距箭头');
        xlabel('x'); ylabel('y');

        plot(x(idx1), y(idx1), 'ro-', 'DisplayName', '段1（稀疏）');
        plot(x(idx2), y(idx2), 'go-', 'DisplayName', '段2（中等）');
        plot(x(idx3), y(idx3), 'bo-', 'DisplayName', '段3（密集）');

        % ---- 箭头绘制 ----
        for i = 1:length(theta_s_array)-1
            dx = x(i+1) - x(i);
            dy = y(i+1) - y(i);
            quiver(x(i), y(i), dx, dy, 0, 'k', 'MaxHeadSize', 0.5, 'AutoScale', 'off');
        end

        % ---- 输出平均角度间距 ----
        fprintf('段1 平均 θ 间距：%.6f\n', mean(diff(theta_s_array(idx1))));
        fprintf('段2 平均 θ 间距：%.6f\n', mean(diff(theta_s_array(idx2))));
        fprintf('段3 平均 θ 间距：%.6f\n', mean(diff(theta_s_array(idx3))));

        legend show;
        text(x(1), y(1), ' 起点', 'Color', 'k');
        text(x(end), y(end), ' 终点', 'Color', 'k');
    end
end
