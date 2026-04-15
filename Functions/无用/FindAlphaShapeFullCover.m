function  alpha_val = FindAlphaShapeFullCover( ...
    theta_s_array, u_s, phi_s, k_normal_array, n_t,...
    rbs, theta_s0, i_ws, lambda_w, Ews, ...
    omega_w, Ns, i_2w, n_time_samples, ...
    fg_resample_y_max, fg_resample_y_min, ...
    alpha_start, alpha_step, min_alpha)
% FindAlphaShapeFullCover
% 从大到小递减 alpha，寻找第一个能完全包含所有点的 alphaShape
%
% ✅ 功能：
% 本函数将根据 theta_s_array, u_s, phi_s 和 k_array 构造代表性的 WormTraceBody 点集，
% 然后从 alpha_start 开始向下递减 alpha，直到找到第一个 alpha 值，使得生成的
% alphaShape 能包含所有轨迹点。
%
% ✅ 输入参数：
%   theta_s_array       : theta_s 值列表（轨迹起始角）
%   u_s                 : 当前用于生成轨迹的 u_s 值
%   phi_s               : 当前用于生成轨迹的 phi_s 值
%   k_array             : 刀具参数 k 的取值列表
%   rbs, theta_s0, i_ws : 蜗杆初始几何参数
%   lambda_w, Ews       : 蜗杆几何与刚度参数
%   omega_w, Ns, i_2w   : 蜗杆运动学参数
%   n_time_samples      : 每段轨迹的时间离散点数
%   fg_resample_y_max   : 重采样点的 y 上限
%   fg_resample_y_min   : 重采样点的 y 下限
%   alpha_start         : alpha 初始值（建议较大，如 0.5~2.0）
%   alpha_step          : alpha 每次递减步长（建议 0.01）
%   min_alpha           : alpha 允许的最小值（建议 0.01）
%
% ✅ 输出参数：
%   shp                 : 满足条件的 alphaShape 对象
%   alpha_val           : 能完全包含所有点的最大 alpha 值（从大往小搜索到的第一个可行解）

    if nargin < 15, alpha_start = 0.1; end
    if nargin < 16, alpha_step  = 0.01; end
    if nargin < 17, min_alpha   = 0.01; end

    % === 1. 生成点集 ===
    WormTraceBody = [];
    for theta_idx = 1:length(theta_s_array)
        theta_s = theta_s_array(theta_idx);
        k_normal = k_normal_array(theta_idx);  % 每个theta的独立k_normal
        k_array = linspace(0, k_normal, n_t);   % 可自定义n_t
        for k_i = 1:length(k_array)
            k = k_array(k_i);
            traj_filtered = GenerateWormTraceBody(theta_s, u_s, ...
                rbs, theta_s0, i_ws, lambda_w, Ews, ...
                phi_s, k, omega_w, Ns, i_2w, n_time_samples, ...
                fg_resample_y_max, fg_resample_y_min);
            WormTraceBody = [WormTraceBody, traj_filtered];
        end
    end

    if size(WormTraceBody, 2) < 10
        error("❌ 生成的 WormTraceBody 点数过少（<10），无法构造有效 alphaShape！");
    end
    P = WormTraceBody';  % N×3

    t_start = tic;

    % === 2. 找到上界（保证一定可行） ===
    low = min_alpha;
    high = alpha_start;
    found = false;

    while true
        try
            shp = alphaShape(P, high);
            inside_mask = inShape(shp, P(:,1), P(:,2), P(:,3));
            if all(inside_mask)
                found = true;
                break;
            else
                high = high * 2; % 不够大，翻倍
            end
        catch
            % alphaShape 构造失败，说明值太小
            high = high * 2;
        end

        if high > 1e5
            warning('⚠️ 搜索上限超过 1e5，未找到可行 alpha，返回 min_alpha=%.2f', min_alpha);
            alpha_val = min_alpha;
            return;
        end
    end

    % === 3. 二分搜索刚好可行的最小 alpha ===
    while (high - low) > alpha_step
        mid = (low + high) / 2;
        try
            shp = alphaShape(P, mid);
            inside_mask = inShape(shp, P(:,1), P(:,2), P(:,3));
            if all(inside_mask)
                high = mid; % 可行，缩小范围
            else
                low = mid; % 不可行，增大 alpha
            end
        catch
            % mid 太小导致失败，直接增大
            low = mid;
        end
    end

    alpha_val = high; % 最小可行值（刚好覆盖所有点）

    t_elapsed = toc(t_start);
    fprintf("✅ 找到刚好覆盖的 alpha = %.3f（精度 %.4f），用时 %.4f 秒\n", ...
        alpha_val, alpha_step, t_elapsed);
end
