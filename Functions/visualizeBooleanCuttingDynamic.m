function visualizeBooleanCuttingDynamic(enable_phase8_dynamic, us_array, t_scan, theta_s_min, theta_s_max, ...
    P0, n_vec, worm_func, best_us, best_intersection_params, ...
    all_intersections, best_intersection)
%VISUALIZEBOOLEANCUTTINGDYNAMIC 可视化布尔切削求交的过程与最终结果
%
% 功能:
%   1) 可选的动态过程展示（逐 u_s 更新）：
%      - 固定 phi_s = best_intersection_params(1)
%      - 离散 t_scan 与 theta_s_range，绘制当前 u_s 下的蜗杆曲面片段（青色）
%      - 用“离散曲面点到法向直线的最近投影”近似显示当前交点（紫色点，仅用于视觉提示）
%   2) 最终静态结果展示（无论 enable_phase8_dynamic 真假都会绘制）：
%      - 使用 best_us 与 best_intersection_params(1) 作为固定参数
%      - 在 t_scan 与 [theta_s_min, theta_s_max] 上离散绘制最大偏差处的蜗杆曲面片段（青色）
%      - 叠加所有交点散点、最大偏差交点（红色星点）与最大偏差线段（红色）
%
% 输入:
%   enable_phase8_dynamic   - 逻辑开关，true 代表启用逐 u_s 动态更新
%   us_array                - 离散 u_s 序列，用于动态过程的外层迭代
%   t_scan                  - 离散时间参数 t 的序列（对应 solveWormPointYZ 中的时间变量）
%   theta_s_min, theta_s_max- theta_s 定义域，用于生成离散网格
%   P0                      - 3x1，面齿轮目标点（未修形点）在面齿轮坐标系下坐标
%   n_vec                   - 3x1，P0 处单位法向（用于法向直线投影/显示）
%   worm_func               - 3x1 数值函数句柄：worm_func(phi_s, theta_s, u_s, t)
%   best_us                 - 最大偏差对应的 u_s（用于最终静态绘制）
%   best_intersection_params- [phi_s, theta_s, t]，最大偏差对应的参数（此处只固定 phi_s）
%   all_intersections       - 3xN，Phase 7 求得的所有交点集合（用于散点显示）
%   best_intersection       - 3x1，Phase 7 求得的最大偏差交点（红色星点）
%
% 输出:
%   无。函数直接在当前 axes 上绘图。
%
% 备注:
%   - 动态过程中的“当前交点”是投影近似点，不保证落在曲面上，仅用于辅助观察趋势。
%   - 若希望红色星点严格“落在青色面网格上”，需要确保静态绘制的参数族与 Phase 7
%     求解使用的参数族一致（本函数通过固定 phi_s=best_intersection_params(1) 来对齐）。

% 固定本次显示使用的 phi_s：用 Phase 7 求得的最大偏差对应 phi_s，确保参数族一致
phi_s_fixed = best_intersection_params(1);

% 生成离散 t 网格（时间参数）
if nargin < 3 || isempty(t_scan)
    t_scan = linspace(-0.01, 0.01, 10);
end

% 生成离散 theta_s 网格（蜗杆参数）
if nargin >= 4 && nargin >= 5
    theta_s_range = linspace(theta_s_min, theta_s_max, 10);
else
    theta_s_range = linspace(-0.5, 0.5, 10);
end

% 动态绘制用的图元句柄（用于逐帧删除/更新）
h_surf = [];
h_pt = [];
h_curves = [];

% --------------------------- 动态过程（可选） ----------------------------
if enable_phase8_dynamic
    for i = 1:length(us_array)
        us_val = us_array(i);

        % 清理上一帧的曲面、交点与曲线，避免叠加
        if ~isempty(h_surf) && isvalid(h_surf), delete(h_surf); end
        if ~isempty(h_pt) && isvalid(h_pt), delete(h_pt); end
        for k = 1:length(h_curves)
            if isvalid(h_curves(k)), delete(h_curves(k)); end
        end
        h_curves = [];

        % 预分配曲面网格：行对应 theta_s，列对应 t
        Surf_X = zeros(length(theta_s_range), length(t_scan));
        Surf_Y = zeros(length(theta_s_range), length(t_scan));
        Surf_Z = zeros(length(theta_s_range), length(t_scan));

        % 在当前帧内，用离散点到法向直线的最小距离来选一个“最接近交点”的投影点显示
        best_local_gap = inf;
        best_local_pt = [];

        % 中层：离散时间参数 t；内层：离散 theta_s，构建当前 u_s 的曲面片段
        for c = 1:length(t_scan)
            t_val = t_scan(c);
            curve_x = zeros(1, length(theta_s_range));
            curve_y = zeros(1, length(theta_s_range));
            curve_z = zeros(1, length(theta_s_range));

            for r = 1:length(theta_s_range)
                theta_val = theta_s_range(r);

                % 当前曲面点：worm_func(phi_s, theta_s, u_s, t)
                pt_surf = worm_func(phi_s_fixed, theta_val, us_val, t_val);

                % 记录当前 t_val 下的空间曲线（用于可视化曲线网格）
                curve_x(r) = pt_surf(1);
                curve_y(r) = pt_surf(2);
                curve_z(r) = pt_surf(3);

                % 写入 surf 需要的网格矩阵
                Surf_X(r, c) = pt_surf(1);
                Surf_Y(r, c) = pt_surf(2);
                Surf_Z(r, c) = pt_surf(3);

                % 用离散曲面点到法向直线的最近投影，近似显示“当前交点”
                % 1) 将 (pt_surf - P0) 在 n_vec 上投影得到标量 n_proj
                % 2) proj_pt = P0 + n_proj * n_vec 是直线上的最近点
                % 3) gap = ||pt_surf - proj_pt|| 用于选择“最接近直线”的一个点
                n_proj = dot(pt_surf - P0, n_vec) / dot(n_vec, n_vec);
                proj_pt = P0 + n_proj * n_vec;
                gap = norm(pt_surf - proj_pt);
                if gap < best_local_gap
                    best_local_gap = gap;
                    best_local_pt = proj_pt;
                end
            end

            h_line = plot3(curve_x, curve_y, curve_z, 'Color', [0 0.8 0.8], 'LineWidth', 1, 'HandleVisibility', 'off');
            h_curves = [h_curves, h_line];
        end

        % 绘制当前 u_s 下的曲面片段
        h_surf = surf(Surf_X, Surf_Y, Surf_Z, 'FaceColor', 'cyan', 'EdgeColor', 'none', 'FaceAlpha', 0.5, 'DisplayName', '当前蜗杆曲面');

        % 绘制近似“当前交点”（投影点，仅用于动态提示）
        if ~isempty(best_local_pt)
            h_pt = plot3(best_local_pt(1), best_local_pt(2), best_local_pt(3), 'mo', 'MarkerSize', 8, 'MarkerFaceColor', 'm', 'DisplayName', '当前交点');
        end

        drawnow;
        pause(0.2);
    end

    % 动画结束后删除最后一帧的动态图元，避免遮挡最终静态结果
    if ~isempty(h_surf) && isvalid(h_surf), delete(h_surf); end
    if ~isempty(h_pt) && isvalid(h_pt), delete(h_pt); end
    for k = 1:length(h_curves)
        if isvalid(h_curves(k)), delete(h_curves(k)); end
    end
end

% --------------------------- 最终静态结果（必画） -------------------------
if ~isempty(best_us) && ~isempty(best_intersection_params)
    % 使用最大偏差对应参数，绘制该 u_s 下的曲面片段
    best_sol_theta = best_intersection_params(2);

    % 静态曲面片段：t 取 t_scan；theta_s 取全局范围（便于与动态范围一致）
    wide_t_range = t_scan;
    wide_theta_s_range = linspace(theta_s_min, theta_s_max, 10);

    % 预分配曲面网格：行对应 theta_s，列对应 t
    Wide_Surf_X = zeros(length(wide_theta_s_range), length(wide_t_range));
    Wide_Surf_Y = zeros(length(wide_theta_s_range), length(wide_t_range));
    Wide_Surf_Z = zeros(length(wide_theta_s_range), length(wide_t_range));

    % 中层：离散 t；内层：离散 theta_s，构建最大偏差处的曲面片段
    for c = 1:length(wide_t_range)
        t_val = wide_t_range(c);
        curve_x = zeros(1, length(wide_theta_s_range));
        curve_y = zeros(1, length(wide_theta_s_range));
        curve_z = zeros(1, length(wide_theta_s_range));

        for r = 1:length(wide_theta_s_range)
            theta_val = wide_theta_s_range(r);
            pt_surf = worm_func(phi_s_fixed, theta_val, best_us, t_val);

            % 记录曲线与曲面网格
            curve_x(r) = pt_surf(1);
            curve_y(r) = pt_surf(2);
            curve_z(r) = pt_surf(3);

            Wide_Surf_X(r, c) = pt_surf(1);
            Wide_Surf_Y(r, c) = pt_surf(2);
            Wide_Surf_Z(r, c) = pt_surf(3);
        end
        plot3(curve_x, curve_y, curve_z, 'Color', [0 0.8 0.8], 'LineWidth', 1, 'HandleVisibility', 'off');
    end
    surf(Wide_Surf_X, Wide_Surf_Y, Wide_Surf_Z, 'FaceColor', 'cyan', 'EdgeColor', 'none', 'FaceAlpha', 0.5, 'DisplayName', '最大偏差处的蜗杆曲面');
end

% 绘制 Phase 7 求得的所有交点（散点）
if ~isempty(all_intersections)
    plot3(all_intersections(1,:), all_intersections(2,:), all_intersections(3,:), 'm.', 'MarkerSize', 8, 'DisplayName', '所有交点');
end

% 绘制最大偏差交点与最大偏差线段（P0 -> J）
if ~isempty(best_intersection)
    plot3(best_intersection(1), best_intersection(2), best_intersection(3), 'r*', 'MarkerSize', 12, 'LineWidth', 2, 'DisplayName', '最大偏差交点 (J)');
    plot3([P0(1), best_intersection(1)], [P0(2), best_intersection(2)], [P0(3), best_intersection(3)], 'r-', 'LineWidth', 2, 'DisplayName', '最大偏差 n');
end

legend('Location', 'best');
end
