function [point, out] = solveFgPointYZ(P, y_p, z_p)
%SOLVEFGPOINTYZ 由目标(y,z)反求面齿轮齿面点（KDTree 初值 + 二分法）
%
% 命名约定（按 MATLAB 命名体系）
% - y_p, z_p: 目标点 P 的 (y,z) 坐标（YZ 平面网格节点/单元中心）
%
% 输入
% - P    : 主结构体，包含所有求解必需的计算结果：
%          P.solve_opts.tol
%          P.solve_opts.MaxIter
%          P.tree
%          P.kin (含 i_s2, theta_s0, rbs, theta_ras)
% - y_p, z_p: 目标 YZ 坐标
%
% 输出
% - point: 求解结果结构体，字段：
%   z_s, vd, phi_s, theta_s, theta_k, x, y, z
% - out  : 辅助信息结构体，字段：
%   distance, closest_us, idx, nearest_point, converged, iterations, fail_reason
%
% 依赖
% - solverClosedFormFg.m（同目录）

%% 1) KDTree 查询最近邻点（YZ 平面）
[distance, closest_us, idx, nearest_point] = P.tree.query(y_p, z_p);
u_c = double(closest_us);

%% 2) 输出结构初始化（记录最近邻信息与收敛状态）
out = struct();
out.distance = double(distance);
out.closest_us = u_c;
out.idx = idx;
out.nearest_point = nearest_point;
out.converged = false;
out.iterations = 0;
out.fail_reason = "";

%% 3) 一次求解检查：用 u_c 直接闭式求点，若满足 tol 则返回
point = solverClosedFormFg(u_c, z_p, P.kin);
if isempty(point)
    out.fail_reason = "无初始解";
    return;
end

if abs(double(point.y) - double(y_p)) <= P.solve_opts.tol
    out.converged = true;
    return;
end

%% 4) 构造二分区间：根据当前 y 偏大/偏小来决定向哪侧扩展
if double(point.y) >= double(y_p)
    u_left = u_c;
    u_right = u_c + 2.0 * double(distance);
else
    u_left = u_c - 2.0 * double(distance);
    u_right = u_c;
end

%% 5) 二分迭代：重复闭式求解，直至 |y - y_p| <= tol 或达到最大迭代
for it = 1:int32(P.solve_opts.MaxIter)
    u_mid = 0.5 * (u_left + u_right);
    mid_point = solverClosedFormFg(u_mid, z_p, P.kin);
    out.iterations = double(it);
    if isempty(mid_point)
        out.fail_reason = "中点无解";
        return;
    end
    if abs(double(mid_point.y) - double(y_p)) <= P.solve_opts.tol
        point = mid_point;
        out.converged = true;
        return;
    end
    if double(mid_point.y) > double(y_p)
        u_left = u_mid;
    else
        u_right = u_mid;
    end
    point = mid_point;
end

out.fail_reason = "最大迭代次数超过";
end
