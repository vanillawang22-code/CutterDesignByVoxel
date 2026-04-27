function [resultTable, recommendation] = sweepBooleanDiscretization(us_counts, phi_counts, z_sp, delta_us, phi_s_min, phi_s_max, ...
    P0, n_vec, worm_func, options, theta_init, residual_tol, rel_tol)
%SWEEPBOOLEANDISCRETIZATION 扫描布尔切削求交离散密度对精度与效率的影响
%
% 功能:
%   在同一组修形/轨迹面表达式（worm_func）与同一目标点 P0、法向 n_vec 下，
%   扫描不同的 u_s 离散点数(us_counts) 与 phi_s 离散点数(phi_counts)，统计：
%     - 耗时 elapsed_s
%     - 求解收敛数量与收敛率（exitflag>0 且 ||fval||<residual_tol）
%     - 最大法向偏差 |n| 及其对应参数 (u_s, phi_s, theta_s, t)
%   并以最高密度组合（us_n 最大且 phi_n 最大）作为参考，计算各组合相对误差，
%   给出在 rel_tol 误差阈值内耗时最短的推荐离散点数。
%
% 输入:
%   us_counts    - [1xK] 候选 u_s 离散点数集合（例如 [20 40 60 80 100]）
%   phi_counts   - [1xM] 候选 phi_s 离散点数集合
%   z_sp         - 标称 u_s 中心（通常为目标点对应的 z_s）
%   delta_us     - u_s 扫描半宽，u_s ∈ [z_sp-delta_us, z_sp+delta_us]
%   phi_s_min/max- phi_s 扫描范围
%   P0           - 3x1，目标点坐标（面齿轮坐标系）
%   n_vec        - 3x1，P0 处单位法向向量
%   worm_func    - 数值函数句柄：worm_func(phi_s, theta_s, u_s, t) -> 3x1
%   options      - fsolve 的 optimoptions 配置
%   theta_init   - fsolve 初值使用的 theta_s（vars=[n,t,theta_s] 的第三个分量）
%   residual_tol - (可选) 收敛残差阈值，默认 1e-4
%   rel_tol      - (可选) 相对误差阈值（相对参考 best_abs_n），默认 0.01
%
% 输出:
%   resultTable     - 每组 (us_n, phi_n) 的统计结果表，包含误差/耗时/收敛信息
%   recommendation  - 推荐结果结构体：
%       * us_n, phi_n: 推荐离散点数（在 rel_tol 内耗时最短）
%       * ref_row/ref_best_abs_n: 参考组合索引及其 best_abs_n
%       * rel_err_vs_ref: 推荐组合相对误差
%
% 备注:
%   - 该函数不会修改主程序状态；适合作为离散参数选型工具单独调用。
%   - “精度”在这里用最大法向偏差 |n| 的稳定性近似衡量；如需其他指标可扩展 rows 字段。

if nargin < 12 || isempty(residual_tol)
    residual_tol = 1e-4;
end
if nargin < 13 || isempty(rel_tol)
    rel_tol = 0.01;
end

us_counts = unique(double(us_counts(:))', 'stable');
phi_counts = unique(double(phi_counts(:))', 'stable');

rows = [];
rowIdx = 0;

for iu = 1:numel(us_counts)
    for ip = 1:numel(phi_counts)
        rowIdx = rowIdx + 1;
        us_n = us_counts(iu);
        phi_n = phi_counts(ip);

        % 按当前离散点数构造 u_s 与 phi_s 扫描网格
        us_array = linspace(z_sp - delta_us, z_sp + delta_us, us_n);
        phi_s_scan = linspace(phi_s_min, phi_s_max, phi_n);

        % 运行一次完整扫描并计时
        t0 = tic;
        stats = i_run_one(us_array, phi_s_scan, P0, n_vec, worm_func, options, theta_init, residual_tol);
        elapsed_s = toc(t0);

        rows(rowIdx).us_n = us_n; %#ok<AGROW>
        rows(rowIdx).phi_n = phi_n;
        rows(rowIdx).num_calls = us_n * phi_n;
        rows(rowIdx).elapsed_s = elapsed_s;
        rows(rowIdx).num_converged = stats.num_converged;
        rows(rowIdx).converge_rate = stats.num_converged / max(1, us_n * phi_n);
        rows(rowIdx).best_abs_n = stats.best_abs_n;
        rows(rowIdx).best_n = stats.best_n;
        rows(rowIdx).best_us = stats.best_us;
        rows(rowIdx).best_phi = stats.best_phi;
        rows(rowIdx).best_theta = stats.best_theta;
        rows(rowIdx).best_t = stats.best_t;
        rows(rowIdx).best_resnorm = stats.best_resnorm;
        rows(rowIdx).mean_resnorm = stats.mean_resnorm;
        rows(rowIdx).max_resnorm = stats.max_resnorm;
    end
end

resultTable = struct2table(rows);

% 参考组合：取 (us_n 最大, phi_n 最大) 的那一行，作为“高密度参考”
[~, ref_i] = max(resultTable.us_n * 1e6 + resultTable.phi_n);
ref_best_abs_n = resultTable.best_abs_n(ref_i);

% 以参考 best_abs_n 计算绝对/相对误差
ref_denom = max(1e-12, abs(ref_best_abs_n));
resultTable.abs_err_vs_ref = abs(resultTable.best_abs_n - ref_best_abs_n);
resultTable.rel_err_vs_ref = resultTable.abs_err_vs_ref ./ ref_denom;
resultTable.is_within_rel_tol = resultTable.rel_err_vs_ref <= rel_tol;

recommendation = struct();
recommendation.ref_row = ref_i;
recommendation.ref_best_abs_n = ref_best_abs_n;
recommendation.rel_tol = rel_tol;

% 推荐策略：在 rel_tol 误差阈值内，选择耗时最短且有收敛解的组合
eligible = resultTable.is_within_rel_tol & isfinite(resultTable.best_abs_n) & resultTable.num_converged > 0;
if any(eligible)
    eligibleRows = resultTable(eligible, :);
    [~, k] = min(eligibleRows.elapsed_s);
    recommendation.us_n = eligibleRows.us_n(k);
    recommendation.phi_n = eligibleRows.phi_n(k);
    recommendation.elapsed_s = eligibleRows.elapsed_s(k);
    recommendation.best_abs_n = eligibleRows.best_abs_n(k);
    recommendation.rel_err_vs_ref = eligibleRows.rel_err_vs_ref(k);
else
    recommendation.us_n = NaN;
    recommendation.phi_n = NaN;
    recommendation.elapsed_s = NaN;
    recommendation.best_abs_n = NaN;
    recommendation.rel_err_vs_ref = NaN;
end
end

function stats = i_run_one(us_array, phi_s_scan, P0, n_vec, worm_func, options, theta_init, residual_tol)
%I_RUN_ONE 对固定的 (u_s 扫描网格, phi_s 扫描网格) 执行全量求交扫描并统计
stats = struct();
stats.num_converged = 0;
stats.best_abs_n = 0;
stats.best_n = NaN;
stats.best_us = NaN;
stats.best_phi = NaN;
stats.best_theta = NaN;
stats.best_t = NaN;
stats.best_resnorm = inf;

resnorms = [];

for i = 1:length(us_array)
    us_val = us_array(i);
    for j = 1:length(phi_s_scan)
        phi_val = phi_s_scan(j);

        % 求解非线性方程组（3 方程 3 未知）：
        %   P0 + n*n_vec = worm_func(phi_val, theta_s, us_val, t)
        % 未知向量 vars = [n, t, theta_s]
        fun = @(vars) (P0 + vars(1) * n_vec) - worm_func(phi_val, vars(3), us_val, vars(2));
        init_guess = [0, 0, theta_init];
        [sol, fval, exitflag] = fsolve(fun, init_guess, options);
        resnorm = norm(fval);

        % 收敛判据：求解器成功 + 残差足够小
        if exitflag > 0 && resnorm < residual_tol
            stats.num_converged = stats.num_converged + 1;
            resnorms(end+1, 1) = resnorm; %#ok<AGROW>

            n_val = sol(1);
            t_sol = sol(2);
            theta_sol = sol(3);

            % 以 |n| 为“偏差量大小”的评估指标，记录最大 |n|
            if n_val  > stats.best_abs_n
                stats.best_abs_n = abs(n_val);
                stats.best_n = n_val;
                stats.best_us = us_val;
                stats.best_phi = phi_val;
                stats.best_theta = theta_sol;
                stats.best_t = t_sol;
                stats.best_resnorm = resnorm;
            end
        end
    end
end

if isempty(resnorms)
    stats.best_abs_n = NaN;
    stats.mean_resnorm = NaN;
    stats.max_resnorm = NaN;
else
    stats.mean_resnorm = mean(resnorms);
    stats.max_resnorm = max(resnorms);
end
end
