function [pass_mask, r_abs, rms_fit, d_nn] = validateIntersectionPtsOnPointCloud(intersection_pts, mod_pt_cloud, options)
%VALIDATEINTERSECTIONPTSONPOINTCLOUD 验证法向交点是否落在修形点云齿面上
%
% 功能:
%   对 normalDistanceToPointCloud 求得的 intersection_pts 进行验证。由于修形齿面是点云，
%   不能用“是否恰好落在某个采样点”作为判据（点云稀疏会误判）。本函数采用更合理的验证方式：
%   - 在交点的 YZ 邻域内取 K 个近邻点；
%   - 拟合局部二次曲面 X = f(Y,Z)（点云的局部二阶近似）；
%   - 用交点到该局部拟合面的残差 r_abs 作为主判据；
%   - 同时输出邻域拟合误差 rms_fit 与交点最近邻距离 d_nn 作为参考指标。
%
% 输入:
%   intersection_pts : [N x 3] 矩阵，每行一个交点 [X, Y, Z]（失败点可为 NaN）
%   mod_pt_cloud     : [K x 3] 矩阵，修形后点云 [X, Y, Z]
%   options          : (可选) 结构体，支持字段：
%                     - K_neighbors : YZ 平面 KNN 近邻点数（默认 12，二次曲面拟合至少需要 6）
%                     - rms_factor  : 自适应阈值系数（默认 3）
%                     - abs_tol     : 绝对残差阈值（默认 1e-4）
%                     - max_dist    : 最远近邻距离上限（默认 inf），用于避免外插到无关区域
%
% 输出:
%   pass_mask : [N x 1] logical，是否通过验证
%   r_abs     : [N x 1] 交点到局部拟合面的绝对残差 |X - f(Y,Z)|
%   rms_fit   : [N x 1] 邻域点对局部拟合面的 RMS 拟合误差
%   d_nn      : [N x 1] 交点到点云最近邻点的三维距离（仅作稀疏度/覆盖度参考）
%
% 判据:
%   pass_mask(i) 为 true 当且仅当：
%     r_abs(i) <= max(abs_tol, rms_factor * rms_fit(i))
%
if nargin < 3
    options = struct();
end
if ~isfield(options, 'K_neighbors'), options.K_neighbors = 12; end
if ~isfield(options, 'rms_factor'), options.rms_factor = 3; end
if ~isfield(options, 'abs_tol'), options.abs_tol = 1e-4; end
if ~isfield(options, 'max_dist'), options.max_dist = inf; end

N = size(intersection_pts, 1);
pass_mask = false(N, 1);
r_abs = NaN(N, 1);
rms_fit = NaN(N, 1);
d_nn = NaN(N, 1);

yz_cloud = mod_pt_cloud(:, 2:3);
kd_yz = KDTreeSearcher(yz_cloud);
kd_xyz = KDTreeSearcher(mod_pt_cloud(:, 1:3));

valid_mask = all(~isnan(intersection_pts), 2);
if any(valid_mask)
    [~, d_nn(valid_mask)] = knnsearch(kd_xyz, intersection_pts(valid_mask, :), 'K', 1);
end

for i = 1:N
    P = intersection_pts(i, :);
    if any(isnan(P))
        continue;
    end

    query_yz = P(2:3);
    [nn_idx, nn_d] = knnsearch(kd_yz, query_yz, 'K', options.K_neighbors);
    if max(nn_d) > options.max_dist
        continue;
    end

    nn_pts = mod_pt_cloud(nn_idx, :);
    X_nn = nn_pts(:, 1);
    Y_nn = nn_pts(:, 2);
    Z_nn = nn_pts(:, 3);

    if options.K_neighbors < 6
        continue;
    end

    A = [Y_nn.^2, Z_nn.^2, Y_nn .* Z_nn, Y_nn, Z_nn, ones(options.K_neighbors, 1)];
    coeffs = A \ X_nn;
    c1 = coeffs(1);
    c2 = coeffs(2);
    c3 = coeffs(3);
    c4 = coeffs(4);
    c5 = coeffs(5);
    c6 = coeffs(6);

    X_hat = c1 * P(2).^2 + c2 * P(3).^2 + c3 * P(2) * P(3) + c4 * P(2) + c5 * P(3) + c6;
    r_abs(i) = abs(P(1) - X_hat);

    X_hat_nn = A * coeffs;
    rms_fit(i) = sqrt(mean((X_nn - X_hat_nn) .^ 2));

    pass_mask(i) = r_abs(i) <= max(options.abs_tol, options.rms_factor * rms_fit(i));
end
end
