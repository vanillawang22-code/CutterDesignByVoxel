function grid_points = GenerateGridPointsYZ_TLBound(y_min, y_max, num_y, z_upper, num_z, tl_points, d_ratio)
%GENERATEGRIDPOINTSYZ_TLBOUND 基于过渡线 TL 作为下界生成 YZ 网格点
%
% 功能:
%   在面齿轮 YZ 平面上生成 M 个目标网格点，其中 Z 方向下界由过渡线 TL 决定：
%     - 从输入表 tl_points 中筛选 zone=="TL" 的点，得到 TL 在 YZ 平面的离散点集
%     - 以 y -> z_TL(y) 的形式构造下界函数（对重复 y 取最小 z，再对 y 线性插值）
%     - 对每个离散 y_i，在 [z_lower(y_i)+dz_margin, z_upper] 上均匀离散 num_z 个点
%
% 输入:
%   y_min, y_max : 网格 Y 范围
%   num_y        : Y 方向离散个数
%   z_upper      : Z 方向上界（常用为齿面点云的上边界减去一定 margin）
%   num_z        : Z 方向离散个数
%   tl_points    : table，至少包含字段 zone, y, z，其中 zone 需包含 "TL"
%   dz_margin    : (可选) 下界裕量，最终 z_lower = z_TL(y) + dz_margin，避免采样到边界线上
%
% 输出:
%   grid_points  : [M x 2] 矩阵，M = num_y*num_z，每行一个点 [y_p, z_p]
%
% 备注:
%   - 若 TL 的 y 存在重复值，本函数对同一 y 下的多个 TL 点取最小 z 作为下界。
%   - 插值使用 extrap 允许在 [y_min,y_max] 略超出 TL 点集范围时仍能给出下界估计。

if nargin < 7 || isempty(d_ratio)
    d_ratio = 0;
end

% 1) 从输入表中筛选 TL 点并提取 (y,z)
zone = tl_points.zone;
if iscell(zone) || isstring(zone) || ischar(zone)
    zone_s = string(zone);
else
    zone_s = string(zone);
end

mask = zone_s == "TL";
tl_y = double(tl_points.y(mask));
tl_z = double(tl_points.z(mask));

% 2) 清理非法点
valid = isfinite(tl_y) & isfinite(tl_z);
tl_y = tl_y(valid);
tl_z = tl_z(valid);

if isempty(tl_y)
    error('TL 点为空：请确认 tl_points.zone 中存在 "TL"。');
end

% 3) 构造 z_lower(y)：按 y 排序，对重复 y 取最小 z，再做线性插值
[tl_y_sorted, order] = sort(tl_y(:));
tl_z_sorted = tl_z(order);

dup_mask = abs(diff(tl_y_sorted)) < 1e-12;
if any(dup_mask)
    dup_y = unique(tl_y_sorted([false; dup_mask]));
    error('TL 点的 y 存在重复值（示例: %.6f），请先保证 TL 曲线在 y->z 上单值。', dup_y(1));
end

tl_y_unique = tl_y_sorted;
tl_z_min = tl_z_sorted;

% 4) 生成 Y 方向离散点，并对每个 y 生成对应的 Z 方向离散点
y_array = linspace(y_min, y_max, num_y);
z_upper = double(z_upper);

grid_points = zeros(num_y * num_z, 2);
k = 0;
for iy = 1:numel(y_array)
    yv = double(y_array(iy));
    z_low = interp1(tl_y_unique, tl_z_min, yv, 'linear', 'extrap');
    delta_z = z_upper - z_low;
    z_1 = z_low + d_ratio * delta_z; z_2 = z_upper - d_ratio * delta_z;
    z_array = linspace(z_1, z_2, num_z);
    for iz = 1:numel(z_array)
        k = k + 1;
        grid_points(k, :) = [yv, double(z_array(iz))];
    end
end
end
