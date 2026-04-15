function [pts_resampled,yz_grid_points] = resample_yz_grid(pts, grid_step, resample_y_max, resample_y_min, resample_z_max, resample_z_min)
%% resample_yz_grid
% 🔹 在实际坐标空间中对点集进行 y-z 网格重采样，x 坐标保留原值。
%   对于每个输入点，找到其最近的 y-z 网格交点并将其 y,z 替换为该交点坐标。
%   同一个网格位置只保留一个点，以提升分布均匀性。
%
% ✅ 输入：
%   - pts        : 3xN 原始点集
%   - grid_step  : y/z 方向的采样间隔（单位：mm）
%
% ✅ 输出：
%   - pts_resampled : 3xM 重采样后的点集

    y = pts(2, :);
    z = pts(3, :);
    x = pts(1, :);

    % 获取 y/z 范围并生成网格坐标
    y_min = resample_y_min; y_max = resample_y_max;
    z_min = resample_z_min; z_max = resample_z_max;

    y_grid = y_min:grid_step:y_max;
    z_grid = z_min:grid_step:z_max;

    % 构造 y-z 网格点集合（网格中心）
    [Yg, Zg] = meshgrid(y_grid, z_grid);
    yz_grid_points = [Yg(:), Zg(:)]';  % 2 x M 网格点集合
    

        for i = 1:length(x)
            % 当前点的 y-z 坐标
            yz_pt = [y(i); z(i)];
    
            % 计算到所有网格点的欧氏距离并取最小
            diffs = yz_grid_points - yz_pt;
            dists = vecnorm(diffs);
            [~, min_idx] = min(dists);
            y_snap = yz_grid_points(1, min_idx);
            z_snap = yz_grid_points(2, min_idx);
            y(i) = y_snap;
            z(i) = z_snap;
        end
        pts_resampled = [x;y;z];
end