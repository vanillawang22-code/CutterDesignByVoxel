function [Modi_map, y_vec, z_vec, Y_grid, Z_grid, stats, F_processed] = CalculateModificationMap(P , pts_processed, grid_resolution)
% CalculateModificationMap: 计算两个点云之间的齿面变动，并生成图。
%
% 输入:
%   pts_processed   - 加工后齿面点云 [3xN 或 Nx3]
%   grid_resolution - 网格密度 [Ny, Nz]
%
% 输出:
%   E_map           - 误差矩阵 [Nz x Ny]
%   Y_grid, Z_grid  - 网格坐标
%   stats           - 包含计算耗时等信息的结构体

% 【更新20260331】将z_min、z_max由P.facegear.vd_root、P.facegear.vd_top更改为：
%           P.analysis.fg_resample_z_min、    P.analysis.fg_resample_z_max  

    t_start = tic;

    % 确保点云格式为 N x 3
    if size(pts_processed, 1) == 3 && size(pts_processed, 2) ~= 3
        pts_processed = pts_processed.';
    end
    
    % 基于理论齿面创建公共网格
    Ny = grid_resolution(1);
    Nz = grid_resolution(2);
    
    F_theoretical = P.sim.Fz;
    
    y_min = P.analysis.fg_resample_y_min; 
    y_max = P.analysis.fg_resample_y_max;
    z_min = P.analysis.fg_resample_z_min; 
    z_max = P.analysis.fg_resample_z_max;
    y_vec = linspace(y_min, y_max, Ny);
    z_vec = linspace(z_min, z_max, Nz);
    [Y_grid, Z_grid] = meshgrid(y_vec, z_vec);

    % 在公共网格上插值并计算误差
    F_processed = scatteredInterpolant(pts_processed(:,2), pts_processed(:,3), ...
                                       pts_processed(:,1),  'natural', 'none');
    X_theoretical_on_grid = F_theoretical(Y_grid, Z_grid);
    X_processed_on_grid   = F_processed(Y_grid, Z_grid);
    Modi_map = X_processed_on_grid - X_theoretical_on_grid;
    
    % 清除NaN值
    nan_mask = isnan(Modi_map);
    
    % --- 添加的诊断代码 ---
    fprintf('[函数内部诊断] 在清除前发现 %d 个NaN点 (总共 %d 个点)。\n', sum(nan_mask,'all'), numel(Modi_map));
    % --- 诊断代码结束 ---

    Modi_map(nan_mask) = 0;
    
    % 记录统计信息
    stats.time_elapsed_sec = toc(t_start);
    stats.nan_count = sum(nan_mask, 'all');


end
