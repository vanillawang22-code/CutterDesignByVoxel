function [z_vals ,cleaned_gear_body] = CleanRightSurface_RansacLineMethod(GearBody, options)
% CleanRightSurface_RansacPolyMethod (v7)
% 采用 RANSAC 稳健拟合 N 阶多项式曲线模型，并重投影生成完美边界。
%
% 实现原理：
% 边界可能是曲线，
% 因此将RANSAC框架中的模型从"直线"升级为"N阶多项式"。
%   1. 提取原始边界点。
%   2. 对每个Z层，使用RANSAC算法从混杂的边界点中稳健地拟合出一条
%      N阶多项式曲线模型。
%   3. 抛弃所有原始边界点，利用拟合出的曲线模型，在原始的Y轴范围
%      内重投影，生成一条完美的、光滑的曲线边界。
%
% 输入参数:
%   GearBody - N×3 的齿体点云数据。
%   options  - 一个包含算法参数的结构体 (struct)，可选。
%     .y_resolution (默认 200):     单层内沿Y轴的采样密度。
%     .poly_degree (默认 2):        拟合多项式的阶数。1=直线, 2=抛物线, 3=三次曲线。
%     .ransac_dist_thresh (默认 0.1): RANSAC判断内点的距离阈值。
%     .ransac_max_iter (默认 2000): RANSAC最大迭代次数。
%     .show_plot (默认 false):      是否绘制诊断图。
%     .top_anchor_ratio (默认 0.25): Y轴最大点的锚点比例。
%     .bottom_anchor_ratio (默认 0.25): Y轴最小点的锚点比例。


% 输出参数:
%   cleaned_gear_body - 清理后的右侧表面点云 (M×3)。

%% 更新日志
% v8 修正（20250828）: 调用数值稳定的 fit_poly_ransac_stable 函数
%          并在重投影时使用 mu 参数，以解决高阶拟合的“病态”问题。

% v9 修正（20250828）: 解决了标准RANSAC会被局部、密集的错误区域(如凹陷)带偏的问题。
%   1. 将边界点沿Y轴分为“顶部锚点区”、“底部锚点区”和“中间区”。
%   2. 在RANSAC迭代时，强制从顶部和底部锚点区进行采样，确保
%      生成的候选模型始终被可靠的两端数据所约束。
%   3. 这使得模型能够抵抗中间区域的大规模偏差，生成全局最优的光滑曲线。
%  .anchor_ratio (默认 0.25):    定义锚点区的比例。例如0.25代表Y轴最高25%和最低25%的点被视为锚点。
                              

% v10 修正（20250829）: 允许独立设置顶部和底部的锚点区域比例
%   1. 拆分 anchor_ratio 为 top_anchor_ratio 和 bottom_anchor_ratio。
%   2. RANSAC抽样时，从这两个可能大小不同的“可信区域”中强制采样，
%      确保模型被最可靠的数据部分牢固约束。
%   3. 这使其能够应对各种不对称的噪声或数据缺失情况。
%   新增输入参数： .top_anchor_ratio 、  .bottom_anchor_ratio


% === 参数处理 ===
    if nargin < 2, options = struct(); end
    opts_proc.y_resolution = get_opt(options, 'y_resolution', 200);
    opts_proc.poly_degree = get_opt(options, 'poly_degree', 3);
    opts_proc.dist_thresh = get_opt(options, 'ransac_dist_thresh', 0.1);
    opts_proc.max_iter = get_opt(options, 'ransac_max_iter', 3000);
    % **核心参数更新**
    opts_proc.top_anchor_ratio = get_opt(options, 'top_anchor_ratio', 0.25); 
    opts_proc.bottom_anchor_ratio = get_opt(options, 'bottom_anchor_ratio', 0.25);
    show_plot = get_opt(options, 'show_plot', false);
    
    % --- 主逻辑与v9相同, 仅替换调用的RANSAC函数 ---
    z_vals = unique(round(GearBody(:,3), 4));
    cleaned_points_cell = cell(length(z_vals), 1);
    plot_done = false;
    % count_discard_raw = 0;
    % count_discard_boundary = 0;

    for i = 1:length(z_vals)
        z_val = z_vals(i);
        layer_mask = abs(GearBody(:,3) - z_val) < 1e-4;% 容差不能太小
        layer_pts_3d = GearBody(layer_mask, :);

        if size(layer_pts_3d, 1) < 10 
            % count_discard_raw = count_discard_raw + 1;
            fprintf('Z = %.4f 被丢弃: 原始点过少 (%d个点)\n', z_val, size(layer_pts_3d, 1));
            continue; 
        end

        layer_pts_2d = layer_pts_3d(:, 1:2);
        raw_boundary_pts = get_raw_boundary(layer_pts_2d, opts_proc);

        if size(raw_boundary_pts, 1) < opts_proc.poly_degree + 1  
            % count_discard_boundary = count_discard_boundary + 1; 
            fprintf('Z = %.4f 被丢弃: 边界点不足 (%d个点, 需要 %d个)\n', ...
                               z_val, size(raw_boundary_pts, 1), opts_proc.poly_degree + 1);
            continue; 
        end
 
        % 步骤 2: 调用最终的引导式RANSAC拟合函数
        [best_coeffs, best_mu, inlier_indices] = fit_poly_ransac_guided_v10(raw_boundary_pts, ...
            opts_proc.poly_degree, opts_proc.max_iter, opts_proc.dist_thresh, ...
            opts_proc.top_anchor_ratio, opts_proc.bottom_anchor_ratio);
        
        % [best_coeffs, best_mu, inlier_indices] = fit_poly_ransac_stable(raw_boundary_pts, ...
        %     opts_proc.poly_degree, opts_proc.max_iter, opts_proc.dist_thresh);% (来自v8)：标准RANSAC算法的数值稳定实现

        if isempty(best_coeffs), continue; end
 
        % --- 步骤3, 存储, 绘图逻辑 (与v9完全相同) ---
        y_coords_raw = raw_boundary_pts(:, 2);
        min_y = min(y_coords_raw); max_y = max(y_coords_raw);
        new_y_coords = linspace(min_y, max_y, size(raw_boundary_pts, 1))';
        new_x_coords = polyval(best_coeffs, new_y_coords, [], best_mu);
        reprojected_boundary_2d = [new_x_coords, new_y_coords];
        num_new_pts = size(reprojected_boundary_2d, 1);
        cleaned_points_cell{i} = [reprojected_boundary_2d, repmat(z_val, num_new_pts, 1)];
        if show_plot && ~plot_done 
             figure('Name', ['Z = ', num2str(z_val), ' Guided RANSAC (v10)']);
             plot(layer_pts_2d(:,1), layer_pts_2d(:,2), '.', 'Color', [0.7 0.7 1], 'DisplayName', '该层所有点'); hold on;
             plot(raw_boundary_pts(:,1), raw_boundary_pts(:,2), 'ko', 'MarkerSize', 5, 'DisplayName', '原始边界');
             inlier_pts = raw_boundary_pts(inlier_indices, :);
             plot(inlier_pts(:,1), inlier_pts(:,2), 'g.', 'MarkerSize', 15, 'DisplayName', 'RANSAC 内点');
             plot(reprojected_boundary_2d(:,1), reprojected_boundary_2d(:,2), 'r-', 'LineWidth', 2, 'DisplayName', '最终拟合曲线');
             legend_text1 = sprintf('阶数: %d, 顶部锚点: %.2f', opts_proc.poly_degree, opts_proc.top_anchor_ratio);
             legend_text2 = sprintf('底部锚点: %.2f', opts_proc.bottom_anchor_ratio);
             title({['Z = ', num2str(z_val), ' (非对称引导式 RANSAC)'], legend_text1, legend_text2});
             xlabel('X'); ylabel('Y'); legend('show'); axis equal; grid on;
             plot_done = true;
        end
    end
    cleaned_gear_body = cat(1, cleaned_points_cell{:});
end
 
 
% ====== 最终版引导式RANSAC核心辅助函数 ======
function [best_coeffs, best_mu, best_inliers_indices] = ...
    fit_poly_ransac_guided_v10(points, poly_degree, max_iter, dist_thresh, top_anchor_ratio, bottom_anchor_ratio)
 
% fit_poly_ransac_guided: 采用引导式抽样的RANSAC算法，稳健拟合多项式。
% 这是算法库的核心，它通过在数据的“可信区域”（锚点区）强制采样，
% 来避免模型被局部的、密集的异常数据（如凹陷）所误导。
%
% 输入 (Parameters):
%   points              - [N x 2] 的点集，其中第一列是X，第二列是Y。
%   poly_degree         - 要拟合的多项式的阶数 n (x = p1*y^n + ... + pn*y + p(n+1))。
%   max_iter            - RANSAC算法的最大迭代次数。
%   dist_thresh         - 内点判断阈值。点到模型的水平距离小于此值则为内点。
%   top_anchor_ratio    - Y轴坐标值最高的点中，用作顶部“锚点”的比例 (0 to 1)。
%   bottom_anchor_ratio - Y轴坐标值最低的点中，用作底部“锚点”的比例 (0 to 1)。
%
% 输出 (Returns):
%   best_coeffs         - 最佳拟合多项式的系数 (用于中心化和缩放后的数据)。
%   best_mu             - 用于中心化和缩放的参数 [mean(y), std(y)]。
%   best_inliers_indices- 最终模型对应的内点在原始 points 数组中的索引。


    num_pts = size(points, 1);
    sample_size = poly_degree + 1;
    if num_pts < sample_size, best_coeffs=[]; best_mu=[]; best_inliers_indices=[]; return; end
 
    % 1. 按Y值排序并划分非对称锚点区
    [~, sort_idx] = sort(points(:,2));
    sorted_points = points(sort_idx, :);
    
    top_anchor_size = floor(num_pts * top_anchor_ratio);
    bottom_anchor_size = floor(num_pts * bottom_anchor_ratio);
 
    % 定义每个区域的采样数量
    num_from_anchors = floor(poly_degree / 2); % e.g., for deg 3 or 4, this is 1 or 2
    num_from_top = num_from_anchors;
    num_from_bottom = num_from_anchors;
    num_from_random = sample_size - num_from_top - num_from_bottom;
 
    % 稳健性检查：确保每个锚点区都足够大以提供样本
    if top_anchor_size < num_from_top || bottom_anchor_size < num_from_bottom
        % 如果任一锚点区太小，则退化为标准稳定 RANSAC
        warning('锚点区太小，退化为标准RANSAC。请考虑减小阶数或增加锚点比例。');
        [best_coeffs, best_mu, best_inliers_indices] = ...
            fit_poly_ransac_stable(points, poly_degree, max_iter, dist_thresh);
        return;
    end
    
    bottom_anchor_indices = 1:bottom_anchor_size;
    top_anchor_indices = (num_pts - top_anchor_size + 1):num_pts;
 
    best_inlier_count = 0; best_coeffs = []; best_mu = []; best_inliers_indices = [];
    mu_all = [mean(points(:,2)), std(points(:,2))];
 
    for i = 1:max_iter
        % 2. 从非对称锚点区引导抽样
        top_samples_idx = top_anchor_indices(randperm(top_anchor_size, num_from_top));
        bottom_samples_idx = bottom_anchor_indices(randperm(bottom_anchor_size, num_from_bottom));
        
        remaining_indices_pool = 1:num_pts;
        remaining_indices_pool([top_samples_idx, bottom_samples_idx]) = [];
        random_samples_idx = remaining_indices_pool(randperm(length(remaining_indices_pool), num_from_random));
        
        final_sample_indices = [top_samples_idx, bottom_samples_idx, random_samples_idx];
        sample_pts = sorted_points(final_sample_indices, :);
 
        % --- 后续步骤与 v8/v9 的 stable 版本相同 ---
        [current_coeffs, ~, current_mu] = polyfit(sample_pts(:,2), sample_pts(:,1), poly_degree);
        if current_mu(2) < 1e-6, continue; end
        x_predicted = polyval(current_coeffs, points(:,2), [], current_mu);
        dists = abs(points(:,1) - x_predicted);
        inlier_indices = find(dists < dist_thresh);
        inlier_count = length(inlier_indices);
 
        if inlier_count > best_inlier_count
            best_inlier_count = inlier_count;
            best_inliers_indices = inlier_indices;
            inlier_pts = points(inlier_indices, :);
            if size(inlier_pts, 1) > sample_size
                [best_coeffs, ~, best_mu] = polyfit(inlier_pts(:,2), inlier_pts(:,1), poly_degree);
                if best_mu(2) < 1e-6, best_mu = mu_all; end
            else
                best_coeffs = current_coeffs; best_mu = current_mu;
            end
        end
    end
end
 
% --- 依赖的辅助函数 ---
% fit_poly_ransac_stable (来自v8)：标准RANSAC算法的数值稳定实现。
% 当引导式抽样无法进行时（例如锚点区太小），算法会退化到此函数。
% 它采用完全随机的抽样，但保留了中心化和缩放来避免数值问题。
    
% get_opt: 一个安全的函数，用于从 options 结构体中获取字段值。
% 如果该字段不存在，则返回一个预设的默认值。
% 这避免了因缺少可选参数而导致的程序崩溃。

% get_raw_boundary: 从一个2D点云层中提取右侧的原始边界点。
% 方法：沿Y轴将点云切成多个水平“箱子”(bins)，在每个箱子中找到X坐标
% 最大的那个点，作为该高度的边界点。
%
% 输入:
%   layer_pts - [M x 2] 的该层所有点。
%   options   - 包含 y_resolution 的结构体。
%
% 输出:
%   raw_boundary_pts - [K x 2] 的边界点集, K <= y_resolution。

function val = get_opt(opts, field, default)
    if isfield(opts, field), val = opts.(field); else, val = default; end
end
function raw_boundary_pts = get_raw_boundary(layer_pts, options)
    y_resolution = options.y_resolution;
    x = layer_pts(:,1); y = layer_pts(:,2);
    min_y = min(y); max_y = max(y);
    y_bins = linspace(min_y, max_y, y_resolution);
    bin_width = (max_y - min_y) / y_resolution;
    raw_boundary_pts = zeros(y_resolution, 2); valid_bins = 0;
    for i = 1:y_resolution
        y_center = y_bins(i);
        bin_mask = (y >= y_center - bin_width/2) & (y < y_center + bin_width/2);
        if any(bin_mask)
            points_in_bin = layer_pts(bin_mask, :);
            [~, max_idx] = max(points_in_bin(:,1));
            valid_bins = valid_bins + 1;
            raw_boundary_pts(valid_bins, :) = points_in_bin(max_idx, :);
        end
    end
    raw_boundary_pts = raw_boundary_pts(1:valid_bins, :);
end
function [best_coeffs, best_mu, best_inliers_indices] = fit_poly_ransac_stable(points, poly_degree, max_iter, dist_thresh)
    num_pts = size(points, 1); sample_size = poly_degree + 1;
    if num_pts < sample_size, best_coeffs=[]; best_mu=[]; best_inliers_indices=[]; return; end
    best_inlier_count = 0; best_coeffs = []; best_mu = []; best_inliers_indices = [];
    mu_all = [mean(points(:,2)), std(points(:,2))];
    for i = 1:max_iter
        indices = randperm(num_pts, sample_size); sample_pts = points(indices, :);
        [current_coeffs, ~, current_mu] = polyfit(sample_pts(:,2), sample_pts(:,1), poly_degree);
        if current_mu(2) < 1e-6, continue; end
        x_predicted = polyval(current_coeffs, points(:,2), [], current_mu);
        dists = abs(points(:,1) - x_predicted);
        inlier_indices = find(dists < dist_thresh); inlier_count = length(inlier_indices);
        if inlier_count > best_inlier_count
            best_inlier_count = inlier_count; best_inliers_indices = inlier_indices;
            inlier_pts = points(inlier_indices, :);
            if size(inlier_pts, 1) > sample_size
                [best_coeffs, ~, best_mu] = polyfit(inlier_pts(:,2), inlier_pts(:,1), poly_degree);
                if best_mu(2) < 1e-6, best_mu = mu_all; end
            else
                best_coeffs = current_coeffs; best_mu = current_mu;
            end
        end
    end
end