function cleaned_gear_body = ExtractRightSurface_Robust(GearBody, options)
% ExtractRightSurface_Robust (v2.1 - Single-threaded)
% 使用RANSAC算法稳健地提取并清理布尔运算后齿体的右表面。
%
% 实现原理：
% 本函数利用点云数据中固有的Z平面分层结构。在每一层中，它应用RANSAC
% 算法来识别并拟合出右边界的真实趋势线，从而忽略离群点和局部几何缺陷。
%   1) 从 GearBody 中提取所有唯一的 Z 坐标值，作为处理的“层”。
%   2) 在每一层中：
%      a) 选取 X 坐标较大的一部分点作为边界“候选点”。
%      b) 应用RANSAC算法，从充满噪声的候选点中稳健地拟合出一条直线，
%         这条直线代表了该层边界的“主趋势”。
%      c) 使用这条趋势线作为切割边界，剔除所有位于其右侧的原始点。
%   3) 合并所有层经过清理后的点，得到一个边界清晰、无离群点的齿体表面。
%
% 输入参数：
%   GearBody       - N×3 的齿体点云数据（必须是按Z分层生成的）。
%   options        - 一个包含算法参数的结构体 (struct)，可选。
%       .candidate_ratio  (默认 0.3):  每层选取 X 最大的点作为候选点的比例。
%       .ransac_iterations(默认 100):  RANSAC 迭代次数 T。
%       .distance_threshold (默认 0.1): RANSAC 判断内点的距离阈值 D。
%       .show_plot        (默认 false): 是否绘制诊断图。
%
% 输出参数：
%   cleaned_gear_body - 清理后的齿体点云 (M×3)。

    % === 参数处理 ===
    if nargin < 2, options = struct(); end
    
    % 从 options 结构体中获取参数，或使用默认值
    candidate_ratio   = get_opt(options, 'candidate_ratio', 0.3);
    ransac_iterations = get_opt(options, 'ransac_iterations', 100);
    distance_threshold= get_opt(options, 'distance_threshold', 0.1); 
    show_plot         = get_opt(options, 'show_plot', false);
    
    % === 初始化 & 分层逻辑 ===
    z_vals = unique(round(GearBody(:,3), 4)); % 直接从数据中提取唯一的Z层
    
    cleaned_points_cell = cell(length(z_vals), 1);

    if show_plot
        figure;
        subplot(1,2,1);
        plot3(GearBody(:,1), GearBody(:,2), GearBody(:,3), 'r.', 'MarkerSize', 2);
        title('原始点云');
        xlabel('X'); ylabel('Y'); zlabel('Z');
        axis equal; grid on; hold on;
    end

    % === 按Z值逐层处理 (使用标准 for 循环) ===
    for i = 1:length(z_vals)
        z_val = z_vals(i);
        
        % 使用微小容差来精确匹配当前层的点
        layer_mask = abs(GearBody(:,3) - z_val) < 1e-5;
        layer_pts = GearBody(layer_mask, :);
        
        if size(layer_pts, 1) < 10
            cleaned_points_cell{i} = layer_pts;
            continue;
        end
        
        x = layer_pts(:,1);
        y = layer_pts(:,2);
        
        % --- 步骤 1: 筛选候选点 ---
        num_candidates = max(10, floor(length(x) * candidate_ratio));
        [~, sort_idx] = sort(x, 'descend');
        candidate_indices = sort_idx(1:min(num_candidates, length(x)));
        candidates = layer_pts(candidate_indices, 1:2); % 只取 X,Y
        
        % --- 步骤 2: RANSAC 稳健拟合 ---
        best_inlier_count = 0;
        best_model = [];
        
        for k = 1:ransac_iterations
            % a) 随机选2个点
            if size(candidates, 1) < 2, break; end 
            sample_indices = randperm(size(candidates, 1), 2);
            sample_pts = candidates(sample_indices, :);
            
            % 拟合直线: x = p(1)*y + p(2)，因为线近似垂直，拟合x(y)更稳定
            p = polyfit(sample_pts(:,2), sample_pts(:,1), 1);
            
            % b) 计算所有候选点到该直线的水平距离
            x_est = polyval(p, candidates(:,2));
            distances = abs(x_est - candidates(:,1));
            
            % c) 统计内点
            inlier_indices = find(distances < distance_threshold);
            inlier_count = length(inlier_indices);
            
            % d) 更新最佳模型
            if inlier_count > best_inlier_count
                best_inlier_count = inlier_count;
                best_model = p;
            end
        end
        
        % --- 步骤 3: 使用内点进行最终拟合 ---
        if ~isempty(best_model) && best_inlier_count > 5
            x_est = polyval(best_model, candidates(:,2));
            distances = abs(x_est - candidates(:,1));
            final_inlier_indices = find(distances < distance_threshold);
            final_inliers = candidates(final_inlier_indices, :);
            
            % 使用所有找到的内点进行一次精确拟合
            final_model = polyfit(final_inliers(:,2), final_inliers(:,1), 1);

            % --- 步骤 4: 筛选原始层数据 ---
            x_boundary = polyval(final_model, y);
            % 保留所有在边界左侧的点（加上一个小的容差避免误删边界点）
            keep_mask = x <= (x_boundary + 1e-4); 
            cleaned_points_cell{i} = layer_pts(keep_mask, :);
        else
            % 如果RANSAC失败（点太少或太分散），保留原始点
            cleaned_points_cell{i} = layer_pts;
        end
    end
    
    cleaned_gear_body = cat(1, cleaned_points_cell{:});

    % === 可视化部分 ===
    if show_plot
        subplot(1,2,2);
        plot3(cleaned_gear_body(:,1), cleaned_gear_body(:,2), cleaned_gear_body(:,3), 'b.', 'MarkerSize', 2);
        title('RANSAC 清理后点云');
        xlabel('X'); ylabel('Y'); zlabel('Z');
        axis equal; grid on; hold on;
        linkprop([subplot(1,2,1), subplot(1,2,2)], {'CameraPosition', 'CameraUpVector'});
    end
end

% 辅助函数，用于安全地获取 options 里的字段
function val = get_opt(opts, field, default)
    if isfield(opts, field)
        val = opts.(field);
    else
        val = default;
    end
end
