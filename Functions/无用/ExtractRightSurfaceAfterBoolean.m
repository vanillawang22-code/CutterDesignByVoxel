function all_right_edges = ExtractRightSurfaceAfterBoolean(GearBody, interp_res, show_plot, use_new_figure)
% ExtractRightSurfaceAfterBoolean
% 提取布尔运算后齿体的右表面轮廓线点（右边缘）
%
% 实现原理：
% 本函数通过对齿体点云按 Z 坐标分层，在每一层中执行如下操作：
%   1）对该层进行散点插值（构建连续表面）；
%   2）在插值表面中提取每一行中 X 最大的点，即该层右边界点；
%   3）对这些点根据 Y 坐标排序，并利用角度变化判断并剔除“折返段”；
%   4）最终合并所有层的清洗后右边缘点，得到布尔后齿体的右表面线。
% 
% 总结逻辑流程图：
% GearBody 点云
%   │
%   ├─ 按 Z 值分层
%   │    └─ 每层：
%   │        ├─ 插值拟合曲面 F(x,y)=z
%   │        ├─ 网格插值得到 Zq
%   │        ├─ 每行找最右侧点（X 最大）
%   │        └─ 去除折返，提取有效轮廓线
%   ↓
% 拼接全部层的边界点 → all_right_edges
%
% 输入参数：
%   GearBody         - N×3 的齿体点云数据（布尔运算后）
%   interp_res       - 每层插值精度（默认200），控制拟合细致程度
%   show_plot        - 是否绘制右边界点图像（true/false，默认 false）
%   use_new_figure   - 是否使用新的 figure 绘图窗口（true/false，默认 false）
%
% 输出参数：
%   all_right_edges  - 所有层拼接后的右边缘点（M×3）

    % === 参数默认值处理 ===
    if nargin < 2 || isempty(interp_res)
        interp_res = 200;
    end
    if nargin < 3
        show_plot = false;
    end
    if nargin < 4
        use_new_figure = false;
    end

    % === 初始化 ===
    z_vals = unique(round(GearBody(:,3), 4));  % 以 Z 值为层
    all_right_edges = [];

    % === 分层处理每个 Z 平面 ===
    for zi = 1:length(z_vals)
        z_val = z_vals(zi);
        layer_mask = abs(GearBody(:,3) - z_val) < 1e-4;
        layer_pts = GearBody(layer_mask, :);

        if size(layer_pts,1) < 5
            continue;  % 点数太少跳过
        end

        x = layer_pts(:,1);
        y = layer_pts(:,2);
        z = layer_pts(:,3);

        % === 插值拟合表面 ===
        F = scatteredInterpolant(x, y, z, 'natural', 'none');
        xq = linspace(min(x)-eps, max(x)+eps, interp_res);
        yq = linspace(min(y)-eps, max(y)+eps, interp_res);
        [Xq, Yq] = meshgrid(xq, yq);
        Zq = F(Xq, Yq);  % 插值结果

        % === 每行提取最大 X 处有效点 ===
        right_edge_pts = [];
        for i = 1:size(Zq,1)
            z_row = Zq(i,:);
            x_row = Xq(i,:);
            y_val = Yq(i,1);

            valid_idx = find(~isnan(z_row));
            if ~isempty(valid_idx)
                [~, max_idx] = max(x_row(valid_idx));
                max_col = valid_idx(max_idx);
                pt = [Xq(i, max_col), y_val, Zq(i, max_col)];
                right_edge_pts = [right_edge_pts; pt];
            end
        end

        % === 清洗：剔除角度突变前的折返段 ===
        if size(right_edge_pts,1) >= 3
            [~, sort_idx] = sort(right_edge_pts(:,2));
            pts_sorted = right_edge_pts(sort_idx, :);
            vecs = diff(pts_sorted(:,1:2));
            angles = atan2d(vecs(:,2), vecs(:,1));
            angle_diff = abs(diff(angles));
            idx = find(angle_diff > 40, 1);  % 判定折返处
            if isempty(idx)
                cleaned = pts_sorted;
            else
                cleaned = pts_sorted(idx+1:end, :);
            end
            all_right_edges = [all_right_edges; cleaned];
        end
    end

    % === 可视化部分（由开关控制） ===
    if show_plot && ~isempty(all_right_edges)
        if use_new_figure
            figure;
        end
        plot3(all_right_edges(:,1), all_right_edges(:,2), all_right_edges(:,3), 'k.-');
        title('所有z层清洗后的右边界点');
        xlabel('X'); ylabel('Y'); zlabel('Z');
        axis equal; grid on; view(3);
    end
end
