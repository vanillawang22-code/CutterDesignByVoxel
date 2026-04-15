function all_cut_points_classified = all_cut_points_classification(all_cut_points)
% ALL_CUT_POINTS_CLASSIFICATION 将 all_cut_points 分类整理为带 u_s 和 theta_s_star 的表格格式
% 输入：
%   all_cut_points - 结构体 cell 数组，每个元素含字段：theta_s_star, u_s, delta_cut_Matrix_trans_2 等
% 输出：
%   all_cut_points_classified - 分类整理后的 cell 表格，第一列为 u_s，第一行为 theta_s_star 值，空cut标为 "No cut"

    % 第一步：提取所有 theta_s_star
    theta_list = cellfun(@(s) s.theta_s_star, all_cut_points);

    % 第二步：找出所有唯一的 theta 值，并排序
    unique_theta = unique(theta_list);

    % 第三步：初始化 cell 表格
    max_count = 0;
    theta_groups = cell(1, numel(unique_theta));

    for i = 1:numel(unique_theta)
        this_theta = unique_theta(i);
        idx = find(theta_list == this_theta);
        theta_groups{i} = all_cut_points(idx);
        if numel(idx) > max_count
            max_count = numel(idx);
        end
    end

    % 第四步：生成最终表格，每列是一个theta组，每列下方依次放结构体
    grouped_cells = cell(max_count+1, numel(unique_theta));  % +1 行是用于放theta数值

    for col = 1:numel(unique_theta)
        grouped_cells{1, col} = unique_theta(col);
        structs_in_group = theta_groups{col};
        for row = 1:numel(structs_in_group)
            grouped_cells{row+1, col} = structs_in_group{row};
        end
    end

    % 第五步：添加 u_s 行信息（新开一列）
    [num_rows, num_cols] = size(grouped_cells);
    all_cut_points_classified = cell(num_rows, num_cols + 1);
    all_cut_points_classified(1, 2:end) = grouped_cells(1, :);
    all_cut_points_classified(2:end, 2:end) = grouped_cells(2:end, :);

    all_cut_points_classified{1,1} = 'u_s/theta_s';
    for i = 2:num_rows
        first_struct = grouped_cells{i,2};
        if isstruct(first_struct) && isfield(first_struct, 'u_s')
            all_cut_points_classified{i,1} = first_struct.u_s;
        else
            all_cut_points_classified{i,1} = NaN;
        end
    end

    % 第六步：替换空cut为 "No cut"
    [num_rows, num_cols_total] = size(all_cut_points_classified);
    for row = 2:num_rows
        for col = 2:num_cols_total
            current_struct = all_cut_points_classified{row, col};

            if isstruct(current_struct) && isfield(current_struct, "delta_cut_Matrix_trans_2")
                mat = current_struct.delta_cut_Matrix_trans_2;
                if ~isnumeric(mat) || numel(mat) == 0
                    all_cut_points_classified{row, col} = "No cut";
                end
            end
        end
    end
end
