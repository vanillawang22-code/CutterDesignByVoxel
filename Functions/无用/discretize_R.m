function [R_values, r_step] = discretize_R(R_min, R_max, r_count)
% 功能：将区间 [R_min, R_max] 均匀划分为 r_count 段
% 返回：R_values 为所有离散点，r_step 为每段长度
% linspace(a, b, N)：生成 N 个等间距点，包括 a 和 b
% 若分成 r_count 段，则需要 r_count + 1 个点
% r_step 是每段的长度，所有段长度一致

    % 检查输入合法性
    if r_count <= 0 || R_min >= R_max
        error('请确保 R_max > R_min 且 r_count > 0');
    end

    % 计算每段长度
    r_step = (R_max - R_min) / r_count;

    % 生成离散点
    R_values = linspace(R_min, R_max, r_count + 1);
end
