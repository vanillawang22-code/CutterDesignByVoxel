function pts_sorted = sort_gear_body_by_yzx(pts)
%% sort_gear_body_by_yzx
% 🔹 对齿体点集按 y → z → x 坐标升序排序（稳定排序）

    % 拆分
    x = pts(1, :)';
    y = pts(2, :)';
    z = pts(3, :)';

    % 拼接为 N×3 矩阵
    P = [y, z, x];  % 注意排序顺序：先 y，再 z，再 x

    % 排序（稳定性保证排序顺序）
    [~, idx_sorted] = sortrows(P, [1, 2, 3]);

    % 返回排序后的结果
    pts_sorted = pts(:, idx_sorted);
end
