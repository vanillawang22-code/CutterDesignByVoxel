function coverage_flags = check_yz_coverage(GearBody_original, yz_grid_points, tol)
% 📌 检查 GearBody_original 是否包含所有 yz 网格点（带容差）

    if nargin < 3
        tol = 1e-6; % 默认容差
    end

    y_ori = GearBody_original(2, :);
    z_ori = GearBody_original(3, :);

    K = size(yz_grid_points, 2);
    coverage_flags = false(1, K);  % 初始化布尔标记数组

    for i = 1:K
        y0 = yz_grid_points(1, i);
        z0 = yz_grid_points(2, i);

        idx = (abs(y_ori - y0) < tol) & (abs(z_ori - z0) < tol);
        coverage_flags(i) = any(idx);  % 若至少有一个匹配点，则标记为 true
    end
    count_covered = sum(coverage_flags);
    total_points = numel(coverage_flags);
    count_uncovered = total_points - count_covered;
    fprintf("📊 总网格点数：%d\n", total_points);
    fprintf("✅ 覆盖点数：%d\n", count_covered);
    fprintf("❌ 未覆盖点数：%d\n", count_uncovered);
end
