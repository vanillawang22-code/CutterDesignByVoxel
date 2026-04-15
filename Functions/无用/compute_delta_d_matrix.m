function delta_d_matrix = compute_delta_d_matrix(GearBody_original, GearBody_final, yz_grid_points)
%% compute_delta_d_map_exact
% 🔹 针对每个 (y,z) 点，计算布尔运算前后的最大 x 差值 δd。
%
% ✅ 输入：
%   - GearBody_original : 3xN 原始齿体点
%   - GearBody_final    : 3xN 布尔运算后的齿体点
%   - yz_grid_points    : 2xK 网格点坐标集合（每列为一个 (y,z)）
%
% ✅ 输出：
%   - delta_d_matrix : 3xK 矩阵，每列为 [y; z; δd]

    K = size(yz_grid_points, 2);
    matrix = NaN(3,K);

    % 拆分坐标
    x_ori = GearBody_original(1, :);
    y_ori = GearBody_original(2, :);
    z_ori = GearBody_original(3, :);

    x_fin = GearBody_final(1, :);
    y_fin = GearBody_final(2, :);
    z_fin = GearBody_final(3, :);

    for i = 1:K
        y0 = yz_grid_points(1, i); matrix(2,i) = y0;
        z0 = yz_grid_points(2, i); matrix(3,i) = z0;
    
        tol = 1e-5;
        idx_ori = (abs(y_ori - y0) < tol) & (abs(z_ori - z0) < tol);
        idx_fin = (abs(y_fin - y0) < tol) & (abs(z_fin - z0) < tol);
        if any(idx_ori) && any(idx_fin)
            x_max_ori = max(x_ori(idx_ori));
            x_max_fin = max(x_fin(idx_fin));
            matrix(1,i) = x_max_ori - x_max_fin;
        end
    end
    delta_d_matrix = matrix;
end
