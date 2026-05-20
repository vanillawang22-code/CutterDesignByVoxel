function [dn_array, quality_flags, intersection_pts] = normalDistanceToPointCloud(unmodified_pts, mod_pt_cloud, options)
% NORMALDISTANCETOPOINTCLOUD 基于修形点云，沿给定网格点的法线求交计算法向距离
%
% 输入参数:
%   unmodified_pts : M x 1 的结构体数组，包含目标网格点的数据。必须包含：
%                    - .P0    : 3x1 向量，标准齿面点坐标 [X; Y; Z]
%                    - .n_vec : 3x1 向量，该点处的单位法向量 [n_X; n_Y; n_Z]
%   mod_pt_cloud   : K x 3 矩阵，修形后面齿轮的完整点云坐标 [X, Y, Z]
%   options        : 算法配置结构体（可选），可包含以下字段：
%                    - .K_neighbors : KNN 搜索的近邻点数 (默认 12)
%                    - .max_iter    : 最大迭代次数 (默认 20)
%                    - .tol         : 收敛容差 (默认 1e-6)
%                    - .max_dist    : 最大容忍距离，防止外插 (默认 2.0)
%
% 输出参数:
%   dn_array      : M x 1 列向量，各网格点的法向距离 s。正值表示沿 n_vec 方向。
%   quality_flags : M x 1 状态码。
%   intersection_pts : M x 3 矩阵，各网格点对应的法向交点坐标 [X, Y, Z]。
%                   1 = 成功收敛；
%                   0 = 未收敛；
%                  -1 = 距离校验失败（邻域点太远，脱离有效范围）；
%                  -2 = 法向与拟合曲面几乎平行，无法可靠求交；
%                  -3 = 预计算点数据无效 (NaN)。

    % 1. 参数初始化与默认值设定
    if nargin < 3
        options = struct();
    end
    if ~isfield(options, 'K_neighbors'), options.K_neighbors = 12; end
    if ~isfield(options, 'max_iter'), options.max_iter = 20; end
    if ~isfield(options, 'tol'), options.tol = 1e-6; end
    if ~isfield(options, 'max_dist'), options.max_dist = 2.0; end
    
    M = length(unmodified_pts);
    dn_array = NaN(M, 1);
    quality_flags = zeros(M, 1);
    intersection_pts = NaN(M, 3);
    
    % 2. 预构建二维 KD 树 (基于 YZ 投影面)
    % 提取修形点云的 Y, Z 坐标
    yz_cloud = mod_pt_cloud(:, 2:3);
    kd_tree = KDTreeSearcher(yz_cloud);
    
    % 3. 逐点求解循环
    for idx_p = 1:M
        P0 = unmodified_pts(idx_p).P0(:);
        n_vec = unmodified_pts(idx_p).n_vec(:);
        
        % 有效性检查：若预计算失败导致 P0 或 n_vec 包含 NaN
        if any(isnan(P0)) || any(isnan(n_vec))
            quality_flags(idx_p) = -3;
            continue;
        end
        
        % 初始化迭代变量
        s = 0;           % 初始法向距离
        P_current = P0;  % 当前交点探测位置
        converged = false;
        
        for iter = 1:options.max_iter
            % 3.1 自适应邻域搜索 (KNN)
            % 在 YZ 投影面上寻找距离当前探测点 P_current(2:3) 最近的 K 个点
            query_yz = P_current(2:3)';
            [nn_indices, nn_dists] = knnsearch(kd_tree, query_yz, 'K', options.K_neighbors);
            
            % 距离校验：如果最远的近邻点距离超过了容忍极限，说明当前射线偏离了点云有效区域
            if max(nn_dists) > options.max_dist
                quality_flags(idx_p) = -1;
                break;
            end
            
            % 3.2 局部曲面插值 (使用最小二乘拟合局部平面 X = a*Y + b*Z + c)
            % 提取近邻点的三维坐标
            nn_points = mod_pt_cloud(nn_indices, :);
            X_nn = nn_points(:, 1);
            Y_nn = nn_points(:, 2);
            Z_nn = nn_points(:, 3);
            
            % 构造设计矩阵 A = [Y, Z, 1]
            A = [Y_nn, Z_nn, ones(options.K_neighbors, 1)];
            % 求解系数 coeffs = [a; b; c]
            % 注意：如果点共线等情况导致矩阵奇异，这里可以加正则化，但 KNN 取点通常没问题
            coeffs = A \ X_nn;
            a = coeffs(1);
            b = coeffs(2);
            c = coeffs(3);
            
            % 3.3 法线与插值曲面求交
            % 法线参数方程: X = P0(1) + s_new*n_vec(1), Y = P0(2) + s_new*n_vec(2), Z = P0(3) + s_new*n_vec(3)
            % 代入平面方程: X = a*Y + b*Z + c
            % P0(1) + s_new*n_vec(1) = a*(P0(2) + s_new*n_vec(2)) + b*(P0(3) + s_new*n_vec(3)) + c
            
            denominator = n_vec(1) - a * n_vec(2) - b * n_vec(3);
            
            % 有效性检查：法线是否与局部平面几乎平行
            if abs(denominator) < 1e-8
                quality_flags(idx_p) = -2;
                break;
            end
            
            numerator = a * P0(2) + b * P0(3) + c - P0(1);
            s_new = numerator / denominator;
            
            % 3.4 收敛判断
            if abs(s_new - s) < options.tol
                s = s_new;
                converged = true;
                break;
            end
            
            % 位置更新
            s = s_new;
            P_current = P0 + s * n_vec;
        end
        
        % 4. 结果记录
        if converged
            dn_array(idx_p) = s;
            quality_flags(idx_p) = 1;
            intersection_pts(idx_p, :) = (P0 + s * n_vec).';
        elseif quality_flags(idx_p) == 0
            % 达到最大迭代次数但未收敛
            % 可以选择保留最后一次的结果，或者记为 NaN
            % 这里保守起见保留 NaN
        end
    end
end
