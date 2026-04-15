%% DrawCutVectors 3rd-1
% ==========================================
% 📌 功能说明：
%   给定切入点信息（包含 judge 与 z_f），沿正向方向绘制切削向量并返回向量矩阵
%   如不启用真实交点查找（use_intersection=false），直接输出修形路径到未修形路径的向量差
%   可选择使用插值函数 Fz 替代最近邻查询（use_interp = true）
%
% ✅ 输入参数：
%   - cut_points_filtered : 5×N 切入点矩阵（前三行为坐标）
%   - traj_norchange       : 3×M 修形路径点集
%   - traj_lw              : 3×M 未修形路径点集
%   - toothface_or_Fz      : 面齿轮点集 toothface 或插值函数 Fz（根据 use_interp 控制）
%   - t_interp             : 插值步长个数（二分搜索精度）
%   - use_intersection     : 是否执行真实交点查找（默认 true）
%   - use_interp           : 是否使用插值函数（true=Fz，false=fg_xyz_cal）
%
% ✅ 输出：
%   - delta_cut_Matrix_trans_2 : 9×K 切深矩阵（起点、结束点、向量）
% ==========================================
function delta_cut_Matrix_trans_2 = DrawCutVectors(cut_points_filtered, traj_norchange, traj_lw, toothface, Fz, t_interp, use_intersection, use_interp)

    if nargin < 6, use_intersection = true; end
    if nargin < 7, use_interp = true; end

    cut_points = cut_points_filtered(1:3, :);
    [~, num_points] = size(cut_points);
    delta_cut_Matrix_trans_2 = [];

    for i = 1:num_points
        traj_nor_point = cut_points(:, i);

        % 找出它在修形路径中的索引
        idx = find(all(abs(traj_norchange - traj_nor_point) < 1e-6, 1), 1);
        if isempty(idx); continue; end

        traj_raw_point = traj_lw(:, idx);
        delta_vec = traj_raw_point - traj_nor_point;

        if use_intersection
            q_set = linspace(0, 1, t_interp);
            joint_point_z = NaN;
            for q = q_set
                p = traj_nor_point + q * delta_vec;
                if use_interp
                    fg_z = Fz(p(1), p(2));  % 插值函数
                else
                    fg_z = fg_xyz_cal(p(1), p(2), toothface);  % 点云查找
                end
                if p(3) - fg_z < 0
                    joint_point_z = p(3);
                else
                    break;
                end
            end
            if isnan(joint_point_z); continue; end
            joint_point = [p(1); p(2); joint_point_z];
        else
            joint_point = traj_raw_point;
        end

        delta_cut = joint_point - traj_nor_point;

        quiver3(traj_nor_point(1), traj_nor_point(2), traj_nor_point(3), ...
                delta_cut(1), delta_cut(2), delta_cut(3), 0, ...
                'Color', 'b', 'MaxHeadSize', 1);

        delta_cut_Matrix_trans_2 = [delta_cut_Matrix_trans_2, ...
            [traj_nor_point; joint_point; delta_cut]];
    end
end