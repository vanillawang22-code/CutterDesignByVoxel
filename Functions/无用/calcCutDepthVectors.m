%% calcCutDepthVectors
% 功能：根据切入点在修形轨迹中的位置，构造切削向量
function [delta_mat,vec] = calcCutDepthVectors(cut_points, traj_norchange, traj_lw)
    delta_mat = [];
    for i = 1:size(cut_points, 2)
        pt_start = cut_points(:, i);
        idx = find(all(traj_norchange == pt_start, 1), 1);
        if isempty(idx), continue; end
        pt_end = traj_lw(:, idx);
        vec = pt_end - pt_start;
        delta_mat = [delta_mat, [pt_start; pt_end; vec]];
    end
end
