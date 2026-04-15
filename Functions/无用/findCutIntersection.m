%% findCutIntersection
% 功能：判断蜗杆轨迹点是否切入齿面，返回切入点及掩码信息，保留连续结构（使用 NaN 分割）
function [cut_points, mask, fg_z_list, judge_list] = findCutIntersection(points, Fz)
    N = size(points, 2);
    fg_z_list = NaN(1, N);        % 预分配，保持轨迹结构
    judge_list = NaN(1, N);
    mask = false(1, N);

    for i = 1:N
        x = points(1,i);
        y = points(2,i);
        z = points(3,i);
        fg_z = Fz(x, y);
        if ~isnan(fg_z)
            judge = z - fg_z;
            fg_z_list(i) = fg_z;
            judge_list(i) = judge;
            if judge <= 0
                mask(i) = true;
            end
        end
    end

    % 保留原始点的结构，切入点位置保留原始坐标，其它置为 NaN
    cut_points = NaN(size(points));
    cut_points(:, mask) = points(:, mask);
end
