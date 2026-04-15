% 投影到x-y平面，在一个给定的齿面点集（toothface）中，找到最靠近某个指定点 (given_x, given_y) 的点，并返回它的 z 坐标。
function z = fg_xyz_cal(given_x,given_y,toothface)
    x = toothface(1,:);
    y = toothface(2,:);
    o_distance = sqrt((x-given_x).^2+(y-given_y).^2);
    [~, closest_idx] = min(o_distance);
    closest_fg_xy_point =  toothface(:,closest_idx);
    z = closest_fg_xy_point(3,:);
end