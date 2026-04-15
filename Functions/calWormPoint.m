%% calWormPoint
% 功能：计算蜗杆砂轮齿面点（插齿刀上某点在蜗杆坐标系下的坐标）
% 输入：rbs, theta_s_star, theta_s0, i_ws, lambda_w, Ews, phi_s
% 输出：pt_w（4×1 齿刀点在蜗杆系下坐标）
function [pt_w_left,pt_w_right] = calWormPoint(rbs, theta_s_star, theta_s0, i_ws, lambda_w, Ews, phi_s)
    % 插齿刀齿形方程计算空间点位置
    x_s = rbs * (cos(theta_s_star + theta_s0) + theta_s_star * sin(theta_s_star + theta_s0));
    y_s = rbs * (sin(theta_s_star + theta_s0) - theta_s_star * cos(theta_s_star + theta_s0));
    z_s = 0;
    point_s_right = [x_s; y_s; z_s; 1];
    point_s_left = [x_s; -y_s; z_s; 1];
    % 坐标变换：插齿刀 → 蜗杆系
    T_s2w = Trans_s2w(phi_s, i_ws, lambda_w, Ews);
    pt_w_left = T_s2w * point_s_right;
    pt_w_right = T_s2w * point_s_left;    
end
