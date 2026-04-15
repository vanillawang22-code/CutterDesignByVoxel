%% calWormNormalVector
% 功能：计算蜗杆法向扰动向量（直接根据解析表达式）
% 输入：rbs, theta_s_star, theta_s0, lambda_w, Ews, k
% 输出：n_vec（4×1）法向扰动向量（含 k 系数）
function [n_vec_left,n_vec_right] = calWormNormalVector(theta_s_star, theta_s0, lambda_w, i_ws, phi_s, k)
    % x_s = rbs * (cos(theta_s_star + theta_s0) + theta_s_star * sin(theta_s_star + theta_s0));
    % y_s = rbs * (sin(theta_s_star + theta_s0) - theta_s_star * cos(theta_s_star + theta_s0));
    % z_s = 0;
    % point_s_right = [x_s; y_s; z_s; 1];
    % point_s_left = [x_s;-y_s; z_s; 1];
    % phi_w = phi_s * i_ws;
    % Matrix_s0s =  [cos(phi_s)  ,-sin(phi_s) ,0    ,0;
    %                sin(phi_s)  ,cos(phi_s)  ,0    ,0;
    %                0           ,0           ,1    ,0;
    %                0           ,0           ,0    ,1];
    % Matrix_w0s0 = [1           ,0                    ,0               ,Ews;
    %                0           ,-sin(lambda_w)       ,-cos(lambda_w)  ,0;
    %                0           , cos(lambda_w)       ,-sin(lambda_w)  ,0;
    %                0           ,0                    ,0               ,1];
    % Matrix_ww0 =  [cos(phi_w)  ,-sin(phi_w) ,0    ,0;
    %                sin(phi_w)  ,cos(phi_w)  ,0    ,0;
    %                0           ,0           ,1    ,0;
    %                0           ,0           ,0    ,1];
    % T_s2w = Matrix_ww0 * Matrix_w0s0 * Matrix_s0s;
    % tan_s_right = diff(point_s_right(1:3,:),theta_s_star);
    % nor_s_right = [tan_s_right(2);-tan_s_right(1);0];
    % nor_w_left = T_s2w * [nor_s_right;0]; 即为下式  
    normal_w_left =  [...
       cos(theta_s0 + theta_s_star)*(cos(i_ws*phi_s)*sin(phi_s) - sin(i_ws*phi_s)*cos(phi_s)*sin(lambda_w)) + sin(theta_s0 + theta_s_star)*(cos(i_ws*phi_s)*cos(phi_s) + sin(i_ws*phi_s)*sin(lambda_w)*sin(phi_s));
       cos(theta_s0 + theta_s_star)*(sin(i_ws*phi_s)*sin(phi_s) + cos(i_ws*phi_s)*cos(phi_s)*sin(lambda_w)) + sin(theta_s0 + theta_s_star)*(sin(i_ws*phi_s)*cos(phi_s) - cos(i_ws*phi_s)*sin(lambda_w)*sin(phi_s));
       -cos(phi_s + theta_s0 + theta_s_star)*cos(lambda_w)...
       ];
    normal_w_right = [...
        cos(theta_s0 + theta_s_star)*(cos(i_ws*phi_s)*sin(phi_s) - sin(i_ws*phi_s)*cos(phi_s)*sin(lambda_w)) - sin(theta_s0 + theta_s_star)*(cos(i_ws*phi_s)*cos(phi_s) + sin(i_ws*phi_s)*sin(lambda_w)*sin(phi_s));
        cos(theta_s0 + theta_s_star)*(sin(i_ws*phi_s)*sin(phi_s) + cos(i_ws*phi_s)*cos(phi_s)*sin(lambda_w)) - sin(theta_s0 + theta_s_star)*(sin(i_ws*phi_s)*cos(phi_s) - cos(i_ws*phi_s)*sin(lambda_w)*sin(phi_s));
       -cos(-phi_s + theta_s0 + theta_s_star)*cos(lambda_w)...
       ];
  
    normal_w_left_unit = normal_w_left / norm(normal_w_left);
    normal_w_right_unit = normal_w_right / norm(normal_w_right);
    n_vec_left = [normal_w_left_unit; 0] * k;
    n_vec_right = [normal_w_right_unit; 0] * k;    
end
