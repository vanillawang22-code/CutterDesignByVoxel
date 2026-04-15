function [pt_w_left, n_vec_left, pt_w_left_norchange, pt_w_right, ...
    n_vec_right, pt_w_right_norchange] = cal_pt_w(rbs, theta_s_star, theta_s0, ...
    i_ws, lambda_w, Ews, phi_s, k_normal)
   
    [pt_w_left,pt_w_right] = calWormPoint(rbs, theta_s_star, theta_s0, i_ws, lambda_w, Ews, phi_s);
    [n_vec_left,n_vec_right] = calWormNormalVector(theta_s_star, theta_s0, lambda_w, i_ws, phi_s, k_normal);
    pt_w_left_norchange = pt_w_left + n_vec_left;
    pt_w_right_norchange = pt_w_right + n_vec_right;    

end 