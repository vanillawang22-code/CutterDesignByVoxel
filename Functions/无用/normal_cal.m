%% calculation_of_normal
syms rbs theta_s theta_s0 lambda_w Ews phi_s i_ws i_2w us

x_s = rbs * (cos(theta_s+theta_s0)+theta_s*sin(theta_s+theta_s0));
y_s = rbs * (sin(theta_s+theta_s0)-theta_s*cos(theta_s+theta_s0));
z_s = 0;
point_in_s = [x_s;y_s;z_s;1];

Matrix_s2w = [1,                  0,                  0,                  Ews;
          0,                  -sin(lambda_w),      -cos(lambda_w),     0;
          0,                  cos(lambda_w),      -sin(lambda_w),      0;
          0,                  0,                  0,                   1];    

point_in_w = Matrix_s2w * point_in_s;

normal_s_diff_thetas_trans = diff(point_in_s,theta_s);
normal_s_diff_thetas = normal_s_diff_thetas_trans(1:3,:);  % [rbs*theta_s*cos(theta_s+ theta_s0); rbs*theta_s*sin(theta_s + theta_s0); 0]; 
normal_s_diff_us = [0;0;1];

% n_s = [rbs*theta_s*sin(theta_s + theta_s0); -rbs*theta_s*cos(theta_s + theta_s0); 0]
normal_s_trans = cross(normal_s_diff_thetas,normal_s_diff_us); 
normal_s = [normal_s_trans;0];
normal_w = Matrix_s2w * normal_s;

% normal_w =[Ews + rbs*theta_s*sin(theta_s+theta_s0);rbs*theta_s*cos(theta_s + theta_s0)*sin(lambda_w);-rbs*theta_s*cos(theta_s + theta_s0)*cos(lambda_w);1]



%% 面齿轮法向量（用于判断轨迹和面齿轮齿面的交集）
phi_w = phi_s * i_ws;
phi_2 = phi_s * (i_2w*i_ws);

Matrix_w2f = [sin(phi_w)*sin(lambda_w-phi_2),  -cos(phi_w)*sin(lambda_w-phi_2),   cos(lambda_w-phi_2),     -us*sin(phi_2);
              -sin(phi_w)*cos(lambda_w-phi_2),  cos(phi_w)*cos(lambda_w-phi_2),   sin(lambda_w-phi_2),     -us*cos(phi_2);
              -cos(phi_w),                     -sin(phi_w),                       0,                       Ews;
              0, 0, 0, 1];

 point_in_f = Matrix_w2f * point_in_w;


 A = diff(point_in_f(1:3),theta_s);
 B = diff(point_in_f(1:3),phi_s);
 normal_f_1 = cross(A,B);
 normal_f_1 = simplify(normal_f_1);
