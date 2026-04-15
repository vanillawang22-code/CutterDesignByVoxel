% derive_pt_w_left.m
% 符号推导 pt_w_left 的解析表达式

syms rbs theta_s_star theta_s0 i_ws lambda_w Ews phi_s real

% 1. 插齿刀右侧齿形方程 (原代码中 left 对应 right 的坐标)
x_s = rbs * (cos(theta_s_star + theta_s0) + theta_s_star * sin(theta_s_star + theta_s0));
y_s = rbs * (sin(theta_s_star + theta_s0) - theta_s_star * cos(theta_s_star + theta_s0));
z_s = 0;
point_s_right = [x_s; y_s; z_s; 1];

% 2. 坐标变换矩阵 T_s2w (从 Trans_s2w.m 中提取)
phi_w = phi_s * i_ws;

Matrix_s0s =  [cos(phi_s)  ,-sin(phi_s) ,0    ,0;
               sin(phi_s)  ,cos(phi_s)  ,0    ,0;
               0           ,0           ,1    ,0;
               0           ,0           ,0    ,1];
               
Matrix_w0s0 = [1           ,0                    ,0               ,Ews;
               0           ,-sin(lambda_w)       ,-cos(lambda_w)  ,0;
               0           , cos(lambda_w)       ,-sin(lambda_w)  ,0;
               0           ,0                    ,0               ,1];
               
Matrix_ww0 =  [cos(phi_w)  ,-sin(phi_w) ,0    ,0;
               sin(phi_w)  ,cos(phi_w)  ,0    ,0;
               0           ,0           ,1    ,0;
               0           ,0           ,0    ,1];

T_s2w = Matrix_ww0 * Matrix_w0s0 * Matrix_s0s;

% 3. 计算 pt_w_left 的解析式
pt_w_left = simplify(T_s2w * point_s_right);

% 4. 打印结果
disp('================ pt_w_left 解析表达式 ================');
disp('pt_w_left(1) (即 X):');
disp(pt_w_left(1));
disp(' ');
disp('pt_w_left(2) (即 Y):');
disp(pt_w_left(2));
disp(' ');
disp('pt_w_left(3) (即 Z):');
disp(pt_w_left(3));
disp('======================================================');