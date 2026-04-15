function n_func = calFgNormalVector(P)
%CALFGNORMALVECTOR 预生成面齿轮工作齿面(Zone 1)法向量的快速数值函数
%
% 输入:
%   P - 包含运动学常量的结构体，需包含 P.kin.rbs, P.kin.i_s2, P.kin.theta_s0
%
% 输出:
%   n_func - 函数句柄，调用方式 n = n_func(theta_s, z_s)
%            返回一个 3x1 的单位法向量

    rbs = P.kin.rbs;
    i_s2 = P.kin.i_s2;
    theta_s0 = P.kin.theta_s0;

    syms theta_s z_s real

    % 1. 显式表达 phi_s (基于啮合方程 rbs*i_s2 = z_s * cos(phi_sigma))
    % phi_sigma = phi_s + theta_s + theta_s0
    phi_sigma = acos(rbs * i_s2 / z_s);
    phi_s = phi_sigma - theta_s - theta_s0;

    % 2. 计算插齿刀坐标
    x_s = rbs * (cos(theta_s + theta_s0) + theta_s * sin(theta_s + theta_s0));
    y_s = rbs * (sin(theta_s + theta_s0) - theta_s * cos(theta_s + theta_s0));

    % 3. 转换到面齿轮系
    T = Trans_s2f(phi_s, i_s2);
    p_s = [x_s; y_s; z_s; 1];
    pt_f = T * p_s;
    pt_f_xyz = pt_f(1:3);

    % 4. 求偏导并叉乘得到法向量
    dp_dtheta = diff(pt_f_xyz, theta_s);
    dp_dz = diff(pt_f_xyz, z_s);
    
    n_expr = cross(dp_dtheta, dp_dz);
    
    % 归一化 (为了防止除以0或符号表达式过于复杂，可以在 matlabFunction 里先不归一，或者归一化)
    n_expr_unit = n_expr / norm(n_expr);

    % 5. 转换为 matlabFunction
    n_func = matlabFunction(n_expr_unit, 'Vars', [theta_s, z_s]);
end