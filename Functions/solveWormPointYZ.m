function worm_expr = solveWormPointYZ(P, k_expr)
%SOLVEWORMPOINTYZ 生成修形蜗杆砂轮轨迹面的三维坐标符号表达式
%
% 输入:
%   P      - 包含运动学常量和几何常量的结构体 P.kin
%   k_expr - 符号修形表达式 k(theta_s)
%
% 输出:
%   worm_expr - 3x1 的符号向量表达式，变量为 [phi_s, theta_s, u_s, t]

    % 定义符号变量
    syms phi_s theta_s u_s t real

    % 从结构体提取参数
    Ns = P.config.Ns;
    rbs = P.kin.rbs;
    theta_s0 = P.kin.theta_s0;
    i_ws = P.kin.i_ws;
    lambda_w = P.kin.lambda_w;
    Ews = P.kin.Ews;
    i_2w = P.kin.i_2w;
    omega_w = P.kin.omega_w;

    % 1. 获取右侧齿面基准点 (在蜗杆坐标系中)
    [pt_w_left, ~] = calWormPoint(rbs, theta_s, theta_s0, i_ws, lambda_w, Ews, phi_s);

    % 2. 获取法向量 (传入单位修形量 1，因为 k_expr 已经包含了修形量大小)
    % 注意：calWormNormalVector 返回的法向量最后乘了 k，所以我们传 1 进去拿单位法向
    [n_vec_left, ~] = calWormNormalVector(theta_s, theta_s0, lambda_w, i_ws, phi_s, 1);

    % 3. 计算修形廓形：基准点 + 法向 * k(theta_s)
    pt_w_mod = pt_w_left + n_vec_left * k_expr;

    % 4. 转换至面齿轮坐标系
    phi_now = phi_s + t * (omega_w / Ns / 60 * 2 * pi);
    T_w2f = Trans_w2f(phi_now, i_ws, i_2w, lambda_w, Ews, u_s);
    pt_f_expr = T_w2f * pt_w_mod;

    % 输出前 3 个分量 (X, Y, Z)
    worm_expr = pt_f_expr(1:3);
end