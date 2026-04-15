function [theta_s_sol, phi_s_sol] = solve_theta_phi(Equation1, Equation2, init_guess)
% 输入：
%   Equation1, Equation2 —— 接收符号表达式 (symbolic expressions)
%   init_guess —— 初始猜测 [theta_s0, phi_s0]
%
% 输出：
%   theta_s_sol, phi_s_sol —— 满足两个方程的数值解

    % 定义符号变量
    syms theta_s phi_s

    % 将符号表达式转为函数句柄（匿名函数形式）
    eqn_func = matlabFunction([Equation1; Equation2], 'Vars', [theta_s, phi_s]);

    % 调用 fsolve 求解
    options = optimoptions('fsolve', 'Display', 'off');
    sol = fsolve(@(x) eqn_func(x(1), x(2)), init_guess, options);

    % 输出结果
    theta_s_sol = sol(1);
    phi_s_sol = sol(2);
end
