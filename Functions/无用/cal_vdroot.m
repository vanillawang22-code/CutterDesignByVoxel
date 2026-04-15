function vdroot = cal_vdroot()
% cal_vdroot: 计算工作曲面中 val(phi_s) 的最小值，用于确定过渡面根 vdroot
% 输出：
%   vdroot —— val(phi_s) 的最小值（即 vd 的理论下限）
% 使用：
%   vdroot = cal_vdroot();

    syms phi_s

    % 定义 val 表达式（phi_s 相关）
    val = - (5720683950854951*sin(phi_s)*((3173322372346091*cos(13383603894021489/18014398509481984))/4503599627370496 - sin(13383603894021489/18014398509481984)))/140737488355328 ...
          - (5720683950854951*cos(phi_s)*(cos(13383603894021489/18014398509481984) + (3173322372346091*sin(13383603894021489/18014398509481984))/4503599627370496))/140737488355328;

    % 转换为函数句柄
    f = matlabFunction(val);

    % 扫描 phi_s 从 0 到 2π 的值
    phi_vals = linspace(0, 2*pi, 500);
    y_vals = f(phi_vals);

    % 求最小值
    vdroot = min(y_vals);

end
