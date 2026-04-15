function point = solverClosedFormFg(u_s, vd, cfg)
%SOLVERCLOSEDFORMFG 闭式公式求解面齿轮工作齿面点（Zone 1）
%   给定展成参数 u_s 与面齿轮轴向坐标 z (vd)，通过闭式几何公式直接求得
%   面齿轮齿面坐标及对应的展成角度，替代数值联立求解。
%
% 变量命名映射关系：
%   - MATLAB 代码体系 <---> Python face_gear_solver 体系
%   - u_s (z_s)      <---> u_s (插齿刀坐标系轴向位置)
%   - vd             <---> z_coord (面齿轮目标 Z 坐标)
%   - theta_s        <---> theta_k (中间角参数)
%   - phi_s          <---> phi (面齿轮展成角)
%
% 语法:
%   point = solverClosedFormFg(u_s, vd, cfg)
%
% 输入参数:
%   u_s - [double] 插齿刀坐标系下的轴向位置参数 (等同于数据表里的 z_s)
%   vd  - [double] 面齿轮坐标系下的轴向坐标 (目标求解高度 z_p)
%   cfg - [struct] 包含齿轮基本参数及运动学常量的结构体 (通常为 P.kin)，必须包含:
%       * cfg.rbs       : 插齿刀基圆半径
%       * cfg.i_s2      : 传动比 (N2/Ns)
%       * cfg.theta_s0  : 初始啮合角常量
%       * cfg.theta_ras : 齿顶圆对应的工作区角度边界限制
%
% 输出参数:
%   point - [struct] 求解得到的齿面点数据结构体，若无解或点越界则返回空数组 []
%       * point.z_s     : 输入的 u_s
%       * point.vd      : 输入的 vd
%       * point.phi_s   : 求解得到的展成角
%       * point.theta_s : 求解得到的中间角 (Python 中的 theta_k)
%       * point.theta_k : theta_s + theta_s0
%       * point.x       : 面齿轮坐标系下的 X 坐标
%       * point.y       : 面齿轮坐标系下的 Y 坐标
%       * point.z       : 面齿轮坐标系下的 Z 坐标 (等同于 vd)
%
% 依赖文件:
%   - Functions/Trans_s2f.m (用于坐标变换，需确保在 MATLAB 搜索路径中)

point = [];
u_s = double(u_s);
vd = double(vd);
rbs = double(cfg.rbs);
i_s2 = double(cfg.i_s2);
theta_s0 = double(cfg.theta_s0);
theta_ras = double(cfg.theta_ras);


if ~isfinite(u_s) || abs(u_s) < 1e-12
    return;
end

val = (rbs * i_s2) / u_s;
if ~(val >= -1 && val <= 1)
    return;
end

phi_sigma = acos(val);
denom = sin(phi_sigma) * rbs;
if abs(denom) < 1e-12
    return;
end

theta_s = -(vd + rbs * cos(phi_sigma)) / denom;
if theta_s > theta_ras
    return;
end

phi_s = phi_sigma - theta_s - theta_s0;

x_s = rbs * (cos(theta_s + theta_s0) + theta_s * sin(theta_s + theta_s0));
y_s = rbs * (sin(theta_s + theta_s0) - theta_s * cos(theta_s + theta_s0));

T = Trans_s2f(phi_s, i_s2);
p = T * [x_s; y_s; u_s; 1];

point = struct();
point.z_s = u_s;
point.vd = vd;
point.phi_s = phi_s;
point.theta_s = theta_s;
point.theta_k = theta_s + theta_s0;
point.x = double(p(1));
point.y = double(p(2));
point.z = double(p(3));
end

