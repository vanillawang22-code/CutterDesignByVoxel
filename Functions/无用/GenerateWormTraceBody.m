function traj_filtered = GenerateWormTraceBody(theta_s, u_s, ...
                                                rbs, theta_s0, i_ws, lambda_w, Ews, ...
                                                phi_s, k, omega_w, Ns, i_2w, n_time_samples, ...
                                                fg_resample_y_max, fg_resample_y_min)
%% GenerateWormTraceBody
% 📌 功能：
%   生成某一修调层（法向偏移 k）下的砂轮轨迹点集，用于布尔运算切削模拟。
%
% ✅ 输入参数：
%   - config         : JSON 配置结构体，包含齿面边界（如 R_min, R_max）等信息
%   - theta_s        : 当前齿面旋转角度 theta_s
%   - u_s            : 当前起始位置（螺旋方向）
%   - rbs, theta_s0  : 插齿刀基圆半径，theta 初始偏移角
%   - i_ws, lambda_w, Ews : 齿数传动比、螺旋角、偏置量
%   - phi_s          : 当前砂轮旋转角度
%   - k              : 当前法向修调值（切削轨迹层）
%   - omega_w, Ns, i_2w, n_time_samples : 砂轮角速度、每轮轨迹点数、切削比、采样点数
%
% ✅ 输出参数：
%   - traj_filtered   : 3×N 数组，表示当前法向修调层的有效轨迹点集（过滤后的刀具轨迹）

    % Step 1: 计算法向修调前后位置
    [pt_base, ~, pt_shifted, ~, ~, ~,] = cal_pt_w(rbs, theta_s, theta_s0, i_ws, lambda_w, Ews, phi_s, k);

    % Step 2: 生成修调后的刀具轨迹
    [~, traj_norchange] = generateWormTrajectory( ...
                        pt_base, pt_shifted, ...
                        omega_w, Ns, i_ws, i_2w, ...
                        lambda_w, Ews, u_s, phi_s, n_time_samples);

    % Step 3: 过滤超出齿面边界的点（仅保留 y 轴范围内）
    valid_y = traj_norchange(2,:) >= fg_resample_y_min & traj_norchange(2,:) <= fg_resample_y_max;
    traj_filtered = traj_norchange(:, valid_y);
end
