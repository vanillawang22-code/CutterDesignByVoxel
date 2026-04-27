% =========================================================================
% 面齿轮与修形蜗杆砂轮空间轨迹布尔切削分析主程序
% =========================================================================
clc; clear; 
% close all;


%% Phase 1: 环境与路径初始化
% -------------------------------------------------------------------------
base_folder = fileparts(mfilename('fullpath')); % 自动获取当前文件所在目录
addpath(fullfile(base_folder, 'Functions'));
addpath(fullfile(base_folder, 'Datas'));
addpath(fullfile(base_folder, 'Config'));
addpath(fullfile(base_folder, 'Figure'));
addpath(fullfile(base_folder, 'Object-Oriented'));
fprintf('环境初始化完成。\n');

%% Phase 2: 全局参数加载与配置 (Struct P)
% -------------------------------------------------------------------------
P = struct();

% 1. 设置求解器选项
P.solve_opts.tol = 1e-4;% 面齿轮齿面点精确求解容差
P.solve_opts.MaxIter = 100;% 面齿轮齿面点精确求解最高迭代次数

% 2. 加载原始参数配置文件
config_file = fullfile(base_folder, 'Config', 'Fg.json');
P.config = jsondecode(fileread(config_file));

worm_config_file = fullfile(base_folder, 'Config', 'worm.json');
worm_config = jsondecode(fileread(worm_config_file));

% 3. 加载点云数据表
mat_file = fullfile(base_folder, 'Datas', 'FaceGear_Toothface_points_table.mat');
load(mat_file, 'T_points_selected');

%% Phase 3: 几何与运动学核心常量计算
% -------------------------------------------------------------------------
% 1. 提取基础几何参数
m = P.config.module;
Ns = P.config.Ns;
N2 = P.config.N2;
Nw = worm_config.Nw;
Ews = worm_config.Ews;
alphas = deg2rad(P.config.alphas);
ha = P.config.ha;
c = P.config.c;

% 2. 封装至 P.gear
P.gear.module = m;
P.gear.Ns = Ns;
P.gear.N2 = N2;
P.gear.Nw = Nw;
P.gear.Ews = Ews;
P.gear.alphas = alphas;
P.gear.ha = ha;
P.gear.c = c;
P.gear.rps = m * Ns / 2;

% 3. 运动学核心常量 (P.kin)
P.kin.i_s2 = N2 / Ns;
P.kin.i_ws = Ns / Nw;
P.kin.i_2w = Nw / N2;
P.kin.lambda_w = asin((Nw * P.gear.rps) / (Ns * (P.gear.rps + Ews)));
P.kin.Ews = Ews;

P.kin.theta_s0 = pi / (2 * Ns) - tan(alphas) + alphas;
P.kin.rbs = m * Ns * cos(alphas) / 2;

% 4. 其他常量
P.kin.omega_w = 2800;
ras = (Ns + 2 * ha + 2 * c) * m / 2;
P.kin.theta_ras = sqrt(ras^2 - P.kin.rbs^2) / P.kin.rbs;


%% Phase 4: 知识库与修形系数生成 (Knowledge Base Generation)
% -------------------------------------------------------------------------
% 1. 预构建/加载 面齿轮KDTree
mat_path_for_tree = fullfile(base_folder, 'Datas', 'FaceGear_Toothface_points_table.mat');
P.tree = buildFgYZKDTree(mat_path_for_tree, "T_surface_selected");

% 2. 准备修形系数生成参数
run_id = 100;
run_folder_name = sprintf('run_%d', run_id);
P.save_folder = fullfile(base_folder, 'Datas', 'PointCloud_Samples_for_MachineLearning');
P.PythonData_save_folder = fullfile(P.save_folder, run_folder_name);
P.Coeffs_save_folder = fullfile(P.PythonData_save_folder, 'Coeffs');
P.Coeffs_BaseFileName = sprintf('Coeffs_run_%d', run_id);

% 齿面与姿态数据加载（用于 theta_s、phi_s 定义域）
theta_s_min = min(T_points_selected.theta_s);
theta_s_max = max(T_points_selected.theta_s);
phi_s_min = min(T_points_selected.phi_s);
phi_s_max = max(T_points_selected.phi_s);

% 3. 设置仿真离散化参数
P.sim.m_theta = 18;
ratio = [2, 3, 4];
plot_flag = false;
P.sim.theta_s_star_array = GenerateNonuniformThetaArray(theta_s_min, theta_s_max, ...
                                                        P.sim.m_theta, ratio, plot_flag, P.kin.rbs);

% 4. 修形函数参数设置
P.process.k_normal_max = 0.05;
P.kb_gen.chebyshev_order = 3;
P.kb_gen.num_samples_to_generate = 3000;
P.kb_gen.domain_theta = [theta_s_min, theta_s_max];
P.kb_gen.k_constraint = [0, P.process.k_normal_max];

num_coeffs = P.kb_gen.chebyshev_order + 1;
P.kb_gen.num_coeffs = num_coeffs;

coeff_ranges = zeros(2, num_coeffs);
coeff_ranges(:, 1) = [1/12 * P.process.k_normal_max, 11/12 * P.process.k_normal_max];
coeff_ranges(:, 2) = [-0.5 * P.process.k_normal_max,  0.5 * P.process.k_normal_max];
coeff_ranges(:, 3) = [-0.4 * P.process.k_normal_max,  0.4 * P.process.k_normal_max];
coeff_ranges(:, 4) = [-0.3 * P.process.k_normal_max,  0.3 * P.process.k_normal_max];
P.kb_gen.coeff_ranges = coeff_ranges;

% 5. 调用子函数进行系数生成
save_coeffs_flag = false; % 是否保存系数到本地文件的逻辑开关
[valid_coeffs, k_exprs] = CoeffsGeneration(P, save_coeffs_flag);

fprintf('成功生成了 %d 组有效系数，及其对应的符号表达式。\n', size(valid_coeffs, 1));
fprintf('----------------------------------------------------\n');

%% Phase 5: 目标点未修形齿面坐标求解
% -------------------------------------------------------------------------
% 1. 定义目标网格点
y_p = -95; 
z_p = -45;

% 2. 求解面齿轮齿面坐标与对应参数
[point, out] = solveFgPointYZ(P, y_p, z_p);
P0 = [point.x; point.y; point.z];
theta_sp = point.theta_s;
z_sp = point.z_s;

% 3. 预生成并计算该点的单位法向量
fprintf('正在生成面齿轮法向量数值函数...\n');
n_func = calFgNormalVector(P);
n_vec = n_func(theta_sp, z_sp);

%% Phase 6: 蜗杆砂轮修形轨迹面构建
% -------------------------------------------------------------------------
fprintf('\n--- 阶段 6 & 7: 修形轨迹面生成与布尔切削判断 ---\n');

% 1. 提取特定的修形系数表达式 k_expr
k_expr = k_exprs{1}; 

% 2. 计算并打印 k_expr 在定义域内的最大修形量
syms theta_s real
k_func = matlabFunction(k_expr, 'Vars', theta_s);
theta_test = linspace(theta_s_min, theta_s_max, 1000);
max_k = max(k_func(theta_test));
fprintf('当前 k_expr 在 [%.4f, %.4f] 内的最大修形量为: %.6f\n', theta_s_min, theta_s_max, max_k);

% 3. 生成修形蜗杆轨迹面符号表达式
fprintf('正在生成修形蜗杆轨迹面符号表达式...\n');
worm_expr = solveWormPointYZ(P, k_expr);

% 4. 将符号表达式转为极速数值函数
fprintf('正在转换轨迹面表达式为数值函数...\n');
syms phi_s u_s t real
worm_func = matlabFunction(worm_expr, 'Vars', [phi_s, theta_s, u_s, t]);

% [保留注释代码]: 单独可视化检查 worm_expr 空间曲面 (直接使用 fsurf)===========
% =========================================================================
% phi_range = [-0.1, 0.1];
% theta_range = [theta_s_min, theta_s_max];
% test_us_array = linspace(z_sp - 2, z_sp + 2, 5);
% 
% figure; hold on; grid on; axis equal; view([45, 30]);
% title('符号表达式 worm\_expr 空间面检查 (直接用 fsurf)');
% xlabel('X'); ylabel('Y'); zlabel('Z');
% 
% colors = lines(length(test_us_array));
% for i = 1:length(test_us_array)
%     current_us = test_us_array(i);
%     X_func = @(phi, theta) arrayfun(@(p, t) subs_and_eval(worm_func, p, t, current_us, 1), phi, theta);
%     Y_func = @(phi, theta) arrayfun(@(p, t) subs_and_eval(worm_func, p, t, current_us, 2), phi, theta);
%     Z_func = @(phi, theta) arrayfun(@(p, t) subs_and_eval(worm_func, p, t, current_us, 3), phi, theta);
%     h = fsurf(X_func, Y_func, Z_func, [phi_range(1), phi_range(2), theta_range(1), theta_range(2)]);
%     set(h, 'EdgeColor', 'none', 'FaceColor', colors(i,:), 'FaceAlpha', 0.6, 'DisplayName', sprintf('u_s=%.2f', current_us));
% end
% legend('Location', 'best');
% drawnow;
% =========================================================================

% [保留注释代码]: 代入特定点检查坐标是否吻合===================================
% =========================================================================
% ppmt = worm_func(-0.012, 0.4772, 97.0161, 0); 
% =========================================================================

%% Phase 7: 布尔切削交点求解 (核心循环)
% -------------------------------------------------------------------------
% 1. 定义离散 u_s 范围
us_array = linspace(z_sp - 1, z_sp + 1, 20); 
phi_s_scan = linspace(phi_s_min, phi_s_max, 40);

% [保留注释代码]: 求解综合考虑[求解精度]与[求解效率]的u_s、phi_s最佳离散个数====
% us_counts  = [20 40 60 80 100];
% phi_counts = [20 40 60 80 100];
% 
% [resultTable, reco] = sweepBooleanDiscretization( ...
%     us_counts, phi_counts, z_sp, 1, phi_s_min, phi_s_max, ...
%     P0, n_vec, worm_func, options, point.theta_s, 1e-4, 0.01);
% 
% disp(resultTable)
% disp(reco)

% 2. 初始化 fsolve 选项及结果存储变量
options = optimoptions('fsolve', 'Display', 'none', 'TolFun', 1e-6);
max_abs_n = 0;
best_n = 0;
best_intersection = [];
best_us = []; % 记录算出最大偏差时的 us_val
best_intersection_params = []; % 记录算出最大偏差时的 [phi_s, theta_s, t]
all_intersections = [];

fprintf('开始在离散 u_s 下求解法向交点...\n');

% 3. 求交循环：遍历离散 u_s
for i = 1:length(us_array)
    us_val = us_array(i);

    for j = 1:length(phi_s_scan)
        phi_val = phi_s_scan(j);

        % 求解非线性方程组: P0 + n * n_vec - worm_func(phi_val, theta_s, us_val, t) = 0
        % 未知数为 vars = [n, t, theta_s] ，分别为法向偏差、砂轮转动时间、插齿刀展角
        fun = @(vars) (P0 + vars(1) * n_vec) - worm_func(phi_val, vars(3), us_val, vars(2));
        init_guess = [0, 0, point.theta_s];
        
        % fval ：把 sol 代回方程后的残差向量，也就是 fun(sol) 的值。这里是 3 维向量（x/y/z 三个方程的误差）。越接近 [0;0;0] 说明解越好
        % exitflag ：求解器退出状态标志用来判断这次 fsolve 是否“成功收敛”。通常配合 exitflag > 0 和norm(fval) < 阈值一起做有效解筛选
        [sol, fval, exitflag] = fsolve(fun, init_guess, options);

        if exitflag > 0 && norm(fval) < 1e-4
            n_val = sol(1);
            t_sol = sol(2);
            theta_sol = sol(3);

            intersection_pt = P0 + n_val * n_vec;
            all_intersections = [all_intersections, intersection_pt];

            if n_val > max_abs_n
                max_abs_n = abs(n_val);
                best_n = n_val;
                best_intersection = intersection_pt;
                best_us = us_val;
                best_intersection_params = [phi_val, theta_sol, t_sol];
            end
        end
    end
end
fprintf('布尔切削判断完成。\n');

%% Phase 8: 求交过程与结果动态可视化

% [保留注释代码]: 原始的简单静态可视化========================================
% figure;
% hold on;
% title('法向射线及布尔求交可视化');
% xlabel('X'); ylabel('Y'); zlabel('Z');
% grid on; axis equal;
% view(3);
% plot3(P0(1), P0(2), P0(3), 'k.', 'MarkerSize', 20, 'DisplayName', 'P_0 (未修形)');
% =========================================================================
enable_phase8 = false; % 是否启用Phase 8:结果可视化
enable_phase8_dynamic = false; % 是否启用全过程动态动画（逐 u_s 更新）
if enable_phase8
    open('面齿轮100_100_Ns22.fig');
    hold on;
    title('法向射线及布尔求交过程动态可视化');
    xlabel('X'); ylabel('Y'); zlabel('Z');
    grid on; axis equal;
    view([45, 30]);
    
    % 画出原始齿面点 P0 及法向射线
    plot3(P0(1), P0(2), P0(3), 'k.', 'MarkerSize', 20, 'DisplayName', 'P_0 (未修形)');
    ray_length = 5; 
    ray_end = P0 + ray_length * n_vec;
    ray_start = P0 - ray_length * n_vec;
    plot3([ray_start(1), ray_end(1)], [ray_start(2), ray_end(2)], [ray_start(3), ray_end(3)], 'k--', 'LineWidth', 1, 'DisplayName', '法向射线');
    quiver3(P0(1), P0(2), P0(3), n_vec(1)*2, n_vec(2)*2, n_vec(3)*2, 0, 'MaxHeadSize', 0.5, 'LineWidth', 2, 'Color', 'b', 'DisplayName', '法向量 n');
    
    % 全过程动态动画（逐 u_s 更新）
    t_scan = linspace(-0.0001, 0.0003, 20); % 中层离散时间参数 t (phi_s 固定为 0)
    visualizeBooleanCuttingDynamic(enable_phase8_dynamic, us_array, t_scan, theta_s_min, theta_s_max, ...
        P0, n_vec, worm_func, best_us, best_intersection_params, ...
        all_intersections, best_intersection);
end

%% Phase 9: 打印结果
fprintf('目标点 (y=%.2f, z=%.2f) 处的最大法向偏差 n = %.6f\n', y_p, z_p, best_n);
if ~isempty(best_us)
    fprintf('最大偏差对应参数: u_s=%.6f, phi_s=%.6f, theta_s=%.6f, t=%.6f\n', best_us, best_intersection_params(1), best_intersection_params(2), best_intersection_params(3));
end
fprintf('=========================================================================\n');

