% =========================================================================
% 面齿轮与修形蜗杆砂轮空间轨迹布尔切削分析主程序
% 
% 功能说明:
%   本程序用于模拟和分析面齿轮加工过程中的布尔切削轨迹。核心功能包括：
%   1. 批量生成修形系数，计算对应的最大法向偏差量，构建用于机器学习的样本库。
%   2. 导入修形后的面齿轮点云数据，提取目标网格点上的法向偏差特征。
%   3. 根据预测的修形系数，验证并对比解析法与点云特征提取法得到的法向偏差误差。
%
% 运行模式 (run_mode):
%   通过修改顶部的 `run_mode` 变量，可以在三种不同的工作流之间切换：
%   - 模式 1: 批量数据生成（生成系数 -> 解析求解布尔切削 -> 保存样本）。
%   - 模式 2: 点云特征提取（导入修形点云 -> 计算网格点法向距离 -> 保存特征）。
%   - 模式 3: 预测参数验证（输入预测系数 -> 绘制预设接触路径 -> 计算误差对比）。
%
% 依赖项:
%   - ./Functions/ 下的所有自定义计算函数
%   - ./Datas/ 下的面齿轮网格点云 (FaceGear_Toothface_points_table.mat)
%   - ./Config/ 下的 JSON 参数配置文件
% =========================================================================
% clc; clear; 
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

% 全局运行模式与路径中控台 (Global Control Panel)
% =========================================================================
% run_mode (运行模式选择):
% 1 = 批量数据生成模式 (跑 Phase 1-9，正常生成系数并批量布尔切削，跳过 Phase 10)
% 2 = 点云特征提取模式 (跑 Phase 1-5，直接跳到 Phase 10 生成法向偏差 txt，用于给 DFNN 做输入)
% 3 = 预测参数验证模式 (跑 Phase 1-9，带入 DFNN 预测系数，绘制接触路径，并自动读取基准 txt 进行对比，跳过 Phase 10)
run_mode = 2; 

% DFNN 预测得到的系数（仅在 run_mode == 3 时生效）
manual_coeffs = [ 0.008693, 0.000036, 0.006430, -0.001634]; 

% 显式文件路径配置（让你拥有绝对的控制权）
% 修形齿面点云的完整读取路径（用于模式 2 提取特征，模式 3 仅用于提取动态名称或可忽略）
mod_fg_filepath = fullfile(base_folder, 'Datas', 'ModifiedFG', 'ModifiedFG_easeoff_k_-0.58_DeltaRatio_0.6.txt');

% 预设接触路径的完整读取路径（仅在模式 3 绘制时使用）
contact_path_filepath = fullfile(base_folder, 'Datas', 'ModifiedFG', 'ContactPath_easeoff_k_-0.58_DeltaRatio_0.6.txt');

% 用于误差对比的基准数据 (dn_array_pt) 的完整读取路径（仅在模式 3 使用）
ref_filepath = fullfile(base_folder, 'Datas', 'PointCloud_Samples_for_MachineLearning', 'dn_array_pt_ModifiedFG_easeoff_k_-0.58_DeltaRatio_0.6.txt');
% =========================================================================

%% Phase 2: 全局参数加载与配置 (Struct P)
% -------------------------------------------------------------------------
P = struct();

% 1. 设置求解器选项
P.solve_opts.tol = 1e-4;% 面齿轮齿面点精确求解容差
P.solve_opts.MaxIter = 200;% 面齿轮齿面点精确求解最高迭代次数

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
P.kin.ras = (Ns + 2 * ha + 2 * c) * m / 2;

% 4. 其他常量
P.kin.omega_w = 2800;
P.kin.theta_ras = sqrt(P.kin.ras^2 - P.kin.rbs^2) / P.kin.rbs;

%% Phase 4: 知识库与修形系数生成 (Knowledge Base Generation)
% -------------------------------------------------------------------------
% 1. 预构建/加载 面齿轮KDTree
mat_path_for_tree = fullfile(base_folder, 'Datas', 'FaceGear_Toothface_points_table.mat');
P.tree = buildFgYZKDTree(mat_path_for_tree, "T_points_selected");

% 2. 准备修形系数生成参数
run_id = 4; % run_id
run_folder_name = sprintf('run_%d', run_id);
P.save_folder = fullfile(base_folder, 'Datas', 'PointCloud_Samples_for_MachineLearning');
P.PythonData_save_folder = fullfile(P.save_folder, run_folder_name);
P.NormalDeviation_save_folder = fullfile(P.PythonData_save_folder, 'NormalDeviation');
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
P.process.k_normal_max = 0.05;% 修形量上限
P.kb_gen.chebyshev_order = 3;% 切比雪夫多项式阶数
P.kb_gen.num_samples_to_generate = 5000;% 样本基数
P.kb_gen.domain_theta = [theta_s_min, theta_s_max];
P.kb_gen.k_constraint = [0, P.process.k_normal_max];

num_coeffs = P.kb_gen.chebyshev_order + 1;
P.kb_gen.num_coeffs = num_coeffs;

coeff_ranges = zeros(2, num_coeffs);
coeff_ranges(:, 1) = [1/12 * P.process.k_normal_max, 11/12 * P.process.k_normal_max];
coeff_ranges(:, 2) = [-0.5 * P.process.k_normal_max,  0.5 * P.process.k_normal_max];
coeff_ranges(:, 3) = [-0.4 * P.process.k_normal_max,  0.4 * P.process.k_normal_max];
coeff_ranges(:, 4) = [-0.3 * P.process.k_normal_max,  0.3 * P.process.k_normal_max];
% coeff_ranges(:, 1) = [1/12 * P.process.k_normal_max, 11/12 * P.process.k_normal_max];
% coeff_ranges(:, 2) = [-0.8 * P.process.k_normal_max,  0.8 * P.process.k_normal_max];
% coeff_ranges(:, 3) = [-0.8 * P.process.k_normal_max,  0.8 * P.process.k_normal_max];
% coeff_ranges(:, 4) = [-0.8 * P.process.k_normal_max,  0.8 * P.process.k_normal_max];

P.kb_gen.coeff_ranges = coeff_ranges;

% 5. 调用子函数进行系数生成
save_coeffs_flag = false; % 是否保存系数到本地文件的逻辑开关

% 根据 run_mode 配置 use_manual_coeffs 和 save_boolean_results
if run_mode == 3
    use_manual_coeffs = true;
    save_boolean_results = false;
elseif run_mode == 1
    use_manual_coeffs = false;
    save_boolean_results = true;
else
    % run_mode == 2 时，跳过 6-9 阶段，这里系数生成随便用手动的以节省时间
    use_manual_coeffs = true;
    save_boolean_results = false;
end

if use_manual_coeffs
    [valid_coeffs, k_exprs] = CoeffsGeneration(P, save_coeffs_flag, manual_coeffs);
else
    [valid_coeffs, k_exprs] = CoeffsGeneration(P, save_coeffs_flag);
end

fprintf('成功生成了 %d 组有效系数，及其对应的符号表达式。\n', size(valid_coeffs, 1));
fprintf('----------------------------------------------------\n');

%% Phase 5: 目标网格点生成与未修形齿面坐标预计算
% -------------------------------------------------------------------------
% 1. 生成 M 个目标网格点
y_min = min(T_points_selected.y); y_max = max(T_points_selected.y); delta_y = y_max - y_min;
z_min = min(T_points_selected.z); z_max = max(T_points_selected.z); 
d_ratio = 0.05;% 采样点内缩比例
y_1 = y_min + d_ratio * delta_y; y_2 = y_max - d_ratio * delta_y; num_y = 6; % 采样点个数设定
z_2 = z_max; num_z = 6;
grid_points = GenerateGridPointsYZ_TLBound(y_1, y_2, num_y, z_2, num_z, T_points_selected, d_ratio);
M = size(grid_points, 1);
fprintf('成功生成 %d 个目标网格点。\n', M);

% [保留注释代码]: 可视化检查生成的 YZ 网格点与 TL 下界 ========================
figure; hold on; grid on; axis equal;
title('YZ 目标网格点与 TL 边界检查');
xlabel('Y'); ylabel('Z');
%提取 TL 点画线
tl_mask = string(T_points_selected.zone) == "TL";
tl_y = T_points_selected.y(tl_mask);
tl_z = T_points_selected.z(tl_mask);
plot(tl_y, tl_z, 'r-', 'LineWidth', 2, 'DisplayName', 'TL 边界');
%画生成的网格点
plot(grid_points(:,1), grid_points(:,2), 'bo', 'MarkerFaceColor', 'b', 'DisplayName', '生成的网格点');
legend('Location', 'best');
hold on

%将 ease-off 的预设接触路径映射到yz网格
if run_mode == 3 && exist(contact_path_filepath, 'file')
    ContactPath_easeoff = readmatrix(contact_path_filepath);
    if size(ContactPath_easeoff, 2) >= 3
        contact_yz = ContactPath_easeoff(:, 2:3);
    else
        contact_yz = ContactPath_easeoff(:, 1:2);
    end
    plot(contact_yz(:, 1), contact_yz(:, 2), 'g-', 'LineWidth', 2, 'DisplayName', 'ease-off 接触路径');
    legend('Location', 'best');
end
% =========================================================================


% 2. 预生成面齿轮法向量数值函数
fprintf('正在生成面齿轮法向量数值函数...\n');
n_func = calFgNormalVector(P);

% 3. 遍历网格点，预计算未修形齿面坐标与单位法向量
fprintf('正在预计算所有网格点的未修形齿面数据...\n');
unmodified_pts = struct('y_p', cell(M,1), 'z_p', cell(M,1), 'P0', cell(M,1), ...
                        'n_vec', cell(M,1), 'theta_sp', cell(M,1), 'z_sp', cell(M,1));

fail_idx = [];
fail_y = [];
fail_z = [];
fail_distance = [];
fail_closest_us = [];
fail_reason = strings(0, 1);

for idx_p = 1:M
    y_p = grid_points(idx_p, 1);
    z_p = grid_points(idx_p, 2);
    
    [point, out] = solveFgPointYZ(P, y_p, z_p);
    
    unmodified_pts(idx_p).y_p = y_p;
    unmodified_pts(idx_p).z_p = z_p;
    
    if isempty(point) || ~isfield(out, 'converged') || ~out.converged
        fail_idx(end+1, 1) = idx_p; 
        fail_y(end+1, 1) = y_p; 
        fail_z(end+1, 1) = z_p; 
        fail_distance(end+1, 1) = double(out.distance); 
        fail_closest_us(end+1, 1) = double(out.closest_us); 
        fail_reason(end+1, 1) = string(out.fail_reason); 
        
        unmodified_pts(idx_p).P0 = [NaN; NaN; NaN];
        unmodified_pts(idx_p).theta_sp = NaN;
        unmodified_pts(idx_p).z_sp = NaN;
        unmodified_pts(idx_p).n_vec = [NaN; NaN; NaN];
    else
        unmodified_pts(idx_p).P0 = [point.x; point.y; point.z];
        unmodified_pts(idx_p).theta_sp = point.theta_s;
        unmodified_pts(idx_p).z_sp = point.z_s;
        unmodified_pts(idx_p).n_vec = n_func(point.theta_s, point.z_s);
    end
end

if ~isempty(fail_idx)
    fprintf('警告: 未修形点求解失败 %d/%d 个。\n', numel(fail_idx), M);
    fail_table = table(fail_idx, fail_y, fail_z, fail_distance, fail_closest_us, fail_reason, ...
        'VariableNames', {'idx_p','y_p','z_p','distance','closest_us','fail_reason'});
    disp(fail_table);
else
    fprintf('未修形点全部求解成功：%d/%d。\n', M, M);
end
fprintf('未修形齿面数据预计算完成。\n');

%% Phase 6 & 7: 修形轨迹面生成与多点多系数布尔切削批量判断
% -------------------------------------------------------------------------
if run_mode == 1 || run_mode == 3
fprintf('\n--- 阶段 6 & 7: 多系数与多点布尔切削批量判断 ---\n');

% 定义离散 phi_s 范围，u_s范围应在每个网格点处单独定义
phi_s_scan = linspace(phi_s_min, phi_s_max, 40);
options = optimoptions('fsolve', 'Display', 'none', 'TolFun', 1e-6);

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
% =========================================================================

% 确保输出目录存在
% 说明：
% - P.PythonData_save_folder: 本次 run 的根输出目录
% - P.NormalDeviation_save_folder: 保存 n_results_*.txt 与 params_results_*.mat 的目录
if ~exist(P.PythonData_save_folder, 'dir')
    mkdir(P.PythonData_save_folder);
end
if ~exist(P.NormalDeviation_save_folder, 'dir')
    mkdir(P.NormalDeviation_save_folder);
end

% 遍历所有修形系数样本
total_tic = tic; % 记录所有系数样本的总用时
for idx_k = 1:length(k_exprs)
    coeff_tic = tic; % 记录当前系数样本的用时
    fprintf('正在处理第 %d/%d 个修形系数样本...\n', idx_k, length(k_exprs));
    k_expr = k_exprs{idx_k}; 
    
    % 1. 计算并打印 k_expr 在定义域内的最大修形量
    syms theta_s real
    k_func = matlabFunction(k_expr, 'Vars', theta_s);
    theta_test = linspace(theta_s_min, theta_s_max, 1000);
    max_k = max(k_func(theta_test));
    fprintf('  当前 k_expr 最大修形量: %.6f\n', max_k);
    
    % 2. 生成当前系数的修形蜗杆轨迹面符号表达式与数值函数
    fprintf('  正在求解最大法向偏移量...\n');
    worm_expr = solveWormPointYZ(P, k_expr);
    syms phi_s u_s t real
    worm_func = matlabFunction(worm_expr, 'Vars', [phi_s, theta_s, u_s, t]);
    
    % [保留注释代码]: 单独可视化检查 worm_expr 空间曲面 (直接使用 fsurf)===========
    % =========================================================================
    % phi_range = [-0.1, 0.1];
    % theta_range = [theta_s_min, theta_s_max];
    % test_us_array = linspace(-47, -43, 5); % 示例 u_s 范围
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
    
    % 3. 遍历所有网格点，求解该系数下的最大偏差
    n_array = zeros(M, 1);
    params_array = zeros(M, 4); % 记录 [u_s, phi_s, theta_s, t]
    
    for idx_p = 1:M
        % 1） 提取当前网格点的预计算数据
        y_p = unmodified_pts(idx_p).y_p;
        z_p = unmodified_pts(idx_p).z_p;
        P0 = unmodified_pts(idx_p).P0;
        n_vec = unmodified_pts(idx_p).n_vec;
        z_sp = unmodified_pts(idx_p).z_sp;
        theta_init = unmodified_pts(idx_p).theta_sp;
        
        % 2） 有效性检查：若该点在预计算阶段因超出边界等原因未求出初始解，则跳过
        if any(isnan(P0)) || any(isnan(n_vec)) || isnan(z_sp) || isnan(theta_init)
            n_array(idx_p) = NaN;
            params_array(idx_p, :) = [NaN, NaN, NaN, NaN];
            continue;
        end
        
        % 3） 确定砂轮轴向位置 u_s 的搜索范围
        % 根据预计算所得的目标网格点对应砂轮初始轴向位置 z_sp，在其附近 [-1, 1] 范围内均匀离散 20 个点
        us_array = linspace(z_sp - 1, z_sp + 1, 20); 
        
        % 4） 初始化用于记录最大法向偏差及最优参数的变量
        max_abs_n = 0;
        best_n = 0;
        best_us = [];
        best_intersection_params = [];
        
        % 5） 可视化准备：判断是否为最后一个系数样本的最后一个网格点
        % 仅针对此特定情况，记录所有的交点数据，以便在 Phase 8 进行 3D 动态轨迹可视化
        is_last_point = (idx_p == M && idx_k == length(k_exprs));
        if is_last_point
            all_intersections = [];
            best_intersection = [];
        end
        
        % 6） 核心双层嵌套循环：在离散的 u_s 和 phi_s 网格中寻找最大法向偏差量
        for i = 1:length(us_array)
            us_val = us_array(i);  % 当前外层遍历的砂轮轴向位置 u_s
            for j = 1:length(phi_s_scan)
                phi_val = phi_s_scan(j);  % 当前内层遍历的蜗杆旋转角 phi_s
                
                % 构造待求解的非线性方程组
                % 目标函数：网格点沿法向向量延伸 (P0 + n_val * n_vec) 与 蜗杆刀具曲面方程相交
                % 待求解变量 vars = [n_val (法向偏差量), t (时间变量), theta_s (展角)]
                fun = @(vars) (P0 + vars(1) * n_vec) - worm_func(phi_val, vars(3), us_val, vars(2));
                
                % 设置 fsolve 的初始猜测值：[n_val=0, t=0, theta_s=预计算初始角]
                init_guess = [0, 0, theta_init];
                
                % 调用 fsolve 求解非线性方程组
                [sol, fval, exitflag] = fsolve(fun, init_guess, options);
                
         % 7） 评估求解结果
         % exitflag > 0 表示算法成功收敛，norm(fval) < 1e-4 表示残差满足高精度要求
                if exitflag > 0 && norm(fval) < 1e-4
                    n_val = sol(1);      % 求解所得的法向偏差量
                    t_sol = sol(2);      % 求解所得的时间离散变量
                    theta_sol = sol(3);  % 求解所得的砂轮接触角
                    
                    % 记录有效交点用于可视化
                    if is_last_point
                        intersection_pt = P0 + n_val * n_vec;
                        all_intersections = [all_intersections, intersection_pt]; 
                    end
                    
          % 8） 更新最大法向偏差量记录
          % 寻找当前网格点在所有 (u_s, phi_s) 组合下，产生的最大偏差量
                    if n_val > max_abs_n
                        max_abs_n = n_val;
                        best_n = n_val;
                        best_us = us_val;
                        best_intersection_params = [phi_val, theta_sol, t_sol];
                        
                        % 记录最大偏差对应的交点坐标（用于可视化突出显示）
                        if is_last_point
                            best_intersection = P0 + n_val * n_vec;
                        end
                    end
                end
            end
        end
        
          % 9） 保存当前网格点的最优结果
        if isempty(best_us)
            % 如果遍历完所有 (u_s, phi_s) 都没有找到收敛解，输出警告并将结果记为 NaN
            fprintf('    警告: 网格点 %d (y=%.2f, z=%.2f) 未找到收敛解。\n', idx_p, y_p, z_p);
            n_array(idx_p) = NaN;
            params_array(idx_p, :) = [NaN, NaN, NaN, NaN];
        else
            % 记录成功找到的最大法向偏差量，及其对应的 4 个关键参数: [u_s, phi_s, theta_s, t]
            n_array(idx_p) = round(best_n,3);
            params_array(idx_p, :) = [best_us, best_intersection_params(1), best_intersection_params(2), best_intersection_params(3)];
        end
    end

    % 4. 提取所有的 n 按固定顺序组成列向量，存储为 .txt 文件
    if save_boolean_results
        txt_filename = sprintf('n_results_%d.txt', idx_k);
        txt_filepath = fullfile(P.NormalDeviation_save_folder, txt_filename);
        writematrix(n_array, txt_filepath, 'Delimiter', '\t');
        fprintf('  系数 %d 的法向偏差向量已保存至: %s\n', idx_k, txt_filename);
        
        % （可选）保存包含具体参数的 mat 文件供后续分析
        mat_filename = sprintf('params_results_coeff_%d.mat', idx_k);
        mat_filepath = fullfile(P.NormalDeviation_save_folder, mat_filename);
        save(mat_filepath, 'n_array', 'params_array', 'grid_points');
    else
        fprintf('  当前为手动系数模式，跳过结果文件的本地保存。\n');
        disp('计算得到的法向偏差 (n_array):');
        disp(n_array');
        
        % 读取基准数据并计算误差
        if exist(ref_filepath, 'file')
            n_ref = readmatrix(ref_filepath);
            
            % 过滤掉 NaN 数据（如果两种方法在某些点上没有结果）
            valid_idx = ~isnan(n_array) & ~isnan(n_ref);
            n_calc = n_array(valid_idx);
            n_true = n_ref(valid_idx);
            
            if isempty(n_calc)
                fprintf('  警告: 没有共同的有效点用于计算误差。\n');
            else
                % 计算 MAE、MSE 和平均相对误差 (MRE)
                mae_val = mean(abs(n_calc - n_true));
                mse_val = mean((n_calc - n_true).^2);
                
                % 避免除以 0 导致 Inf，剔除基准值为 0 的点来计算相对误差
                non_zero_idx = abs(n_true) > 1e-10;
                if any(non_zero_idx)
                    mre_val = mean(abs((n_calc(non_zero_idx) - n_true(non_zero_idx)) ./ n_true(non_zero_idx))) * 100;
                else
                    mre_val = NaN;
                end
                
                % 提取文件名用于打印显示
                [~, ref_name, ref_ext] = fileparts(ref_filepath);
                fprintf('  与基准数据 (%s) 的误差比较:\n', [ref_name, ref_ext]);
                fprintf('    有效对比点数: %d / %d\n', sum(valid_idx), length(n_array));
                fprintf('    MAE (平均绝对误差): %.6f\n', mae_val);
                fprintf('    MSE (均方误差)    : %.6f\n', mse_val);
                % fprintf('    MRE (平均相对误差): %.4f%%\n', mre_val);
            end
        else
            fprintf('  警告: 未找到基准文件 %s，跳过误差计算。\n', ref_filepath);
        end
    end
    
    % 记录当前系数样本的用时
    coeff_time = toc(coeff_tic);
    fprintf('  完成第 %d 个样本处理，用时: %.2f 秒。\n', idx_k, coeff_time);
end
% 记录所有系数样本的总用时
total_time = toc(total_tic);
fprintf('布尔切削批量判断完成，所有样本总计用时: %.2f 秒。\n', total_time);

%% Phase 8: 求交过程与结果动态可视化 (默认对最后一个系数的最后一个点生效)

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
% fprintf('目标点 (y=%.2f, z=%.2f) 处的最大法向偏差 n = %.6f\n', y_p, z_p, best_n);
% if ~isempty(best_us)
%     fprintf('最大偏差对应参数: u_s=%.6f, phi_s=%.6f, theta_s=%.6f, t=%.6f\n', best_us, best_intersection_params(1), best_intersection_params(2), best_intersection_params(3));
% end
end % 结束 run_mode == 1 || run_mode == 3 判断

%% Phase 10: 基于修形点云的法向距离计算 (采用较高密度点云数据替代或补充 fsolve 解析求解)
if run_mode == 2
% 在此处导入修形面齿轮点云数据
mod_pt_cloud = readmatrix(mod_fg_filepath);
mod_pt_cloud = mod_pt_cloud(:, 1:3); % [X, Y, Z]
% mod_pt_cloud(:, 1) = -mod_pt_cloud(:, 1);

options_pt = struct();
options_pt.K_neighbors = 8; % KNN 的近邻点数
options_pt.max_iter = 100;
options_pt.tol = 1e-4;
options_pt.max_dist = 0.1; % 最大容忍半径，超过此距离认为点云外插无效

% 调用点云求交函数
[dn_array_pt, quality_flags, intersection_pts] = normalDistanceToPointCloud(unmodified_pts, mod_pt_cloud, options_pt);

% % 验证 intersection_pts 是否“在原修形齿面上”
% opt_v = struct();
% opt_v.K_neighbors = 12;
% opt_v.rms_factor = 3;
% opt_v.abs_tol = 1e-4;
% opt_v.max_dist = 0.1;
% 
% [pass_mask, r_abs, rms_fit, d_nn] = validateIntersectionPtsOnPointCloud( ...
%     intersection_pts, mod_pt_cloud, opt_v);
% 
% fprintf('交点总数=%d，通过=%d\n', sum(all(~isnan(intersection_pts),2)), nnz(pass_mask));


% 输出法向距离.txt文件
dn_out_folder = fullfile(base_folder, 'Datas', 'PointCloud_Samples_for_MachineLearning');
if ~exist(dn_out_folder, 'dir')
    mkdir(dn_out_folder);
end

% 提取输入文件名（去掉后缀），动态拼接输出文件名
[~, name_part, ~] = fileparts(mod_fg_filepath);
dn_out_filename = sprintf('dn_array_pt_%s.txt', name_part);
dn_out_file = fullfile(dn_out_folder, dn_out_filename);

dn_array_pt_rounded = round(dn_array_pt, 3);
fid = fopen(dn_out_file, 'w');
if fid < 0
    error('无法打开输出文件: %s', dn_out_file);
end
fprintf(fid, '%.3f\n', dn_array_pt_rounded);
fclose(fid);
fprintf('点云特征提取完成，法向偏差向量已保存至: %s\n', dn_out_file);
end % 结束 run_mode == 2 判断
% =========================================================================
