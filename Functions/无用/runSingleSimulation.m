function [outputs, stats] = runSingleSimulation(P, GearBody_original, k_array, grid_resolution, options)
%RUNSINGLESIMULATION 对单个样本执行完整的仿真和分析流程。
%
%   输入:
%       P                - 全局参数结构体
%       GearBody_original- 原始齿轮体模型
%       k_array          - 当前样本的运动误差系数k
%       grid_resolution  - 齿面拓扑图的网格分辨率
%       options          - CleanRightSurface_RansacLineMethod 的选项
%
%   输出:
%       outputs          - 包含所有输出数据的结构体
%       stats            - 包含各阶段耗时信息的结构体

    % --- 1. 输入验证 ---
    assert(all(k_array >= P.kb_gen.k_constraint(1) & k_array <= P.kb_gen.k_constraint(2)), ...
            '错误: 重建的k_array违反了物理约束！');
            
    % --- 2. 仿真核心：布尔切削运算 ---
    fprintf('  - 正在执行布尔运算...\n');
    [GearBody_ASB, boolean_stats] = RunBooleanCutBatch(GearBody_original, ...
                    P.sim.u_s_array, P.sim.phi_s_array, P.sim.theta_s_star_array, k_array, P.sim.n_t, ...
                    P.gear.rbs, P.kin.theta_s0, P.kin.i_ws, P.kin.lambda_w, P.gear.Ews, ...
                    P.process.omega_w, P.gear.Ns, P.kin.i_2w, P.sim.n_time_samples, ...
                    P.analysis.fg_resample_y_max, P.analysis.fg_resample_y_min, ...
                    P.analysis.alpha_val); % alpha_val 应在P中定义
    fprintf('  - 布尔运算完成。耗时: %.2f 秒。\n', boolean_stats.totalTime);

    % --- 3. 点云后处理：提取右齿面 ---
    [~, right_surface_pts] = CleanRightSurface_RansacLineMethod(GearBody_ASB, options);

    % --- 4. 拓扑分析：计算齿面误差图 ---
    fprintf('  - 正在计算齿面变动...\n');
    [Modi_map, y_vec, z_vec, ~, ~, mod_stats, ~] = CalculateModificationMap(P, ...
                    right_surface_pts, grid_resolution);
    fprintf('  - 齿面变动计算完成。耗时: %.3f 秒。\n', mod_stats.time_elapsed_sec);
    Modi_map = roundmat(Modi_map, 3);

    % --- 5. 结果格式化：创建表格 ---
    row_names = "z=" + string(z_vec);
    col_names = "y=" + string(y_vec);
    Modi_table = array2table(Modi_map, ...
        'RowNames', row_names, ...
        'VariableNames', col_names);
        
    % --- 6. 封装输出 ---
    outputs.GearBody_ASB       = GearBody_ASB;
    outputs.right_surface_pts  = right_surface_pts;
    outputs.Modi_map           = Modi_map;
    outputs.Modi_table         = Modi_table;
    outputs.row_names          = row_names;
    outputs.col_names          = col_names;
    
    stats.boolean_stats        = boolean_stats;
    stats.mod_map_stats        = mod_stats;
     
end