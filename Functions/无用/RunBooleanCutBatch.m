function [GearBody, stats] = RunBooleanCutBatch(GearBody, u_s_array, phi_s_array, ...
                                theta_s_star_array, k_normal_array, n_t, ...
                                rbs, theta_s0, i_ws, lambda_w, Ews, ...
                                omega_w, Ns, i_2w, n_time_samples, ...
                                fg_resample_y_max, fg_resample_y_min, ...
                                alpha_val)
% RunBooleanCutBatch:
% 对齿体 GearBody 执行多组 alphaShape 布尔切割，并记录运行时间和切除信息
%
% 输入参数：
%   GearBody             - 初始齿面点数据 (Nx3)
%   u_s_array, phi_s_array, theta_s_star_array, k_array - 扫描参数数组
%   rbs, theta_s0, i_ws, lambda_w, Ews, omega_w, Ns, i_2w - 轨迹体生成参数
%   n_time_samples, fg_resample_y_max, fg_resample_y_min - 插值参数
%   alpha_val            - alphaShape 阈值
%
% 输出参数：
%   GearBody             - 最终齿体点数据
%   stats                - 结构体，包含时间信息和点数变化

    t_all_tic = tic;

    initial_point_count = size(GearBody, 1);

    % 初始化总计时间
    total_GenerateWormTime = 0;
    total_AlphaTime = 0;
    total_BoolTime = 0;

    for u_s_idx = 1:length(u_s_array)
        t_u_start = tic;
        u_s = u_s_array(u_s_idx);
        fprintf("🌀 正在执行 u_s_idx = %d 的布尔运算...\n", u_s_idx);

        u_GenerateWormTime = 0;
        u_AlphaTime = 0;
        u_BoolTime = 0;

        for phi_s_idx = 1:length(phi_s_array)
            phi_s = phi_s_array(phi_s_idx);
            t_phi_start = tic;
            WormTraceBody = [];

            % == 轨迹体生成 ==
            t_generateworm = tic;
            for theta_idx = 1:length(theta_s_star_array)
                    theta_s = theta_s_star_array(theta_idx);
                    k_normal = k_normal_array(theta_idx);  % 每个theta的独立k_normal
                    k_array = linspace(0, k_normal, n_t);   % 可自定义n_t
                for k_i = 1:length(k_array)
                    k = k_array(k_i);
                    traj_filtered = GenerateWormTraceBody(theta_s, u_s, ...
                                                rbs, theta_s0, i_ws, lambda_w, Ews, ...
                                                phi_s, k, omega_w, Ns, i_2w, n_time_samples, ...
                                                fg_resample_y_max, fg_resample_y_min);
                    WormTraceBody = [WormTraceBody, traj_filtered];
                end
            end
            GenerateWormTime = toc(t_generateworm);
            u_GenerateWormTime = u_GenerateWormTime + GenerateWormTime;

            % == 构造 alphaShape ==
            t_alpha = tic;
            P = WormTraceBody';  % 3×N → N×3

            % ======================== 解决方案代码 ========================
            % 在调用 alphaShape 之前，主动移除重复点。
            % 'rows' 选项确保按点（即按行）进行唯一性检查。
            % 'stable' 选项保持点的原始顺序，这对于某些算法可能很重要。
            P = unique(P, 'rows', 'stable'); 
            % ============================================================
            
            shp = alphaShape(P, alpha_val);
            AlphaTime = toc(t_alpha);
            u_AlphaTime = u_AlphaTime + AlphaTime;

            % == 执行布尔运算 ==
            t_bool = tic;
            [GearRemain, ~, ~, idxRemoved] = BooleanCutByAlphaShape(GearBody, shp);
            BoolTime = toc(t_bool);
            u_BoolTime = u_BoolTime + BoolTime;

            % fprintf('布尔运算切除点数: %d / %d\n', length(idxRemoved), size(GearBody, 1));
            GearBody = GearRemain;

            t_phi = toc(t_phi_start);
            % fprintf(['^v^ phi_s_idx = %d 层级总耗时: %.4f 秒，其中：' ...
            %          '轨迹体生成 %.4f s, AlphaShape %.4f s, 布尔 %.4f s\n'], ...
            %          phi_s_idx, t_phi, GenerateWormTime, AlphaTime, BoolTime);
        end

        t_u = toc(t_u_start);
        fprintf(['✅ u_s_idx = %d 全部完成，总耗时 %.4f 秒，其中：' ...
                 '轨迹体生成 %.4f s, AlphaShape %.4f s, 布尔 %.4f s\n\n'], ...
                 u_s_idx, t_u, u_GenerateWormTime, u_AlphaTime, u_BoolTime);

        total_GenerateWormTime = total_GenerateWormTime + u_GenerateWormTime;
        total_AlphaTime = total_AlphaTime + u_AlphaTime;
        total_BoolTime = total_BoolTime + u_BoolTime;
    end

    final_point_count = size(GearBody, 1);
    removed_points_total = initial_point_count - final_point_count;
    t_all = toc(t_all_tic);

    % 输出汇总信息
    fprintf(['🏁 全部 u_s_idx 完成，总耗时 %.4f 秒\n' ...
             '    ⏱ 总轨迹体生成时间：%.4f 秒\n' ...
             '    ⏱ 总 AlphaShape 时间：%.4f 秒\n' ...
             '    ⏱ 总布尔运算时间：%.4f 秒\n' ...
             '    🧮 总切除点数：%d / %d (%.2f%%)\n'], ...
             t_all, total_GenerateWormTime, total_AlphaTime, total_BoolTime, ...
             removed_points_total, initial_point_count, ...
             100 * removed_points_total / initial_point_count);

    % 输出结构体
    stats = struct(...
        'totalTime', t_all, ...
        'GenerateWormTime', total_GenerateWormTime, ...
        'AlphaTime', total_AlphaTime, ...
        'BoolTime', total_BoolTime, ...
        'initialPointCount', initial_point_count, ...
        'finalPointCount', final_point_count, ...
        'removedPoints', removed_points_total, ...
        'removedPercent', 100 * removed_points_total / initial_point_count ...
    );
end
