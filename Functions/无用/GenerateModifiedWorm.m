function [ModifiedWorm, Worm_left_norchange, Worm_right_norchange, Worm_left_n, Worm_right_n] = GenerateModifiedWorm( ...
    rbs, m_theta, theta_s_star_array, theta_s0, i_ws, lambda_w, Ews, m_phi, phi_s_array, k_normal, saveFolder, enableExportTXT)

% =========================================================================
% 功能：生成左右修形砂轮点坐标和对应法向量，并以 SolidWorks 曲线格式导出
%
% 输入参数：
%   - rbs               : 半径参数
%   - m_theta           : theta 样本数
%   - theta_s_star_array: theta 角数组
%   - theta_s0          : theta 初始值
%   - i_ws              : 相位倍数
%   - lambda_w          : 倾斜角
%   - Ews               : 平移量
%   - m_phi             : phi 样本数
%   - phi_s_array       : phi 角数组
%   - k_normal          : 法向模式参数
%   - saveFolder        : 保存路径（导出点文件）
%   - enableExportTXT   : 是否导出 sldcrv 曲线格式（true/false）
%
% 输出参数：
%   - ModifiedWorm         : 合并的左右点集
%   - Worm_left_norchange  : 左侧点坐标 (3×N)
%   - Worm_right_norchange : 右侧点坐标 (3×N)
%   - Worm_left_n          : 左侧法向量 (3×N)
%   - Worm_right_n         : 右侧法向量 (3×N)
% =========================================================================

    Worm_left_norchange = [];
    Worm_right_norchange = [];
    Worm_left_n = [];
    Worm_right_n = [];

    for theta_s = theta_s_star_array(:)'
        for phi_s = phi_s_array
            [~, n_vec_left, pt_w_left_norchange, ...
             ~, n_vec_right, pt_w_right_norchange] = ...
                cal_pt_w(rbs, theta_s, theta_s0, i_ws, lambda_w, Ews, phi_s, k_normal);

            Worm_left_norchange  = [Worm_left_norchange,  pt_w_left_norchange];
            Worm_right_norchange = [Worm_right_norchange, pt_w_right_norchange];
            Worm_left_n          = [Worm_left_n,          n_vec_left];
            Worm_right_n         = [Worm_right_n,         n_vec_right];
        end
    end

    ModifiedWorm = [Worm_left_norchange, Worm_right_norchange];

    % reshape 成 phi × theta 的格式，便于导出和可视化
    X_left  = reshape(Worm_left_norchange(1,:), m_phi, m_theta);
    Y_left  = reshape(Worm_left_norchange(2,:), m_phi, m_theta);
    Z_left  = reshape(Worm_left_norchange(3,:), m_phi, m_theta);

    X_right = reshape(Worm_right_norchange(1,:), m_phi, m_theta);
    Y_right = reshape(Worm_right_norchange(2,:), m_phi, m_theta);
    Z_right = reshape(Worm_right_norchange(3,:), m_phi, m_theta);

    % === 可视化 ===
    figure;
    s1 = surf(X_left, Y_left, Z_left, Z_left);
    shading interp;
    colormap(jet);
    hold on;

    s2 = surf(X_right, Y_right, Z_right, Z_right);
    shading interp;
    colormap(turbo);
    set(s2, 'FaceAlpha', 0.5);

    colorbar;
    xlabel('X'); ylabel('Y'); zlabel('Z');
    title('对称生成的 Worm\_norchange');
    axis equal;
    view(3);

    % === 可选导出为 IBL 曲线格式（.ibl） ===
    if enableExportTXT
        if ~exist(saveFolder, 'dir')
            mkdir(saveFolder);
        end
        export_ibl(X_left,  Y_left,  Z_left,  fullfile(saveFolder, 'Worm_left_SW.ibl'));
        export_ibl(X_right, Y_right, Z_right, fullfile(saveFolder, 'Worm_right_SW.ibl'));
    end

    % === 附加检查图：右侧 Worm 按 theta_s 为主方向的曲线可视化 ===
    figure; hold on;
    for j = 1:m_theta
        plot3(X_right(:,j), Y_right(:,j), Z_right(:,j), 'LineWidth', 1.0);
    end
    axis equal;
    title('右侧 Worm 曲线 - theta\_s 为主方向');
    xlabel('X'); ylabel('Y'); zlabel('Z');
    grid on;
end


function export_ibl(X, Y, Z, save_path)
    % 将点阵导出为 Creo 支持的 .ibl 格式
    [m, n] = size(X);
    fid = fopen(save_path, 'w');
    fprintf(fid, 'open arclength\r\n');

    for j = 1:n
        fprintf(fid, 'Begin section\r\n');
        fprintf(fid, 'Begin Curve\r\n');
        for i = 1:m
            fprintf(fid, '%.4f %.4f %.4f\r\n', X(i,j), Y(i,j), Z(i,j));
        end
        % fprintf(fid, 'End Curve\r\n');
    end

    fclose(fid);
end