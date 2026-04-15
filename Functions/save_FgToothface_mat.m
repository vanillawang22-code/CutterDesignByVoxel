function save_FgToothface_mat(FgWorkface_matrix, FgTransitionface_matrix, ...
    theta_s_workface_sol_matrix, phi_s_workface_sol_matrix, ...
    phi_s_transface_sol_matrix, count1, count2, save_folder)
% save_FgToothface_mat:
% 分别保存 FgToothface / theta_s / phi_s（工作面与过渡面）为多个 .mat 文件（变量名动态）
%
% 输入参数：
%   - FgWorkface_matrix, FgTransitionface_matrix: 齿面点数据
%   - theta_s_workface_sol_matrix, phi_s_workface_sol_matrix: 工作面解向量
%   - phi_s_transface_sol_matrix: 过渡面 phi_s 解向量
%   - count1, count2: 用于命名
%   - save_folder: 文件夹路径

    % 拼接齿面点
    FgToothface_combined = [FgWorkface_matrix, FgTransitionface_matrix];

    % 创建保存路径（若不存在）
    if ~exist(save_folder, 'dir')
        mkdir(save_folder);
    end

    % -------- 保存 FgToothface --------
    var1_name = sprintf('FgToothface_intergration_%d_%d', count1, count2);
    file1 = fullfile(save_folder, [var1_name '.mat']);
    S1.(var1_name) = FgToothface_combined;
    save(file1, '-struct', 'S1');
    fprintf('✅ 已保存齿面点：%s\n', file1);

    % -------- 保存 theta_s --------
    var2_name = sprintf('theta_s_workface_intergration_%d_%d', count1, count2);
    file2 = fullfile(save_folder, [var2_name '.mat']);
    S2.(var2_name) = theta_s_workface_sol_matrix;
    save(file2, '-struct', 'S2');
    fprintf('✅ 已保存 theta_s 解：%s\n', file2);

    % -------- 保存 phi_s（工作面）--------
    var3_name = sprintf('phi_s_workface_intergration_%d_%d', count1, count2);
    file3 = fullfile(save_folder, [var3_name '.mat']);
    S3.(var3_name) = phi_s_workface_sol_matrix;
    save(file3, '-struct', 'S3');
    fprintf('✅ 已保存工作面 phi_s 解：%s\n', file3);

    % -------- 保存 phi_s（过渡面）--------
    var4_name = sprintf('phi_s_transface_intergration_%d_%d', count1, count2);
    file4 = fullfile(save_folder, [var4_name '.mat']);
    S4.(var4_name) = phi_s_transface_sol_matrix;
    save(file4, '-struct', 'S4');
    fprintf('✅ 已保存过渡面 phi_s 解：%s\n', file4);
end
