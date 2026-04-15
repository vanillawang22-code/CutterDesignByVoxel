function save_GearBody_AfterASB_mat(GearBody_final, k_normal, m_theta, m_us, m_phi, ...
                                     alpha_val, d1, d2, save_folder)
% save_GearBody_final_mat:
% 保存 GearBody_final .mat 文件（变量名动态）
%
% 输入参数：
%   - GearBody_final: 齿面点数据
%   - m_theta, m_us, m_phi, k_t, alpha_t： 各参数设置量
%   - save_folder: 文件夹路径
%   - d1、d2：面齿轮基础齿面点density参数

    % 创建保存路径（若不存在）
    if ~exist(save_folder, 'dir')
        mkdir(save_folder);
    end

    % -------- 保存 GearBody_final --------
    k_normal_str = strrep(sprintf('%.2f', k_normal), '.', '_');
    alpha_val_str = strrep(sprintf('%.2f', alpha_val), '.', '_'); % 将0.05转成'0_05'
    var1_name = sprintf('GearBodyAfterASB_k%s_theta%d_us%d_phi%d_alpha%s_%d_%d', ...
                    k_normal_str, m_theta, m_us, m_phi, alpha_val_str, ...
                    d1,d2);

    file1 = fullfile(save_folder, [var1_name '.mat']);
    S1.(var1_name) = GearBody_final;
    save(file1, '-struct', 'S1');
    fprintf('✅ 已保存ASB后齿面点：%s\n', file1);