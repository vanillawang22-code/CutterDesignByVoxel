function saveCoeefs(valid_coeffs_matrix, save_folder, base_filename)
% saveCoeefs 将一个N-by-M矩阵的每一行保存为一个独立的文本文件。
%
% 语法:
%   saveCoeefs(valid_coeffs_matrix, save_folder, base_filename)
%
% 输入参数:
%   valid_coeffs_matrix   - (N-by-M double) 包含所有样本数据的矩阵。
%   save_folder - (char/string) 用于存放生成的txt文件的文件夹路径。
%   base_filename - (char/string) 文件名的前缀。
%
% 输出:
%   函数会在指定的 save_folder 中生成N个文件，文件名格式为:
%   '[base_filename]_sample_1.txt', '[base_filename]_sample_2.txt', ...
%
% 示例:
%   coeffs = rand(10, 5);
%   saveCoeefs(coeffs, './output_coeffs', 'my_coeffs');
%
% See also: writematrix, fullfile, mkdir, sprintf

% --- 1. 参数校验和文件夹准备 ---
if ~isfolder(save_folder)
    mkdir(save_folder);
    fprintf('已创建新文件夹: %s\n', save_folder);
end

% --- 2. 主循环，遍历矩阵的每一行 ---
[num_rows, ~] = size(valid_coeffs_matrix);
fprintf('准备从 %d x %d 矩阵中导出 %d 个样本文件...\n', ...
        size(valid_coeffs_matrix, 1), size(valid_coeffs_matrix, 2), num_rows);

tic;
% 对于文件I/O这种快速操作，简单的for循环通常比parfor更高效，
% 因为它避免了并行池的开销。
for i = 1:num_rows
    % --- 提取当前行 ---
    current_row_data = valid_coeffs_matrix(i, :);
    
    % --- 构建符合要求的文件名 ---
    % 格式: [base_filename]_sample_[index].txt
    % 例如: coeffs_sample_1.txt, coeffs_sample_2.txt ...
    output_filename = sprintf('%s_sample_%d.txt', base_filename, i);
    full_filepath = fullfile(save_folder, output_filename);
    
    % --- 将行向量写入文件 ---
    writematrix(current_row_data, full_filepath, 'Delimiter', ' ');
end
toc;

fprintf('--- 成功导出 %d 个系数文件至文件夹: %s ---\n', num_rows, save_folder);

end
