function batchFormatTxtFiles(source_folder, output_folder, significant_digits)
% batchFormatTxtFiles 批量读取、格式化并保存文本文件中的数值数据。
%
% 语法:
%   batchFormatTxtFiles(source_folder, output_folder)
%   batchFormatTxtFiles(source_folder, output_folder, significant_digits)
%
% 描述:
%   该函数扫描 source_folder 中的所有 .txt 文件，读取其中的数值矩阵，
%   将所有数值格式化为指定的有效数字位数（默认为3），然后将结果
%   以相同的文本格式保存到 output_folder 中，文件名保持不变。
%
%   依赖项: 本函数需要 formatMatrixToPrecision.m 在MATLAB路径中。
%
% 输入参数:
%   source_folder      - (char/string) 包含原始 .txt 文件的文件夹路径。
%   output_folder      - (char/string) 用于存放格式化后文件的目标文件夹路径。
%                        如果不存在，函数会自动创建。
%   significant_digits - (可选, 标量整数, 默认为 3) 
%                        希望保留的有效数字位数。
%
% See also: dir, fullfile, readmatrix, mkdir, fopen, fprintf, fclose, formatMatrixToPrecision

% --- 1. 参数校验和默认值设置 ---
if nargin < 2
    error('至少需要两个输入参数: source_folder 和 output_folder。');
end
if nargin < 3
    significant_digits = 3; % 默认格式化为3位有效数字
end

% --- 2. 验证路径和文件 ---
if ~isfolder(source_folder)
    error('源文件夹 "%s" 不存在。请检查路径。', source_folder);
end

% 检查并创建输出文件夹
if ~isfolder(output_folder)
    fprintf('目标文件夹 "%s" 不存在，正在创建...\n', output_folder);
    mkdir(output_folder);
end

% 获取源文件夹中所有 .txt 文件的列表
file_list = dir(fullfile(source_folder, '*.txt'));
num_files = length(file_list);

if num_files == 0
    warning('在源文件夹 "%s" 中未找到任何 .txt 文件。', source_folder);
    return;
end

fprintf('--- 开始处理 %d 个 .txt 文件 ---\n', num_files);
fprintf('源文件夹: %s\n', source_folder);
fprintf('目标文件夹: %s\n', output_folder);
fprintf('处理精度: %d 位有效数字\n\n', significant_digits);

% --- 3. 主循环：遍历、读取、处理、写入 ---
tic_batch = tic;
for i = 1:num_files
    current_filename = file_list(i).name;
    source_filepath = fullfile(source_folder, current_filename);
    output_filepath = fullfile(output_folder, current_filename);
    
    fprintf('(%d/%d) 正在处理: %s\n', i, num_files, current_filename);
    
    try
        % --- a) 读取原始数据 ---
        % readmatrix 是读取纯数字文本文件的最佳选择
        original_data = readmatrix(source_filepath);
        
        if isempty(original_data)
            warning('文件 "%s" 为空或不包含可读的数值数据，已跳过。', current_filename);
            continue;
        end

        % --- b) 调用核心模块进行格式化 ---
        formatted_data = formatMatrixToPrecision(original_data, significant_digits);
        
        % --- c) 写入格式化后的数据 ---
        % 使用 fprintf 来精确控制输出的文本格式
        [num_rows, num_cols] = size(formatted_data);
        
        % 创建可重用的格式化字符串，例如 '%.3g %.3g %.3g\n'
        formatSpec = [repmat('%.3g ', 1, num_cols - 1), '%.3g\n'];
        
        fileID = fopen(output_filepath, 'w');
        if fileID == -1
            error('无法打开目标文件进行写入: %s', output_filepath);
        end
        
        % 使用转置和单一fprintf调用以提高效率
        fprintf(fileID, formatSpec, formatted_data');
        
        fclose(fileID);
        
    catch ME
        warning('处理文件 "%s" 时发生错误: %s\n跳过此文件。', current_filename, ME.message);
        % 确保在出错时文件句柄被关闭
        if exist('fileID', 'var') && fileID ~= -1
            fclose(fileID);
        end
    end
end
elapsed_time = toc(tic_batch);

fprintf('\n--- 批量处理完成 ---\n');
fprintf('成功处理并保存了 %d 个文件。\n', num_files);
fprintf('总耗时: %.2f 秒。\n', elapsed_time);

end

