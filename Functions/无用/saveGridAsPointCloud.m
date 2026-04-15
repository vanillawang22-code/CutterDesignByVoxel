function saveGridAsPointCloud(modiMap, rowNames, colNames, saveFolder, baseFileName, sampleIndex, fileType)
%SAVEGRIDASPOINTCLOUD 将栅格数据转换为点云文件，并保存到指定文件夹。
%
%   该函数将二维数值矩阵及其坐标信息转换为N x 3的点云，
%   并根据指定的文件夹、基础文件名和样本索引生成唯一路径后保存。
%
%   语法:
%       saveGridAsPointCloud(modiMap, rowNames, colNames, saveFolder, baseFileName, sampleIndex, fileType)
%
%   输入参数:
%       modiMap (M x K double): 数值矩阵 (X坐标)。
%       rowNames (M x 1 cell): 包含Z坐标信息的单元格数组。
%       colNames (1 x K cell): 包含Y坐标信息的单元格数组。
%
%       saveFolder (char/string): 
%           要保存文件的目标文件夹路径。如果文件夹不存在，函数将尝试创建它。
%           例如: 'C:\Data\PointClouds' 或 './output/run_1'
%
%       baseFileName (char/string):
%           输出文件的基础名称，不包含样本索引和扩展名。
%           例如: 'experiment_A_scan'
%
%       fileType (char/string):
%           文件类型，支持 'txt' 或 'npy' (不区分大小写)。
%
%       sampleIndex (positive integer):
%           当前样本的索引号，用于生成唯一文件名。
%
%   示例:
%       % ... (创建模拟数据 modiMap, rowNames, colNames) ...
%
%       output_dir = 'processed_data/pointclouds';
%       base_name = 'simulation_run_A';
%       
%       % 在循环中处理多个样本
%       for i = 1:5
%           % ... (为第 i 个样本生成数据) ...
%           saveGridAsPointCloud(modiMap, rowNames, colNames, output_dir, base_name, 'npy', i);
%           % 这将生成文件: 
%           % processed_data/pointclouds/simulation_run_A_sample_1.npy
%           % processed_data/pointclouds/simulation_run_A_sample_2.npy
%           % ...
%       end
%
%   依赖项:
%       - 'npy' 文件类型需要 'npy-matlab' 库。


% --- 1. 输入参数验证 ---
arguments
    modiMap (:,:) {mustBeNumeric, mustBeReal}
    rowNames (:,1) string
    colNames (1,:) string
    saveFolder (1,1) string   % <-- 新增参数: 存储文件夹
    baseFileName (1,1) string % <-- 参数职责变更: 仅基础文件名
    sampleIndex (1,1) {mustBeNumeric, mustBeInteger, mustBePositive}
    fileType (1,1) string
end

% --- 函数主体 ---

% 将 fileType 转换为小写以便比较
fileType = lower(fileType);

% 维度匹配验证
[M, K] = size(modiMap);
if numel(rowNames) ~= M, error('modiMap 的行数与 rowNames 的元素个数不匹配。'); end
if numel(colNames) ~= K, error('modiMap 的列数与 colNames 的元素个数不匹配。'); end

fprintf('函数 saveGridAsPointCloud: 开始处理样本 %d...\n', sampleIndex);

% --- 2. 坐标解析 ---
z_tokens = regexp(rowNames, 'z=\s*(-?[\d.]+)', 'tokens', 'once');
if any(cellfun('isempty', z_tokens)), error('一个或多个 rowNames 无法解析Z坐标。'); end
z_coords = cellfun(@(c) str2double(c{1}), z_tokens);

y_tokens = regexp(colNames, 'y=\s*(-?[\d.]+)', 'tokens', 'once');
if any(cellfun('isempty', y_tokens)), error('一个或多个 colNames 无法解析Y坐标。'); end
y_coords = cellfun(@(c) str2double(c{1}), y_tokens)';

% --- 3. 构建点云 ---
[Y_grid, Z_grid] = meshgrid(y_coords, z_coords);
point_cloud = [reshape(modiMap, M*K, 1), reshape(Y_grid, M*K, 1), reshape(Z_grid, M*K, 1)];

fprintf('点云构建完成，总点数: %d\n', size(point_cloud, 1));

% --- 4. 生成最终文件路径并保存 ---

% 检查并创建输出文件夹
if ~exist(saveFolder, 'dir')
    fprintf('文件夹 "%s" 不存在，正在创建...\n', saveFolder);
    mkdir(saveFolder);
end

% 构建不带扩展名的完整文件路径
fileNameWithIndex = sprintf('%s_sample_%d', baseFileName, sampleIndex);
fullFilePathBase = fullfile(saveFolder, fileNameWithIndex);

switch fileType
    case 'txt'
        full_filename = strcat(fullFilePathBase, '.txt');
        fprintf('正在保存为 .txt 文件: %s\n', full_filename);
        writematrix(point_cloud, full_filename, 'Delimiter', ' ');
        
    case 'npy'
        if ~exist('writeNPY', 'file')
            error(['函数 "writeNPY" 未找到。请从以下地址下载 "npy-matlab" 库并添加到您的MATLAB路径:\n' ...
                   'https://www.mathworks.com/matlabcentral/fileexchange/50952-npy-matlab']);
        end
        full_filename = strcat(fullFilePathBase, '.npy');
        fprintf('正在保存为 .npy 文件: %s\n', full_filename);
        writeNPY(point_cloud, full_filename);
    
    otherwise
        error('不支持的文件类型: "%s"。有效选项为 ''txt'' 或 ''npy''。', fileType);
end

fprintf('样本 %d 的文件保存成功。\n\n', sampleIndex);

end
