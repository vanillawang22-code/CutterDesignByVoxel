function tree = buildFgYZKDTree(matFilePath, varName)
%BUILDFGYZKDTREE 读取面齿轮齿面点数据，并在 YZ 平面建立 KDTree
%   该函数用于从指定的 .mat 文件中读取齿面点表，提取 Y 和 Z 坐标建立 KDTree。
%   返回的 tree 结构体包含一个 query 方法，可快速查询任意目标点 (y,z)
%   在点云中的最近邻点，返回距离、最近点展成参数 z_s (closest_us) 及完整点信息。
%
% 语法:
%   tree = buildFgYZKDTree()
%   tree = buildFgYZKDTree(matFilePath)
%   tree = buildFgYZKDTree(matFilePath, varName)
%
% 输入参数:
%   matFilePath - [string/char] (可选) .mat 数据文件路径。默认值为当前项目
%                 根目录下的 'FaceGear_Toothface_points_table.mat'。
%   varName     - [string/char] (可选) 要读取的变量名。若不指定，将按优先级
%                 自动匹配: "T_surface_selected" -> "T_points_selected" -> "T_points_all"。
%
% 输出参数:
%   tree        - [struct] KDTree 数据结构体，包含以下核心字段：
%       * tree.query : 匿名函数，用法为 [distance, closest_us, idx, nearest_point] = tree.query(y, z, k)
%       * tree.T     : 经过清洗和验证的原始数据表 (table)
%       * tree.yz    : 用于建树的 Nx2 坐标矩阵 [y, z]
%
% 示例:
%   tree = buildFgYZKDTree();
%   [dist, u_c, idx, pt] = tree.query(10.5, -45.2);

if nargin < 1 || strlength(string(matFilePath)) == 0
    thisFile = mfilename('fullpath');
    projectRoot = fileparts(fileparts(thisFile));
    matFilePath = fullfile(projectRoot, 'Datas', 'FaceGear_Toothface_points_table.mat');
end
if nargin < 2
    varName = "";
end

%% 1) 加载 .mat 文件并确定目标变量
S = load(matFilePath);
names = fieldnames(S);
if strlength(string(varName)) > 0
    if ~isfield(S, char(varName))
        error("Variable '%s' not found in MAT file.", string(varName));
    end
    data = S.(char(varName));
else
    if numel(names) == 1
        data = S.(names{1});
    else
        % 默认匹配优先级，优先使用纯齿面点表
        preferred = ["T_surface_selected","T_points_selected","T_points_all"];
        picked = "";
        for i = 1:numel(preferred)
            if isfield(S, char(preferred(i)))
                picked = preferred(i);
                break
            end
        end
        if strlength(picked) == 0
            error("MAT file contains multiple variables. Specify varName explicitly. Available: %s", strjoin(string(names), ", "));
        end
        data = S.(char(picked));
    end
end

%% 2) 提取并验证数据表
[T, meta] = i_extract_table(data);
yz = [double(T.y), double(T.z)];

%% 3) 建立 KDTree (若环境不支持则退化为备用结构)
useKD = false;
searcher = [];
if exist('KDTreeSearcher', 'class') == 8
    searcher = KDTreeSearcher(yz, 'Distance', 'euclidean');
    useKD = true;
elseif exist('createns', 'file') == 2
    searcher = createns(yz, 'NSMethod', 'kdtree', 'Distance', 'euclidean');
    useKD = true;
end

%% 4) 封装返回结构体
tree = struct();
tree.matFilePath = string(matFilePath);
tree.source = meta;
tree.T = T;
tree.yz = yz;
tree.useKD = useKD;
tree.searcher = searcher;
tree.query = @(y, z, varargin) queryFgYZKDTree(tree, y, z, varargin{:});
end

%% 辅助函数
function [distance, closest_us, idx, nearest_point] = queryFgYZKDTree(tree, y, z, varargin)
%QUERYFGYZKDTREE 执行最近邻查询
%
% 输入:
%   tree - 主函数构建的 tree 结构体
%   y, z - 目标查询点的坐标
%   k    - (可选) 查询的最近邻点个数，默认为 1
%
% 输出:
%   distance      - 目标点到最近点的 YZ 平面欧氏距离
%   closest_us    - 最近点对应的展成参数 z_s
%   idx           - 最近点在数据表中的行索引
%   nearest_point - 包含该点完整信息的 struct (如 z_s, vd, phi_s, theta_s, x, y, z 等)

target = [double(y), double(z)];
k = 1;
if ~isempty(varargin)
    k = double(varargin{1});
end

if tree.useKD
    if isa(tree.searcher, 'KDTreeSearcher')
        [idx, distance] = knnsearch(tree.searcher, target, 'K', k);
    else
        [idx, distance] = knnsearch(tree.searcher, target, 'K', k);
    end
else
    % 环境无 KDTree 支持时的暴力搜索回退方案
    diffs = tree.yz - target;
    d2 = diffs(:, 1).^2 + diffs(:, 2).^2;
    if k <= 1
        [d2min, idx] = min(d2);
        distance = sqrt(d2min);
    else
        [d2s, order] = sort(d2, 'ascend');
        idx = order(1:k);
        distance = sqrt(d2s(1:k));
    end
end

closest_us = double(tree.T.z_s(idx));
nearest_point = table2struct(tree.T(idx, {'z_s','vd','phi_s','theta_s','theta_k','x','y','z','zone'}));
if k <= 1
    nearest_point = nearest_point(1);
end
end

function [T, meta] = i_extract_table(data)
%I_EXTRACT_TABLE 递归提取变量中的 table 数据
meta = struct();
if istable(data)
    T = data;
    meta.type = "table";
    meta.columns = string(T.Properties.VariableNames);
    T = i_validate_table(T);
    return
end

if isstruct(data)
    fields = fieldnames(data);
    if numel(fields) == 1
        [T, meta] = i_extract_table(data.(fields{1}));
        return
    end
    error("Unsupported struct format. Provide varName pointing to xyz array or table.");
end

error("Unsupported data type in MAT file.");
end

function T = i_validate_table(T)
%I_VALIDATE_TABLE 验证数据表是否包含必需列并清理无效(NaN/Inf)数据
need = ["zone","z_s","vd","phi_s","theta_s","theta_k","x","y","z"];
vnames = string(T.Properties.VariableNames);
missing = need(~ismember(need, vnames));
if ~isempty(missing)
    error("Table is missing required columns: %s", strjoin(missing, ", "));
end
mask = isfinite(double(T.y)) & isfinite(double(T.z));
mask = mask & isfinite(double(T.z_s)) & isfinite(double(T.vd));
mask = mask & isfinite(double(T.phi_s)) & isfinite(double(T.theta_s)) & isfinite(double(T.theta_k));
mask = mask & isfinite(double(T.x)) & isfinite(double(T.y)) & isfinite(double(T.z));
T = T(mask, :);
if height(T) == 0
    error("No valid rows after filtering.");
end
end

