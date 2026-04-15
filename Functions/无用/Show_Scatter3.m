function Show_Scatter3(varargin)
%SHOW_SCATTER3 在单个三维坐标轴上可视化1至5个点集 (版本 4.0)。
%
%   v4.0 版本新增了对坐标轴样式的可选控制：
%   1. [新增] 可在所有参数的最后添加 'ae' 字符串开关。
%      如果提供了 'ae'，函数将执行 axis tight, equal, vis3d。
%      默认情况下不执行，以提供更灵活的视图。
%   2. 自动获取输入变量名作为图例，并支持表达式回退。
%   3. 支持 'filled' 和 'unfilled' 填充选项。
%   4. 优化坐标轴样式为 'box on'。
%
%   语法:
%   Show_Scatter3(P1, C1, ..., Pn, Cn, ..., 'ae')
%
%   输入参数:
%   P (必需)      - 点集矩阵 (N*3 or 3*N)。
%   C_S_F(可选)   - 颜色、大小、填充等属性。
%   'ae' (可选)   - 字符串开关，必须是最后一个参数。用于启用增强的
%                   坐标轴设置 (tight, equal, vis3d)。
%
%   示例:
%   data1 = randn(50,3); data2 = rand(50,3)+3;
%   % 1. 默认坐标轴
%   Show_Scatter3(data1, 'r', data2, 'b');
%   % 2. 启用增强坐标轴
%   Show_Scatter3(data1, 'r', data2, 'b', 'ae');

% --- 1. 参数校验和开关检测 ---
if isempty(varargin)
    error('错误: 至少需要输入一个点集。');
end

% [新增] 检测并处理位于末尾的 'ae' 开关
enable_axis_enhancements = false;
if ischar(varargin{end}) && strcmpi(varargin{end}, 'ae')
    enable_axis_enhancements = true;
    varargin(end) = []; % 从参数列表中移除开关
end

% 在移除开关后再次检查是否还有数据
if isempty(varargin)
    error('错误: 在指定 ''ae'' 开关时，仍需提供至少一个点集。');
end

% --- 2. 初始化图形环境 ---
figure; 
hold on; 

% --- 3. 定义默认值和辅助变量 ---
% (此部分与 v3.0 相同)
default_colors = {'b', 'r', 'g', 'y', 'm'}; 
plot_count = 0;
plot_handles = [];
legend_names = {};

% --- 4. 解析并绘制每个点集 ---
% (此部分循环逻辑与 v3.0 完全相同)
i = 1;
while i <= length(varargin)
    if ~isnumeric(varargin{i}) || ndims(varargin{i}) ~= 2
        hold off; error('错误: 第 %d 个输入参数必须是二维数值矩阵 (点集)。', i);
    end
    
    plot_count = plot_count + 1;
    if plot_count > 5
        warning('警告: 最多只支持绘制5个点集。后续输入将被忽略。'); break;
    end
    
    var_name = inputname(i);
    if isempty(var_name)
        current_legend_name = sprintf('Point Set %d', plot_count);
    else
        current_legend_name = replace(var_name, '_', '\_');
    end

    points = varargin{i};
    [rows, cols] = size(points);
    if cols ~= 3
        if rows == 3, points = points';
        else
            hold off; error('错误: 点集矩阵维度必须是 N*3 或 3*N。针对对象: %s', current_legend_name);
        end
    end
    
    current_color = default_colors{plot_count};
    current_size = 10;
    is_filled = true;
    
    i = i + 1;
    if i <= length(varargin) && ischar(varargin{i}) && length(varargin{i})==1
        color_char = lower(varargin{i});
        if color_char == 'd', current_color = 'k';
        elseif ismember(color_char, {'r', 'b', 'g', 'y'}), current_color = color_char;
        end; i = i + 1;
    end
    if i <= length(varargin) && isnumeric(varargin{i}) && isscalar(varargin{i})
        current_size = varargin{i}; i = i + 1;
    end
    if i <= length(varargin) && ischar(varargin{i}) && (strcmpi(varargin{i}, 'filled') || strcmpi(varargin{i}, 'unfilled'))
        if strcmpi(varargin{i}, 'unfilled'), is_filled = false; end; i = i + 1;
    end
    
    if is_filled
        h = scatter3(points(:,1), points(:,2), points(:,3), current_size, current_color, 'filled');
    else
        h = scatter3(points(:,1), points(:,2), points(:,3), current_size, current_color);
    end
    
    plot_handles(end+1) = h;
    legend_names{end+1} = current_legend_name;
end

% --- 5. 设置最终的图形属性 ---
hold off; 
box on;       

% [改进] 根据开关状态条件化执行坐标轴命令
if enable_axis_enhancements
    axis tight;
    axis equal;
    axis vis3d;
end

xlabel('X');
ylabel('Y');
zlabel('Z');
grid on;
view(3);
title('3D Visualization');

if ~isempty(plot_handles)
    legend(plot_handles, legend_names, 'Location', 'northeast');
end

end
