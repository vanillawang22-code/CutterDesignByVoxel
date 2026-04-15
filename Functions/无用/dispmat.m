function dispmat(matrix, decimal_places)
% DISPMAT 以自定义的小数位数来格式化并显示矩阵。
%
%   用法:
%   dispmat(matrix)
%       以默认的5位小数精度显示矩阵。
%
%   dispmat(matrix, decimal_places)
%       以指定的 decimal_places (小数位数) 来显示矩阵。
%
%   示例 1 (使用默认精度):
%       A = rand(2,3);
%       dispmat(A);
%
%   示例 2 (使用自定义精度):
%       B = eye(3) * pi;
%       dispmat(B, 8);
%
%   另请参阅 FPRINTF, SPRINTF, NARGIN。

% --- 参数处理与验证 ---

% 1. 检查第二个参数 (decimal_places) 是否已提供。
%    nargin 是一个特殊变量，用于记录函数输入的参数数量。
if nargin < 2
    decimal_places = 5; % 如果未提供，则将默认值设置为 5。
end

% 2. 为确保函数的稳健性，对输入进行验证。
if ~isnumeric(matrix) || ~ismatrix(matrix)
    error('输入1必须是一个数值矩阵。');
end
if ~isnumeric(decimal_places) || ~isscalar(decimal_places) || decimal_places < 0 || floor(decimal_places) ~= decimal_places
    error('输入2 (decimal_places) 必须是一个非负整数标量。');
end


% --- 核心逻辑 ---

% 1. 动态地创建格式化指令字符串。
%    这是使函数具备灵活性的关键步骤。
%    '%%' 用于在最终的字符串中输出一个字面意义上的 '%' 字符。
%    '%d' 是一个占位符，将被整数变量 'decimal_places' 的值所替代。
%    '\t' 是一个制表符，用于实现列的对齐。
format_spec = sprintf('%%.%df\t', decimal_places);

% 2. 获取矩阵的行数。
[rows, ~] = size(matrix);

% 3. 循环并打印格式化后的矩阵。
for i = 1:rows
    % fprintf 函数可以一次性地将格式化指令应用于行向量中的所有元素，
    % 这比在MATLAB中使用嵌套的for循环（即内层循环）更高效。
    fprintf(format_spec, matrix(i,:));
    fprintf('\n'); % 在每一行的末尾输出一个换行符，以确保矩阵正确换行。
end

end
