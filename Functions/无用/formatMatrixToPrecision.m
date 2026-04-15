function formatted_matrix = formatMatrixToPrecision(input_matrix, significant_digits)
% formatMatrixToPrecision (版本 2 - 鲁棒性增强)
% 将矩阵中的每个元素四舍五入到指定的有效位数。
% 此版本增强了数值稳定性，能正确处理包括0在内的所有情况。
%
% 语法:
%   formatted_matrix = formatMatrixToPrecision(input_matrix, significant_digits)
%
% 输入参数:
%   input_matrix      - (任意大小的 double 矩阵) 需要进行格式化的原始矩阵。
%   significant_digits - (可选, 标量整数, 默认为 3) 
%                        希望保留的有效数字位数。必须为正整数。
%
% 输出:
%   formatted_matrix  - (double 矩阵) 经过精度格式化后的新矩阵。

% --- 1. 参数校验和默认值设置 ---
if nargin < 1, error('至少需要一个输入参数: input_matrix。'); end
if nargin < 2, significant_digits = 3; end
if ~(isnumeric(significant_digits) && isscalar(significant_digits) && ...
     significant_digits > 0 && floor(significant_digits) == significant_digits)
    error('significant_digits 必须是一个正整数标量。');
end

% --- 2. 核心算法 (版本 2)：基于 sprintf 的安全向量化转换 ---
% 这种方法利用MATLAB内置的、高度优化的文本格式化引擎，
% 然后再转换回数字。它对于所有数值类型都非常稳定，
% 包括 0, Inf, -Inf, 和 NaN，并且天生就是向量化的。

% a) 为 sprintf 创建格式化字符串，例如 '%.3e'
%    %e 强制使用科学记数法，这对于确定数量级至关重要。
format_spec = sprintf('%%.%de', significant_digits - 1);

% b) 将矩阵中的每个数字转换为字符串，并应用格式化
%    num2str 将每个数字转换为标准格式，而 sprintf 应用指定的精度。
%    这是一个隐藏的循环，但由MATLAB底层高效执行。
string_array = strtrim(cellstr(num2str(input_matrix(:), format_spec)));

% c) 将格式化后的字符串数组转换回数值矩阵
%    str2double 可以高效地处理元胞数组 (cell array)
formatted_vector = str2double(string_array);

% d) 将结果向量重塑为原始矩阵的形状
formatted_matrix = reshape(formatted_vector, size(input_matrix));

end
