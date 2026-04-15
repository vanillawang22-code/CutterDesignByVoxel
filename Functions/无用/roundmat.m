function rounded_matrix = roundmat(matrix, decimal_places)
% ROUNDMAT Rounds the elements of a matrix to a specified number of decimal places.
%          (将矩阵的元素四舍五入到指定的小数位数)
%
%   用法:
%   rounded_matrix = roundmat(matrix, decimal_places)
%
%   这个函数返回一个新的数值矩阵，其所有元素都已被修改。
%   这是一种有损操作，会永久丢失原始数据的部分精度。
%
%   示例:
%       A_raw = [pi, 1/3, exp(1)];
%       A_rounded = roundmat(A_raw, 5);
%       % 现在 A_rounded 可以在变量编辑器中按期望显示，并能直接用于计算。
%
%   另请参阅 ROUND。

% --- 输入验证 ---
if nargin ~= 2
    error('需要提供两个输入参数：矩阵和小数位数。');
end
if ~isnumeric(matrix) || ~ismatrix(matrix)
    error('输入1必须是一个数值矩阵。');
end
if ~isnumeric(decimal_places) || ~isscalar(decimal_places) || decimal_places < 0 || floor(decimal_places) ~= decimal_places
    error('输入2 (decimal_places) 必须是一个非负整数标量。');
end

% --- 核心逻辑 ---
% 这是实现任意位数四舍五入的标准数值技巧。
% 1. 将小数点向右移动 'decimal_places' 位。
%    (例如，3.1415926 * 10^5  ->  314159.26)
factor = 10^decimal_places;
temp_matrix = matrix * factor;

% 2. 对结果取最近的整数。
%    (例如，round(314159.26)  ->  314159)
temp_matrix = round(temp_matrix);

% 3. 将小数点移回原位。
%    (例如，314159 / 10^5  ->  3.14159)
rounded_matrix = temp_matrix / factor;

end
