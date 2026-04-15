function [extractedPoints, extractedPoints_line, extractedPoints_ori] = ...
    Visualized_Check(targetZ, toothface, GearBody_test, right_surface_pts_test, tolerance)
% Visualized_Check: 从三个3D点云中提取指定Z高度的2D切片。
%
% 语法 (Syntax):
%   [extPts, extLine, extOri] = Visualized_Check(targetZ, P1, P2, P3)
%   [extPts, extLine, extOri] = Visualized_Check(targetZ, P1, P2, P3, tol)
%
% 描述 (Description):
%   本函数用于可视化检查和数据分析。它接收一个目标Z坐标 (targetZ) 和
%   三个三维点云数据集，然后返回每个数据集中，Z坐标落在 
%   [targetZ - tolerance, targetZ + tolerance] 区间内的所有点。
%
%   函数内置了维度检查功能，会自动将 3xN 格式的点云转置为标准的 Nx3 格式，
%   从而增强了代码的稳健性。
%
% 输入参数 (Input Arguments):
%   targetZ              - 必需。一个标量，表示您希望提取切片的目标Z轴高度。
%
%   toothface            - 必需。第一个点云数据集，通常是原始齿面数据。
%                          可以为 Nx3 或 3xN 矩阵。
%
%   GearBody_test        - 必需。第二个点云数据集，通常是齿身主体数据。
%                          可以为 Nx3 或 3xN 矩阵。
%
%   right_surface_pts_test - 必需。第三个点云数据集，通常是拟合后的右侧曲面线。
%                            可以为 Nx3 或 3xN 矩阵。
%
%   tolerance            - 可选。一个小的正数，用于定义Z高度切片的“厚度”。
%                          默认值: 1e-3。
%
% 输出参数 (Output Arguments):
%   extractedPoints      - 从 'GearBody_test' 中提取的点，格式为 Kx3 矩阵。
%   extractedPoints_line - 从 'right_surface_pts_test' 中提取的点，格式为 Lx3 矩阵。
%   extractedPoints_ori  - 从 'toothface' 中提取的点，格式为 Mx3 矩阵。
%
% 使用示例 (Example):
%   % 假设有三个点云 data1, data2, data3
%   z_level = -42.5295;
%   [slice_body, slice_line, slice_tooth] = ...
%       Visualized_Check(z_level, data3, data1, data2, 0.005);
%   
%   figure;
%   plot(slice_body(:,1), slice_body(:,2), 'b.'); hold on;
%   plot(slice_line(:,1), slice_line(:,2), 'r-');
%   plot(slice_tooth(:,1), slice_tooth(:,2), 'ko');
%   title(['Data slice at Z = ', num2str(z_level)]);
%   axis equal; grid on;

% --- 步骤 1: 处理可选参数 ---
% 检查调用时是否提供了第5个参数(tolerance)。如果没有，则设置默认值。
if nargin < 5
    tolerance = 1e-3;
end

% --- 步骤 2: 统一输入点集的维度为 N x 3 ---
% 为了保证后续计算的正确性，我们需要确保所有点云矩阵都是 N行 x 3列 的形式。
% 检查 toothface
% size(matrix, 1) 返回矩阵的行数。如果行数是3且列数不是3，则判定为 3xN 格式。
if size(toothface, 1) == 3 && size(toothface, 2) ~= 3
    toothface = toothface.'; % 使用 '.'' (转置) 操作符进行转换
end

% 检查 GearBody_test
if size(GearBody_test, 1) == 3 && size(GearBody_test, 2) ~= 3
    GearBody_test = GearBody_test.';
end

% 检查 right_surface_pts_test
if size(right_surface_pts_test, 1) == 3 && size(right_surface_pts_test, 2) ~= 3
    right_surface_pts_test = right_surface_pts_test.';
end

% --- 步骤 3: 根据 Z 值和容差提取点 ---
% 这是函数的核心逻辑。
% 对于每个点集，我们计算其Z坐标(第3列)与 targetZ 的绝对差值，
% 然后创建一个逻辑索引，其中差值小于 tolerance 的位置为 true。

% 提取 GearBody_test 的切片
logicalIndex = (abs(GearBody_test(:, 3) - targetZ) < tolerance);
extractedPoints = GearBody_test(logicalIndex, :);

% 提取 right_surface_pts_test 的切片
logicalIndex_line = (abs(right_surface_pts_test(:, 3) - targetZ) < tolerance);
extractedPoints_line = right_surface_pts_test(logicalIndex_line, :);

% 提取 toothface 的切片
logicalIndex_ori = (abs(toothface(:, 3) - targetZ) < tolerance);
extractedPoints_ori = toothface(logicalIndex_ori, :);

end
