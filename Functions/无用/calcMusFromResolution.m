function m_us = calcMusFromResolution(grid_resolution, C)
% calcMusFromResolution 计算覆盖重采样网格所需的最小原数组点数
% 重采样点为us的子集

% 输入参数:
%   grid_resolution - 重采样网格的点数 (例如: 6)
%   C               - (可选) 稠密倍数系数，默认为 1。若需更密集的网格可设为 2, 3...
%
% 输出参数:
%   m_us            - 满足步长和起点对齐要求的最小原数组点数

    % 如果调用时没有传入 C，则默认设为 1
    if nargin < 2
        C = 1;
    end

    N = grid_resolution;
    
    % 防止输入非法值
    if N <= 1
        error('grid_resolution 必须大于 1');
    end
    
    % 计算最小倍数系数
    min_k = (N - 1) / gcd(9, N - 1);
    
    % 计算并返回 m_us
    m_us = 11 * min_k * C + 1; 
end