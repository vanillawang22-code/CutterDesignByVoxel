function toolProfiles = generateLhsToolProfiles_Continuous(theta_s_locations, k_range, numSamples)
%generateLhsToolProfiles_Continuous 使用LHS为刀具轮廓生成连续修调样本
%
%   本函数在每个维度上，于一个指定的连续区间内生成LHS样本。
%
%   核心思想:
%   1. 将每个theta_s位置视为LHS的一个维度(Dimension)。
%   2. 使用MATLAB的lhsdesign在[0, 1]区间生成标准样本。
%   3. 通过线性变换，将[0, 1]的样本映射到用户指定的[k_min, k_max]区间。
%
%   输入参数:
%       theta_s_locations (1-D vector): 刀具轮廓上用于修调的theta_s位置数组。
%                                      其长度(D)决定了LHS的维度数。
%
%       k_range (1x2 vector):           允许的连续k值范围 [k_min, k_max]。
%                                      例如: [0, 0.02]
%
%       numSamples (scalar integer):    要生成的样本总数(N)，即总的仿真次数。
%
%   输出参数:
%       toolProfiles (matrix N x D):    生成的LHS刀具轮廓样本矩阵。
%                                       - **尺寸为**: numSamples x length(theta_s_locations)。
%                                       - **矩阵的【每一行】**是一个完整的刀具轮廓样本，
%                                         即一次仿真所用的、与theta_s_locations一一对应的k值数组。
%                                       - **矩阵的【每一列】**对应一个theta_s_locations位置上的k值变化。
%
%   引用: McKay, M. D., Beckman, R. J., & Conover, W. J. (1979). 
%         A Comparison of Three Methods for Selecting Values of Input 
%         Variables in the Analysis of Output from a Computer Code. 
%         Technometrics, 21(2), 239–245.

% --- 1. 参数校验 ---
if ~isvector(theta_s_locations) || isempty(theta_s_locations)
    error('输入 "theta_s_locations" 必须是一个非空向量。');
end
if ~isvector(k_range) || length(k_range) ~= 2 || k_range(1) >= k_range(2)
    error('输入 "k_range" 必须是一个包含两个元素的向量 [k_min, k_max]，且 k_min < k_max。');
end
if ~isscalar(numSamples) || numSamples <= 0 || floor(numSamples) ~= numSamples
    error('输入 "numSamples" 必须是一个正整数。');
end

% --- 2. 核心LHS计算 ---
num_dimensions = length(theta_s_locations);  % 维度
k_min = k_range(1);
k_max = k_range(2);

% 生成标准的LHS样本，值在(0, 1)区间
lhs_raw = lhsdesign(numSamples, num_dimensions);

% --- 3. 线性变换到目标区间 [k_min, k_max] ---
% 这是将标准LHS样本映射到任意区间的经典公式:
% X_transformed = X_min + (X_max - X_min) * X_standard
toolProfiles = k_min + (k_max - k_min) * lhs_raw;

end
