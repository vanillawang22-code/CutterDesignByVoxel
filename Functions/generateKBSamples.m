function [cheb_model, valid_coeffs, num_valid_samples] = generateKBSamples(params)
%% generateKBSamples: 基于切比雪夫多项式和LHS生成修形函数知识库样本
%   本函数采用迭代累积策略，确保生成用户指定数量的、满足物理约束的有效样本。
%   本函数封装了知识库样本生成的完整流程，包括：
%   1. 定义切比雪夫系数的设计空间。
%   2. 在设计空间内进行拉丁超立方采样 (LHS)。
%   3. 筛选出所有满足物理约束的有效样本。
%
%   输入 (Input):
%   - params: 一个结构体，包含生成样本所需的所有参数，应包含以下字段：
%       .chebyshev_order    (标量)   - 切比雪夫多项式阶数
%       .num_samples_to_generate (标量) - 初始LHS采样点数量
%       .domain_theta       (1x2向量) - 修形函数的定义域 [min, max]
%       .k_constraint       (1x2向量) - 修形量的物理约束 [min, max]
%       .coeff_ranges       (2xN矩阵) - N个切比雪夫系数的范围 [min; max]
%
%   输出 (Output):
%   - valid_coeffs:       (MxN矩阵) - M个有效的系数样本
%   - num_valid_samples:  (标量)   - 有效样本的数量 (M)
%
%   依赖 (Dependencies):
%   - ChebyshevModel.m   (类定义文件)
%   - lhsdesign (Statistics and Machine Learning Toolbox)
%
%   Author: [VanillaWang]
%   Date:   [2025/08/15]

%% 1. 参数解构
num_coeffs = params.num_coeffs;

%% 2. 在系数设计空间内进行LHS采样
fprintf('正在为 %d 个系数在定义的设计空间内进行LHS采样...\n', num_coeffs);
unit_hypercube_samples = lhsdesign(params.num_samples_to_generate, num_coeffs);

% 将单位超立方体中的样本线性映射到实际的系数设计空间
lhs_coeffs = zeros(params.num_samples_to_generate, num_coeffs);
for i = 1:num_coeffs
    min_val = params.coeff_ranges(1, i);
    max_val = params.coeff_ranges(2, i);
    lhs_coeffs(:, i) = min_val + (max_val - min_val) * unit_hypercube_samples(:, i);
end

% 将系数按指定精度圆整后再做物理约束筛选，确保输出系数满足约束
round_decimals = 3;
lhs_coeffs = round(lhs_coeffs, round_decimals);
fprintf('LHS采样完成，生成 %d 个候选系数样本。\n', params.num_samples_to_generate);

%% 3. 筛选满足物理约束的有效样本
fprintf('开始验证 %d 个候选样本...\n', params.num_samples_to_generate);
cheb_model = ChebyshevModel(params.chebyshev_order, params.domain_theta);
theta_validation = linspace(params.domain_theta(1), params.domain_theta(2), 200); % 验证用的稠密网格
valid_indices = false(params.num_samples_to_generate, 1);

tic;
for i = 1:params.num_samples_to_generate
    % 复用同一个模型对象，仅更新其系数，效率更高
    cheb_model = cheb_model.set_coeffs(lhs_coeffs(i, :));
    k_validation = cheb_model.evaluate(theta_validation);
    
    % 检查当前系数生成的函数是否在所有验证点上都满足物理约束
    if all(k_validation >= params.k_constraint(1) & k_validation <= params.k_constraint(2))
        valid_indices(i) = true;
    end
end
toc_filter = toc;

valid_coeffs = lhs_coeffs(valid_indices, :);
valid_coeffs = unique(valid_coeffs, 'rows', 'stable');
num_valid_samples = size(valid_coeffs, 1);
acceptance_rate = (num_valid_samples / params.num_samples_to_generate) * 100;

fprintf('筛选完成！耗时 %.2f 秒。\n', toc_filter);
fprintf('获得 %d 个有效修形样本 (接受率: %.1f%%)。\n\n', num_valid_samples, acceptance_rate);

end
