function [valid_coeffs, k_exprs] = CoeffsGeneration(P, save_flag, manual_coeffs)
% CoeffsGeneration 基于参数化修形函数与高维试验设计生成有效修形系数组，或直接使用指定系数生成表达式
%
%   输入:
%       P             - 参数结构体，包含 kb_gen (知识库生成参数)、
%                       sim (离散化参数) 以及保存路径相关配置
%       save_flag     - 逻辑开关(true/false)，指示是否将有效系数组保存为本地文本文件
%       manual_coeffs - (可选) 如果提供该参数（如 [0.1, 0.1, 0.1, 0.1]），
%                       则跳过批量样本生成，直接使用此组系数计算 k_exprs。
%
%   输出:
%       valid_coeffs - NxM 的双精度矩阵，N 为有效样本数，M 为切比雪夫多项式系数个数
%       k_exprs      - Nx1 的单元数组，包含 N 个以符号变量 theta_s 表示的
%                      切比雪夫多项式 k(theta_s) 表达式 (sym 类型)
%
%   Author: [VanillaWang，WT]
%   Date:   [2025/08/17] (Updated for Sub-function Conversion)

    fprintf('\n--- 阶段4: 生成修形函数 k(theta_s) 知识库样本 ---\n');
    
    if nargin >= 3 && ~isempty(manual_coeffs)
        % === 手动指定系数模式 ===
        fprintf('检测到手动输入的修形系数，跳过批量样本生成。\n');
        valid_coeffs = double(manual_coeffs);
        num_valid_samples = size(valid_coeffs, 1);
        
        % 既然是手动输入的特定系数，一般不需要保存为知识库文件
        if save_flag
            fprintf('注意: 当前为手动系数模式，虽然 save_flag=true，但通常无需保存单条样本。\n');
        end
        
        % 初始化一个虚拟的 cheb_model 用于调用 evaluate 验证
        cheb_model = ChebyshevModel(P.kb_gen.chebyshev_order, P.kb_gen.domain_theta);
    else
        % === 批量生成知识库样本模式 ===
        fprintf('知识库生成参数已由主程序配置。\n');
        
        % --- 调用函数生成样本 ---
        [cheb_model, valid_coeffs, num_valid_samples] = generateKBSamples(P.kb_gen);
        valid_coeffs = double(valid_coeffs);
        
        % --- 检查生成结果 ---
        if num_valid_samples == 0
            error('未能生成任何有效样本，请检查P.kb_gen中的参数或放宽物理约束。');
        end
        
        % --- 根据逻辑开关决定是否存储系数为文本文件 ---
        if save_flag
            saveCoeefs(valid_coeffs, P.Coeffs_save_folder, P.Coeffs_BaseFileName);
        else
            fprintf('save_flag 为 false，跳过系数组本地保存。\n');
        end
    end

    % --- 验证计算及构建符号表达式 ---
    k_set = zeros(num_valid_samples, P.sim.m_theta);
    k_exprs = cell(num_valid_samples, 1);
    
    % 构建基础符号表达式用于后续推导计算
    syms theta_s real
    a = P.kb_gen.domain_theta(1);
    b = P.kb_gen.domain_theta(2);
    % 映射到切比雪夫多项式的标准定义域 [-1, 1]
    x_sym = (2 * theta_s - (a + b)) / (b - a);
    
    % 获取最大阶数
    order = P.kb_gen.chebyshev_order;
    % 根据定义构建各阶 T_n(x) 的符号基底向量 (T_0, T_1, ..., T_n)
    T_bases = sym(zeros(1, order + 1));
    if order >= 0, T_bases(1) = 1; end
    if order >= 1, T_bases(2) = x_sym; end
    for k = 2:order
        T_bases(k+1) = 2 * x_sym * T_bases(k) - T_bases(k-1);
    end

    % 循环处理每个有效系数样本
    for i = 1:num_valid_samples
        coeffs = valid_coeffs(i, :);
        
        % 1) 原有数值验证
        cheb_model = cheb_model.set_coeffs(coeffs); 
        k_trans = cheb_model.evaluate(P.sim.theta_s_star_array);
        k_trans = round(k_trans * 1000) / 1000;
        k_set(i, :) = k_trans; 
        
        % 2) 构建可供后续计算的表达式 (sym 类型)
        % k(theta_s) = c_0*T_0(x) + c_1*T_1(x) + ... + c_n*T_n(x)
        % 注意 coeffs 对应 [c_0, c_1, ..., c_n]
        k_expr = sum(coeffs .* T_bases);
        k_exprs{i} = k_expr; 
    end
    
    fprintf('成功生成了所有有效样本的 k(theta_s) 符号表达式。\n\n');

end
