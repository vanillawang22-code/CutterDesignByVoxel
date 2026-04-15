% ChebyshevModel.m
% 版本: 2.1
% 描述: 一个模块化的类，用于创建、管理和评估切比雪夫多项式。
%       该类将一个定义在任意区间 [a, b] 上的函数，通过一组系数
%       [c0, c1, ..., cn] 表示为一个切比雪夫多项式。它采用数值稳定且
%       高效的克伦肖递推算法 (Clenshaw's Recurrence Formula) 进行求值。
%
% 设计目标:
%   - 封装性: 将切比雪夫多项式的相关数学操作打包成一个对象。
%   - 易用性: 提供清晰的接口（构造函数，设置系数，求值）。
%   - 高效性: 使用经过优化的算法，避免直接计算高阶多项式，防止数值不稳定。
%
% 如何使用:
%   1. 创建实例: model = ChebyshevModel(order, domain);
%      - order: 多项式的最高阶数 (n)
%      - domain: 自变量的实际定义域，例如 [theta_min, theta_max]
%   2. 设置系数: model = model.set_coeffs([c0, c1, ..., cn]);
%      - [c0, ...]: 包含 (order+1) 个元素的系数行向量
%   3. 求值: y_values = model.evaluate(x_points);
%      - x_points: 一个或多个在domain内的点
%
% 引用:
%   Press, W. H., Teukolsky, S. A., Vetterling, W. T., & Flannery, B. P. (2007). 
%   Numerical Recipes: The Art of Scientific Computing (3rd ed.). 
%   Cambridge University Press. (Section 5.8: Chebyshev Approximation)

classdef ChebyshevModel
    properties (SetAccess = public)
        order         % (integer) 多项式阶数 n
        domain        % (1x2 vector) 自变量的定义域 [a, b]
        coeffs        % (1x(n+1) vector) 系数向量 [c0, c1, ..., cn]
    end
    
    methods
        function obj = ChebyshevModel(order, domain)
            % 构造函数: 初始化一个切比雪夫模型
            % 输入:
            %   order: 多项式的阶数 (一个非负整数)
            %   domain: 一个形如 [min_val, max_val] 的行向量
            if ~isscalar(order) || order < 0 || floor(order) ~= order
                error('ChebyshevModel:InvalidOrder', '阶数必须是一个非负整数。');
            end
            if ~isnumeric(domain) || length(domain) ~= 2 || domain(1) >= domain(2)
                error('ChebyshevModel:InvalidDomain', '定义域必须是一个形如 [a, b] 的数值向量，且 a < b。');
            end
            
            obj.order = order;
            obj.domain = domain;
            obj.coeffs = zeros(1, order + 1); % 默认系数为零
        end
        
        function obj = set_coeffs(obj, coeffs_vector)
            % set_coeffs: 设置或更新多项式的系数
            % 输入:
            %   coeffs_vector: 包含 (obj.order + 1) 个元素的行或列向量
            expected_length = obj.order + 1;
            if ~isnumeric(coeffs_vector) || length(coeffs_vector) ~= expected_length
                error('ChebyshevModel:InvalidCoefficients', '系数向量的长度必须等于阶数+1 (需要 %d 个元素)。', expected_length);
            end
            obj.coeffs = coeffs_vector(:)'; % 强制转换为行向量并赋值
        end
        
        function k_values = evaluate(obj, theta_points)
            % evaluate: 在给定的点上计算多项式的值
            % 输入:
            %   theta_points: 一个包含任意数量点的向量，这些点位于或接近 obj.domain
            % 输出:
            %   k_values: 与 theta_points 同样大小的向量，包含对应的多项式值
            
            % 步骤1: 将输入点 theta_points 从 [a, b] 线性映射到切比雪夫标准定义域 [-1, 1]
            a = obj.domain(1);
            b = obj.domain(2);
            % x = 2 * (theta_points - a) / (b - a) - 1; 
            % 为防止数值精度问题，采用更稳定的形式
            x = (2*theta_points - (a+b)) / (b-a);
            
            % 步骤2: 使用克伦肖递推算法 (Clenshaw's recurrence formula) 高效求值
            % f(x) = sum_{k=0 to n} c_k * T_k(x)
            n = obj.order;
            
            if n == 0
                % 0阶情况，即常数函数
                k_values = repmat(obj.coeffs(1), size(x));
                return;
            end
            
            % 初始化递推变量
            y_k_plus_2 = zeros(size(x));
            y_k_plus_1 = zeros(size(x));
            
            % 从后向前递推
            for k = n:-1:1
                y_k = obj.coeffs(k+1) + 2 * x .* y_k_plus_1 - y_k_plus_2;
                y_k_plus_2 = y_k_plus_1;
                y_k_plus_1 = y_k;
            end
            
            % 最后一步计算最终结果
            k_values = obj.coeffs(1) + x .* y_k_plus_1 - y_k_plus_2;
        end
    end
end
