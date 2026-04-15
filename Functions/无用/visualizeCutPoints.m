%% visualizeCutPoints
% 功能：可视化蜗杆轨迹点与切入齿面点（叠加到已有图中）
% 
% ✅ 输入参数：
%   - all_points : 3×N 全轨迹点
%   - cut_points : 3×M 切入点
%   - opts       : 可选结构体参数：
%       • showGray (bool)：是否显示灰色轨迹点
%       • showGrayLine (bool)：是否连接灰色轨迹点（连线显示）
%       • showPhi  (bool)：是否在标题中显示 phi_s
%       • showUs   (bool)：是否在标题中显示 u_s
%       • phi_s    (数值)：角度值
%       • u_s      (数值)：进给位置
%       • n        (整数)：轨迹采样点数
%       • k        (数值)：法向修调系数（可选显示）

function visualizeCutPoints(all_points, cut_points, opts)
    if nargin < 3 || isempty(opts)
        opts = struct();
    end
    % 默认参数处理
    if ~isfield(opts, 'showGray');      opts.showGray = true; end
    if ~isfield(opts, 'showGrayLine');  opts.showGrayLine = false; end
    if ~isfield(opts, 'showPhi');       opts.showPhi  = true; end
    if ~isfield(opts, 'showUs');        opts.showUs   = true; end
    if ~isfield(opts, 'phi_s');         opts.phi_s    = NaN; end
    if ~isfield(opts, 'u_s');           opts.u_s      = NaN; end
    if ~isfield(opts, 'n');             opts.n        = NaN; end
    if ~isfield(opts, 'k');             opts.k        = NaN; end

    hold on; grid on;

    % 绘制灰色轨迹点（点或线）
    if opts.showGray
        if opts.showGrayLine
            plot3(all_points(1,:), all_points(2,:), all_points(3,:), 'k-', 'LineWidth', 0.5);
        else
            plot3(all_points(1,:), all_points(2,:), all_points(3,:), 'k.', 'MarkerSize', 4);
        end
    end

    % 绘制蓝色切入点
    plot3(cut_points(1,:), cut_points(2,:), cut_points(3,:), 'b.', 'MarkerSize', 10);

    % 构造标题字符串
    title_str = '交集计算，';
    if opts.showGray
        title_str = [title_str, '灰=轨迹点，'];
    end
    title_str = [title_str, '蓝=切入点'];

    % 添加 phi_s、u_s、n、k 信息（按需）
    param_strs = {};
    if opts.showPhi && ~isnan(opts.phi_s)
        param_strs{end+1} = sprintf('φ_s = %.3f', opts.phi_s);
    end
    if opts.showUs && ~isnan(opts.u_s)
        param_strs{end+1} = sprintf('u_s = %.3f', opts.u_s);
    end
    if ~isnan(opts.n)
        param_strs{end+1} = sprintf('n = %d', opts.n);
    end
    if ~isnan(opts.k)
        param_strs{end+1} = sprintf('k = %.2f', opts.k);
    end

    if ~isempty(param_strs)
        title_str = [title_str, '，', strjoin(param_strs, '，')];
    end

    title(title_str);
    xlabel('X'); ylabel('Y'); zlabel('Z');
    axis equal; view(3);
    legend('轨迹点', '切入点');
end