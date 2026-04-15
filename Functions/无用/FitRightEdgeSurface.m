function rightSurfacePoints = FitRightEdgeSurface(GearBody, n_query)
% FitRightEdgeSurface
% 针对布尔运算后的齿体 GearBody，逐层 z 拟合右表面轮廓，返回拟合曲面点集
%
% 输入：
%   GearBody : M×3 的齿体点坐标 (x, y, z)
%   n_query  : 每层拟合轮廓上的点数（默认100）
%
% 输出：
%   rightSurfacePoints : N×3 的拟合右侧曲面点集

    if nargin < 2
        n_query = 100;  % 默认每层拟合曲线取100个点
    end

    % 提取所有z层并排序（保留一位小数）
    z_vals = unique(round(GearBody(:,3), 4));
    rightSurfacePoints = [];

    for i = 1:length(z_vals)
        z_val = z_vals(i);
        % 提取当前z层的点
        layer_mask = abs(GearBody(:,3) - z_val) < 1e-3;
        layer_pts = GearBody(layer_mask, :);

        if size(layer_pts, 1) < 10
            continue;  % 点太少不拟合
        end

        % 构造 x = f(y) 的插值函数
        try
            F = scatteredInterpolant(layer_pts(:,2), layer_pts(:,1), 'natural');
        catch
            continue;
        end

        % 查询范围：y从小到大拟合x
        y_query = linspace(min(layer_pts(:,2)), max(layer_pts(:,2)), n_query);
        x_fit = F(y_query);
        z_fit = z_val * ones(size(y_query));

        % 汇总拟合结果
        rightSurfacePoints = [rightSurfacePoints; x_fit(:), y_query(:), z_fit(:)];
    end
end
