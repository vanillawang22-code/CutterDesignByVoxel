function [faces, vertices] = ReconstructClosedSurface(points, exportSTL, stl_filename)
% RECONSTRUCTCLOSEDSURFACE 从点集重建封闭空间曲面并可视化
%
% 输入：
%   points        - N×3 点集矩阵，每行是 [x y z]
%   exportSTL     - （可选）是否导出 STL，true/false，默认 false
%   stl_filename  - （可选）导出的 STL 文件名，默认 'surface_output.stl'
%
% 输出：
%   faces         - 三角面片索引（用于后续处理）
%   vertices      - 顶点坐标（用于后续处理）

    % 参数默认值处理
    if nargin < 2
        exportSTL = false;
    end
    if nargin < 3
        stl_filename = 'surface_output.stl';
    end

    % Step 1: 构建 Delaunay 剖分
    DT = delaunayTriangulation(points);

    % Step 2: 提取外壳三角面片
    [faces, vertices] = freeBoundary(DT);

    % Step 3: 可视化封闭曲面
    figure;
    trisurf(faces, vertices(:,1), vertices(:,2), vertices(:,3), ...
        'FaceColor', [0.2 0.7 1], 'EdgeColor', 'none', 'FaceAlpha', 0.9);
    title('封闭空间曲面重建 (Delaunay + freeBoundary)');
    xlabel('X'); ylabel('Y'); zlabel('Z');
    axis equal; view(3);
    camlight headlight; lighting gouraud;

    % Step 4: 可选导出 STL
    if exportSTL
        TR = triangulation(faces, vertices);
        stlwrite(TR, stl_filename);
        fprintf('✅ STL 模型已保存到: %s\n', stl_filename);
    end
end
