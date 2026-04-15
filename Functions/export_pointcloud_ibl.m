function export_pointcloud_ibl(points3xN, save_path, pointsPerCurve)
    % 导出 3xN 点集为 Creo 支持的 IBL 曲线格式
    % 每段包含 pointsPerCurve 个点
    if nargin < 3
        pointsPerCurve = 100; % 默认每段100个点
    end

    totalPoints = size(points3xN, 2);
    numCurves = floor(totalPoints / pointsPerCurve);

    fid = fopen(save_path, 'w');
    fprintf(fid, 'open arclength\r\n');

    for i = 1:numCurves
        idx_start = (i-1)*pointsPerCurve + 1;
        idx_end   = i*pointsPerCurve;
        curvePoints = points3xN(:, idx_start:idx_end);

        fprintf(fid, 'Begin section\r\n');
        fprintf(fid, 'Begin Curve\r\n');
        for j = 1:pointsPerCurve
            fprintf(fid, '%.4f %.4f %.4f\r\n', ...
                curvePoints(1,j), curvePoints(2,j), curvePoints(3,j));
        end
        fprintf(fid, 'End Curve\r\n');
        fprintf(fid, 'End section\r\n');
    end

    fclose(fid);
    fprintf('[INFO] 已导出至 %s，共 %d 条曲线\n', save_path, numCurves);
end
