function [GearBody_next, GearColor_next] = BooleanIterateByVoxel_Intersect( ...
    GearBody, GearColor, WormTraceBody, voxel_size, theta_index, replacement)
%% BooleanIterateByVoxel_Intersect（使用整数体素编码的交集判断）
% 📌 功能：使用体素整数编码方式高效判断交集点，并执行删除或赋色操作。
%
% ✅ 输入参数：
%   - GearBody        : 3×N 当前齿体点集
%   - GearColor       : 1×N 当前颜色标签
%   - WormTraceBody   : 3×M 刀具点集
%   - voxel_size      : 体素尺寸
%   - theta_index     : 当前颜色标签值
%   - replacement     : true 则删除交集点，false 则仅赋色

    % Step 1: 整数体素索引
    idx_gear = int64(round(GearBody' / voxel_size));
    idx_tool = int64(round(WormTraceBody' / voxel_size));

    % Step 2: 编码体素键（避免浮点误差）
    key_gear = idx_gear(:,1) * 1e8 + idx_gear(:,2) * 1e4 + idx_gear(:,3);
    key_tool = idx_tool(:,1) * 1e8 + idx_tool(:,2) * 1e4 + idx_tool(:,3);

%     figure;
%     scatter3(idx_gear(:,1), idx_gear(:,2), idx_gear(:,3), 10, 'b'); hold on;
%     scatter3(idx_tool(:,1), idx_tool(:,2), idx_tool(:,3), 10, 'r'); axis equal;
%     legend('GearBody Voxel', 'ToolBody Voxel');
%     title('体素索引分布对比');

    % Step 3: 计算交集键
    [common_keys, ia_gear, ~] = intersect(key_gear, key_tool);

    % Step 4: 执行删除或赋色
    if replacement
        % 删除交集点
        mask_keep = true(1, size(GearBody, 2));
        mask_keep(ia_gear) = false;
        GearBody_next = GearBody(:, mask_keep);
        GearColor_next = GearColor(:, mask_keep);
    else
        % 仅赋色，保留全部点
        GearBody_next = GearBody;
        GearColor_next = GearColor;
        GearColor_next(ia_gear) = theta_index;
    end

    % Step 5: 输出信息
    fprintf("✅ 交集优化：共 %d 点，交集 %d 点，模式：%s\n", ...
        size(GearBody,2), length(common_keys), ternary(replacement,"替换","赋色"));
end


