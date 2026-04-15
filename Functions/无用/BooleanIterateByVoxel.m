function [GearBody_next, cut_indices] = BooleanIterateByVoxel( ...
    GearBody, WormTraceBody, voxel_size)
%% BooleanIterateByVoxel
% 📌 replacement = true ：A - A∩B；
% 📌 replacement = false：保留A，同时将交集点赋 theta_index 色；
% 📌 输出 cut_indices 用于标记交集点位置（仅在非替换模式下有效）

    % Step 1: 获取体素索引
    idx_gear = round(GearBody' / voxel_size);
    idx_tool = round(WormTraceBody' / voxel_size);

    % Step 2: 构建体素键
    key_gear = string(idx_gear(:,1)) + "_" + string(idx_gear(:,2)) + "_" + string(idx_gear(:,3));
    key_tool = string(idx_tool(:,1)) + "_" + string(idx_tool(:,2)) + "_" + string(idx_tool(:,3));

    [common_keys, ~, ~] = intersect(key_gear, key_tool);
    fprintf("🚧 当前检测到交集体素数：%d（齿体点数：%d，刀具点数：%d）\n", ...
        length(common_keys), length(key_gear), length(key_tool));

    % Step 3: 构建 tool_key_set（哈希判断交集用）
    tool_key_set = containers.Map();
    for i = 1:length(key_tool)
        tool_key_set(key_tool(i)) = true;
    end

    % Step 4: 遍历齿体点，判断是否在刀具体素中
    GearBody_next = [];
    cut_indices = [];  % ← 新增输出
    replaced_count = 0;

    for i = 1:length(key_gear)
        key = key_gear(i);
        in_tool = isKey(tool_key_set, key);
            if ~in_tool
                GearBody_next(:, end+1) = GearBody(:, i);     
            else
                replaced_count = replaced_count + 1;
            end
    end
    fprintf("✅替换齿体点数：%d / %d\n", replaced_count, length(key_gear));
end

