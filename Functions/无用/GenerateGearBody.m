function GearBody_selected = GenerateGearBody(toothface, alpha_t)
    % 📌 功能：
    % 从输入齿面点 toothface 出发，生成绕 Z 轴旋转后的齿体 GearBody
    % 最终在 x ≥ 0 区域内形成 GearBody_selected，
    % 并保证该区域角度前 30% 复制密度是后 70% 的 3 倍（通过前20%整体加密实现）

    %% Step 1: 齿面角度信息
    x_vals = toothface(1, :);
    y_vals = toothface(2, :);
    angles_raw = atan(abs(x_vals ./ y_vals));  % 每个点与Y轴夹角
    max_angle = max(angles_raw);               % 最远点对应角度
    alpha_max = 1.5 * max_angle;               % 冗余旋转角度范围

    %% Step 2: 非均匀角度采样分配（密度3倍 + 总点数固定）
    ratio_high = 0.2;       % 整体角度的前xx%为高密度段（约对应GearBody_selected的前1.5*xx%）
    density_ratio = 3;      % 前段密度为后段3倍

    % 点数分配公式（保持总点数不变）
    n_low = round(alpha_t / (density_ratio * ratio_high / (1 - ratio_high) + 1));
    n_high = alpha_t - n_low;

    % 角度区间划分
    alpha_cut = alpha_max * ratio_high;  % 高密度段的结束角

    angle_high = linspace(0, alpha_cut, n_high);          % 高密度角度序列
    angle_low  = linspace(alpha_cut, alpha_max, n_low+1); % 低密度角度序列
    angle_low(1) = [];  % 去掉重复起点

    angles = [angle_high, angle_low];  % 合并最终角度序列

    %% Step 3: 旋转点集，生成复制体
    GearBody = [];
    for angle = angles
        Rz = [cos(angle), sin(angle), 0;
             -sin(angle), cos(angle), 0;
              0,          0,          1];
        Newface = Rz * toothface;
        GearBody = [GearBody, Newface];
    end

    %% Step 4: 仅保留 x ≥ 0 区域（符合目标区域）
    idx = GearBody(1,:) >= 0;
    GearBody_selected = GearBody(:, idx);

    %% ✅ 可选验证：查看角度密度分布
    %{
    theta = atan(GearBody_selected(1,:) ./ GearBody_selected(2,:));
    edges = linspace(0, max(theta), 50);
    histogram(theta, edges);
    xlabel('Angle'); ylabel('Density');
    title('Angle Density in GearBody\_selected');
    %}
end
