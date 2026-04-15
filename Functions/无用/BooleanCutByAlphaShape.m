function [GearRemain, GearRemoved, idxRemain, idxRemoved] = BooleanCutByAlphaShape(GearBody, shp)
% GearBody: N×3 齿体点云坐标
% shp: 刀具轨迹构建的 alphaShape 拟合体
% 输出：
%   GearRemain : 未被切削点
%   GearRemoved: 被切削点
%   idxRemain  : 对应索引
%   idxRemoved : 对应索引

% 提取齿体坐标
Xg = GearBody(:,1);
Yg = GearBody(:,2);
Zg = GearBody(:,3);

% 判断哪些齿体点被 alphaShape 切削
inTool = inShape(shp, Xg, Yg, Zg);

% 点集分类
GearRemoved = GearBody(inTool, :);     % 被切削点
GearRemain  = GearBody(~inTool, :);    % 剩余齿体点

% 索引（可用于后续处理）
idxRemoved = find(inTool);
idxRemain  = find(~inTool);
end
