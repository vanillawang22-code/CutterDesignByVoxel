%%%% 面齿轮齿面点计算（WF+TF）并统一导出为按点表格
% 功能
% - 以插齿刀齿面方程为基础，计算面齿轮：
%   - 工作齿面点 (WF)
%   - 过渡齿面点 (TF)
%   - 过渡曲线点 (TL, Transition Line)
% - 对点云按半径范围 [R_min, R_max] 做筛选
% - 将每个点的参数与坐标按“每点一行”集中保存为 table
%
% 关键变量说明（与 Python 版本的 face_gear_solver 逻辑对齐）
% - z_s: 插齿刀坐标系的第三坐标/离散参数（本脚本循环变量 lw_value）
% - vd : 面齿轮坐标系的 Z 坐标（本脚本循环变量 vd）
% - theta_s, phi_s: 求解得到的展成参数（WF 由 vpasolve 联立求解；TF 中 theta_s 固定为 theta_s_up2_value）
% - theta_k = theta_s + theta_s0_value: 中间角参数（用于插齿刀齿廓方程）
% - x,y,z: 面齿轮坐标系下的点坐标
%
% 输出文件（保存到 save_folder）
% - FaceGear_Toothface_points_table.mat:
%   - T_points_all      : 全部记录点（WF/TF/TL），未做半径筛选
%   - T_points_selected : 做半径筛选后的点（WF/TF/TL）
%   - T_surface_selected: 做半径筛选且仅保留齿面点（WF/TF，不含 TL）
% - FaceGear_Toothface_points_table.csv:
%   - 与 T_surface_selected 对应（便于外部软件读取）
%
% clear;clc;
base_folder = 'D:\DayDayUp\Projects\CutterDesignByVoxel'; % 获取主文件夹
addpath(fullfile(base_folder, 'Functions'));
addpath(fullfile(base_folder, 'Datas'));
addpath(fullfile(base_folder, 'Config'));
savepath;
save_folder = 'D:\DayDayUp\Projects\CutterDesignByVoxel\Datas';
syms x_s y_s z_s rbs theta_s0 i_s2 theta_s phi_s u_s phi_sigma 

% 读取 JSON 文件
configData = jsondecode(fileread('Fg.json'));

% 提取参数
module = configData.module;
Ns = configData.Ns;
N2 = configData.N2;
R_min = configData.R_min;
R_max = configData.R_max;
R_middle = configData.R_middle;
alphas = deg2rad(configData.alphas);
ha = configData.ha;
c = configData.c;
i_s2_value = N2/Ns;
theta_s0_value = pi/(2*Ns)-tan(alphas)+alphas;
rbs_value = module * Ns * cos(alphas)/2;
rps_value = module * Ns /2;
ras_value = (Ns + 2*ha + 2*c) * module /2;
rfs_value = (Ns - 2*ha) * module /2;
theta_s_down1_value = sqrt(rfs_value^2 - rbs_value^2) / rbs_value;
theta_s_up1_value = sqrt(rps_value^2 - rbs_value^2) / rbs_value;
theta_s_up2_value = sqrt(ras_value^2 - rbs_value^2) / rbs_value;
theta_k = theta_s + theta_s0;
vd_root = -ras_value;
vd_top = -rfs_value;

% 离散参数 1400*1000需要94min
lw_count = 100;
[lw_values, lw_step] = discretize_R(R_min-2, R_max+2, lw_count);
vd_count = 80;
[vd_values, vd_step] = discretize_R(vd_root, vd_top, vd_count);
% 插齿刀齿面方程
shaper_cor = [x_s;y_s;z_s];
point_in_s = [shaper_cor;1];
Trans_Matrix_s2f = Trans_s2f(phi_s,i_s2);
point_in_f_expr = simplify(Trans_Matrix_s2f * point_in_s);
point_in_f_expr_xsys_sub = simplify(subs(point_in_f_expr,{x_s, y_s},{
    rbs * (cos(theta_k)+theta_s*sin(theta_k)),...
    rbs * (sin(theta_k)-theta_s*cos(theta_k))
}));
point_in_f_expr_constantvalue_sub = subs(point_in_f_expr_xsys_sub,{rbs, theta_s0, i_s2},{
    rbs_value, theta_s0_value, i_s2_value
});
point_in_f_expr_constantvalue_sub_transface = subs(point_in_f_expr_constantvalue_sub,theta_s,theta_s_up2_value);
mesh_equation = rbs * i_s2 - z_s * cos(phi_sigma);

% 初始化变量（矩阵形式：与旧流程兼容）
phi_s_transline_sol_matrix = [];
FgTransline = [];
FgWorkface_matrix = [];
FgTransface_matrix = [];
theta_s_workface_sol_matrix = [];
phi_s_workface_sol_matrix = [];
phi_s_transface_sol_matrix = [];

% 统一按点记录（每点一行），用于最终导出 table
% zone: "WF"=工作齿面, "TF"=过渡齿面, "TL"=过渡曲线
max_points = lw_count * vd_count + lw_count;
rec_zone = strings(max_points, 1);
rec_z_s = nan(max_points, 1);
rec_vd = nan(max_points, 1);
rec_phi_s = nan(max_points, 1);
rec_theta_s = nan(max_points, 1);
rec_x = nan(max_points, 1);
rec_y = nan(max_points, 1);
rec_z = nan(max_points, 1);
rec_idx = 0;

%% 齿面计算
% 主循环遍历 z_s（lw_values）与 vd（vd_values）
ToothFace_time = tic;
for i = 1:length(lw_values)
    lw_value = lw_values(i);
    mesh_equation_sub = subs(mesh_equation,{rbs, i_s2, z_s},{rbs_value, i_s2_value, lw_value});
    phi_sigma_value = double(vpasolve(mesh_equation_sub, phi_sigma, 0.2));
    
    % 计算过渡曲线点（TL）：同一 z_s 下，取 theta_s = theta_s_up2_value
    phi_s_transline_value = -theta_s_up2_value - theta_s0_value + phi_sigma_value;
    phi_s_transline_sol_matrix = [phi_s_transline_sol_matrix, phi_s_transline_value];
    point_in_f_transline = double(subs(point_in_f_expr_constantvalue_sub_transface, {
        phi_s, z_s
    }, {
        phi_s_transline_value, lw_value
    }));
    FgTransline = [FgTransline,point_in_f_transline(1:3,:)];
    fg_z_boundary = point_in_f_transline(3);
    rec_idx = rec_idx + 1;
    rec_zone(rec_idx) = "TL";
    rec_z_s(rec_idx) = lw_value;
    rec_vd(rec_idx) = fg_z_boundary;
    rec_phi_s(rec_idx) = phi_s_transline_value;
    rec_theta_s(rec_idx) = theta_s_up2_value;
    rec_x(rec_idx) = point_in_f_transline(1);
    rec_y(rec_idx) = point_in_f_transline(2);
    rec_z(rec_idx) = point_in_f_transline(3);
    
    for vd = vd_values
        if vd >= fg_z_boundary % 工作齿面（WF）
            equation1 = point_in_f_expr_constantvalue_sub(3,:) - vd;
            equation2 = theta_s + theta_s0_value + phi_s - phi_sigma_value;
            sol = vpasolve([equation1 == 0, equation2 == 0], [theta_s, phi_s], [0.1, 0.1]);
            if isempty(sol.theta_s); continue; end
            theta_s_val = double(sol.theta_s);
            phi_s_val_workface = double(sol.phi_s);
            if theta_s_val > theta_s_up2_value; continue; end
            
            theta_s_workface_sol_matrix = [theta_s_workface_sol_matrix, theta_s_val];
            phi_s_workface_sol_matrix = [phi_s_workface_sol_matrix, phi_s_val_workface];

            point_in_f_workface = double(subs(point_in_f_expr_constantvalue_sub, {
                theta_s, phi_s, z_s
            }, {
                theta_s_val, phi_s_val_workface, lw_value
            }));
            FgWorkface_matrix = [FgWorkface_matrix, point_in_f_workface(1:3,:)];
            rec_idx = rec_idx + 1;
            rec_zone(rec_idx) = "WF";
            rec_z_s(rec_idx) = lw_value;
            rec_vd(rec_idx) = vd;
            rec_phi_s(rec_idx) = phi_s_val_workface;
            rec_theta_s(rec_idx) = theta_s_val;
            rec_x(rec_idx) = point_in_f_workface(1);
            rec_y(rec_idx) = point_in_f_workface(2);
            rec_z(rec_idx) = point_in_f_workface(3);
        else % 过渡齿面（TF）：theta_s 固定为 theta_s_up2_value，仅求解 phi_s
            equation3 = point_in_f_expr_constantvalue_sub_transface(3,:) - vd;
            phi_s_val_transface = double(vpasolve(equation3 == 0, phi_s, -0.15));
            if isempty(phi_s_val_transface); continue; end
            phi_s_transface_sol_matrix = [phi_s_transface_sol_matrix, phi_s_val_transface];
            point_in_f_transface = double(subs(point_in_f_expr_constantvalue_sub_transface, {
                phi_s, z_s
            }, {
                phi_s_val_transface, lw_value
            }));
            FgTransface_matrix = [FgTransface_matrix, point_in_f_transface(1:3,:)];
            rec_idx = rec_idx + 1;
            rec_zone(rec_idx) = "TF";
            rec_z_s(rec_idx) = lw_value;
            rec_vd(rec_idx) = vd;
            rec_phi_s(rec_idx) = phi_s_val_transface;
            rec_theta_s(rec_idx) = theta_s_up2_value;
            rec_x(rec_idx) = point_in_f_transface(1);
            rec_y(rec_idx) = point_in_f_transface(2);
            rec_z(rec_idx) = point_in_f_transface(3);
        end
    end
end
Fg_allface = [FgWorkface_matrix, FgTransface_matrix];

%% 半径范围限制
% 说明：这里的 rho 是面齿轮坐标系下的极径 sqrt(x^2+y^2)，用于筛选有效齿面范围 [R_min, R_max]
rho_0 = sqrt(FgWorkface_matrix(1,:).^2 + FgWorkface_matrix(2,:).^2);
rho_1 = sqrt(FgTransface_matrix(1,:).^2 + FgTransface_matrix(2,:).^2);
rho_2 = sqrt(Fg_allface(1,:).^2 + Fg_allface(2,:).^2);
rho_3 = sqrt(FgTransline(1,:).^2 + FgTransline(2,:).^2);
in_range_idx_0 = (rho_0 >= R_min) & (rho_0 <= R_max); % 存储工作齿面的theta_s、phi_s
in_range_idx_1 = (rho_1 >= R_min) & (rho_1 <= R_max); % 存储过渡齿面的phi_s
in_range_idx_2 = (rho_2 >= R_min) & (rho_2 <= R_max); % 存储整个齿面
in_range_idx_3 = (rho_3 >= R_min) & (rho_3 <= R_max); % 存储过渡曲线
theta_s_workface_sol_matrix_selected = theta_s_workface_sol_matrix(in_range_idx_0);
phi_s_workface_sol_matrix_selected   = phi_s_workface_sol_matrix(in_range_idx_0);
phi_s_transface_sol_matrix_selected  = phi_s_transface_sol_matrix(in_range_idx_1);
Fg_allface_selected = Fg_allface(:,in_range_idx_2);
FgTransline_selected = FgTransline(:,in_range_idx_3);

%% 统一表格导出（每点一行）
% 说明：
% - T_points_all: 所有已记录点（WF/TF/TL），未做半径筛选
% - T_points_selected: 对所有 zone 做半径筛选后的结果（包含 TL）
% - T_surface_selected: “真正的齿面点”，即半径筛选后只保留 WF 与 TF（不含 TL）
rec_zone = rec_zone(1:rec_idx);
rec_z_s = rec_z_s(1:rec_idx);
rec_vd = rec_vd(1:rec_idx);
rec_phi_s = rec_phi_s(1:rec_idx);
rec_theta_s = rec_theta_s(1:rec_idx);
rec_x = rec_x(1:rec_idx);
rec_y = rec_y(1:rec_idx);
rec_z = rec_z(1:rec_idx);
rec_theta_k = rec_theta_s + theta_s0_value;
T_points_all = table(rec_zone, rec_z_s, rec_vd, rec_phi_s, rec_theta_s, rec_theta_k, rec_x, rec_y, rec_z, ...
    'VariableNames', {'zone','z_s','vd','phi_s','theta_s','theta_k','x','y','z'});
rec_rho = sqrt(rec_x.^2 + rec_y.^2);
in_range_idx_table = (rec_rho >= R_min) & (rec_rho <= R_max);
T_points_selected = T_points_all(in_range_idx_table, :);

surface_mask = ismember(T_points_all.zone, ["WF","TF"]);
T_surface_selected = T_points_all(in_range_idx_table & surface_mask, :);

save(fullfile(save_folder, 'FaceGear_Toothface_points_table.mat'), 'T_points_all', 'T_points_selected', 'T_surface_selected');
try
    writetable(T_surface_selected, fullfile(save_folder, 'FaceGear_Toothface_points_table.csv'));
catch
end

time = toc(ToothFace_time);
fprintf('齿面总生成时间为 %.4f 秒。 \n',time);

% 保存路径
export_pointcloud_ibl(FgWorkface_matrix, fullfile(save_folder, 'FaceGear_Workface.ibl'), 100);% 工作齿面
export_pointcloud_ibl(FgTransline, fullfile(save_folder, 'FaceGear_Transline.ibl'), 50);% 过渡曲线

%齿面绘图
figure;
plot3(Fg_allface_selected(1,:),Fg_allface_selected(2,:),Fg_allface_selected(3,:),'ko', 'LineWidth', 1, 'MarkerSize', 1);
hold on
plot3(FgTransline_selected(1,:),FgTransline_selected(2,:),FgTransline_selected(3,:),'ro-','LineWidth', 1, 'MarkerSize', 2)
% plot3(FgToothface_intergration_1000_800(1,:),FgToothface_intergration_1000_800(2,:),FgToothface_intergration_1000_800(3,:),'ko','LineWidth', 1, 'MarkerSize', 2)
axis equal; grid on; xlabel('X'); ylabel('Y'); zlabel('Z');
title('集成工作齿面与过渡齿面计算结果');
hold on

% 存储齿面点到指定位置，齿面点集.mat文件是动态变量名
% FgWorkface_matrix_new_xx_xx = [FgWorkface_matrix,FgTransitionface_matrix];
save_FgToothface_mat(Fg_allface_selected, [], ...
    theta_s_workface_sol_matrix_selected, phi_s_workface_sol_matrix_selected, phi_s_transface_sol_matrix_selected,...
    lw_count, vd_count, save_folder);

% %% 三齿模型
% % 生成一个对称齿面，形成一个完整的齿
% Fgallface_matrix_Symmetry = Fg_allface_selected;
% Fgallface_matrix_Symmetry(1, :) = -Fg_allface_selected(1, :);
% FgTransline_matrix_Stmmetry = FgTransline_selected;
% FgTransline_matrix_Stmmetry(1, :) = -FgTransline_matrix_Stmmetry(1, :);
% 
% % 生成前后各多一个齿
% Fgallface_matrix_Left_and_Right = [Fg_allface_selected,Fgallface_matrix_Symmetry]; % 全齿左右齿面点
% FgTransline_matrix_WholeTooth = [FgTransline_selected,FgTransline_matrix_Stmmetry];
% beta = 2*pi/N2; % 相邻两齿之间的旋转角度
% CounterClockwise_rotate_matrix = [cos(beta),-sin(beta),0;
%                            sin(beta), cos(beta),0;
%                            0        ,0         ,1];% 逆时针下一颗齿
% Clockwise_rotate_matrix = CounterClockwise_rotate_matrix.';% 顺时针下一颗齿
% 
% Fgallface_matrix_Left_and_Right_CounterClockwise = CounterClockwise_rotate_matrix * Fgallface_matrix_Left_and_Right;
% Fgallface_matrix_Left_and_Right_Clockwise = Clockwise_rotate_matrix * Fgallface_matrix_Left_and_Right;
% FgTransline_matrix_Left_and_Right_CounterClockwise = CounterClockwise_rotate_matrix * FgTransline_matrix_WholeTooth;
% FgTransline_matrix_Left_and_Right_Clockwise = Clockwise_rotate_matrix * FgTransline_matrix_WholeTooth;
% 
% 
% % 3齿模型绘图
% FgWorkface_matrix_Left_and_Right_3Teeth = [Fgallface_matrix_Left_and_Right,Fgallface_matrix_Left_and_Right_CounterClockwise,Fgallface_matrix_Left_and_Right_Clockwise];
% FgTransline_matrix_WholeTooth_3Teeth = [FgTransline_matrix_WholeTooth,FgTransline_matrix_Left_and_Right_CounterClockwise,FgTransline_matrix_Left_and_Right_Clockwise];
% figure;
% plot3(FgWorkface_matrix_Left_and_Right_3Teeth(1,:),FgWorkface_matrix_Left_and_Right_3Teeth(2,:),FgWorkface_matrix_Left_and_Right_3Teeth(3,:),'ko', 'LineWidth', 1, 'MarkerSize', 1);
% hold on
% plot3(FgTransline_matrix_WholeTooth_3Teeth(1,:),FgTransline_matrix_WholeTooth_3Teeth(2,:),FgTransline_matrix_WholeTooth_3Teeth(3,:),'ro', 'LineWidth', 1, 'MarkerSize', 2);
% axis equal; grid on; xlabel('X'); ylabel('Y'); zlabel('Z');
% title('三齿模型');
