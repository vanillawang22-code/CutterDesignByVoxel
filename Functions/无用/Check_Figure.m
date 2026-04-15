% 读取数据
load y_matrix_theta_s_star_0p2to0p6_m5.mat
load z_matrix_theta_s_star_0p2to0p6_m5.mat
% 自变量
X = y_matrix(:,1:5);
% 因变量
Z = z_matrix(:,1:5);

% %% 颜色定义
% map = TheColor('sci',2068,'map',size(Z,2));
% map = flipud(map);


%%  三维填充折线图绘制
p = FilledPlot3(X,Z,red,1,0.8);
hTitle = title('Extracted Spectra Subset');
hXLabel = xlabel('Mass/Charge (M/Z)');
hYLabel = ylabel('Samples');
hZLabel = zlabel('Ion Spectra');
view(45,45)


%% 细节优化
% 坐标区调整
% Y刻度标签定义
temp = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz';
ylbs = sprintfc('Samp %c',temp(1:5));
set(gca, 'Box', 'on', ...                                 % 边框
    'LineWidth',1,...                                % 线宽
    'XGrid', 'on', 'YGrid', 'on', 'ZGrid', 'on',...  % 网格
    'TickDir', 'out', 'TickLength', [.015 .015], ... % 刻度
    'XMinorTick', 'off', 'YMinorTick', 'off', ...    % 小刻度
    'XColor', [.1 .1 .1],  'YColor', [.1 .1 .1],...  % 坐标轴颜色
    'ytick',0:5,...
    'ylim',[-0.5 4.5],...
    'yticklabels',ylbs,...
    'zlim',[0 1.5])
% 字体和字号
set(gca, 'FontName', 'Arial', 'FontSize', 10)
set([hXLabel, hYLabel,hZLabel], 'FontSize', 11, 'FontName', 'Arial')
set(hTitle, 'FontSize', 12, 'FontWeight' , 'bold')
% 背景颜色
set(gcf,'Color',[1 1 1])

%% 图片输出
figW = figureWidth;
figH = figureHeight;
set(figureHandle,'PaperUnits',figureUnits);
set(figureHandle,'PaperPosition',[0,0,figW,figH]);
fileout = 'test';
print(figureHandle,[fileout,'.png'],'-r300','-dpng');

