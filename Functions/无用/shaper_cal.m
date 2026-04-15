%% 计算插齿刀齿形方程
function shaper_cor = shaper_cal(rbs,theta_s,theta_s0)

x_s = rbs * (cos(theta_s+theta_s0)+theta_s*sin(theta_s+theta_s0));
% x_s = rbs * (cos(theta_s+theta_s0)+theta_s*sin(theta_s+theta_s0));

y_s = rbs * (sin(theta_s+theta_s0)-theta_s*cos(theta_s+theta_s0));
% y_s = rbs * (sin(theta_s+theta_s0)-theta_s*cos(theta_s+theta_s0));

z_s = 0;
 
shaper_cor = [x_s;y_s;z_s];

end