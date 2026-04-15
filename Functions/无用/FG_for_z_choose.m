% clc
clear all

% 齿轮基本参数相关齿高 h=2.25m（=齿根高+齿顶高）齿顶高（ha）是从齿顶到分度线的高度 ha=1m    齿根高（hf）是从齿根到分度线的高度hf=1.25m
% 面齿轮副轴交角，大于90度是外锥
gama = 90/180*pi;
% 齿轮模数
m =3.9;
% 齿顶高系数
h_a = 1;
% 顶隙系数
c = 0.25;
% 插齿刀压力角
alpha_s = 25*pi/180;
% 直齿轮压力角
alpha_1 = alpha_s;
% 直齿轮齿宽
toothwidth = 14;
% 插齿刀齿数
N_s = 23;
% 直齿轮齿数
N_1 = 21;
% 面齿轮齿数
N_2 = 48;
% 插齿刀与面齿轮的齿数比
q_2s = N_s/N_2;
% 面齿轮与插齿刀的齿数比
q_s2 = 1/q_2s;
% 直齿轮与面齿轮的齿数比
q_21 = N_1/N_2;
% 面齿轮与直齿轮的齿数比
q_12 = 1/q_21;
% 插齿刀的分度圆半径
r_ps = N_s*m/2;
% 直齿轮的分度圆半径
r_p1 = N_1*m/2;
B = r_ps-r_p1;%插齿刀轴线到圆柱齿轮轴线的距离

r_bs = r_ps*cos(alpha_s);
r_as = (N_s+2*h_a+2* c)*m/2;%插齿刀齿顶圆与标准渐开线齿顶圆不同，插齿刀齿顶需要与面齿轮齿根想接触才能加工出面齿轮齿根
r_fs = (N_s-2*h_a)*m/2;%插齿刀的齿根是正常的，这个参数后面的齿面没有用到

r_b1 = r_p1*cos(alpha_s);
r_a1 = (N_1+2*h_a)*m/2;
r_f1 = (N_1-2*h_a-2*c)*m/2;


theta_s0 = pi/(2*N_s)-(tan(alpha_s)-alpha_s);
theta_10 = pi/(2*N_1)-(tan(alpha_s)-alpha_s);
r_sm = m*N_s/2-m;%啮合时插齿刀轴线到面齿轮齿顶的距离 插齿刀基圆减去面齿轮齿顶高
lr = m*pi*cos(alpha_1)/4;%齿条刀具参数
% number_R = 100;
number_R = 100; %齿向反向离散数
% number_y = 100;
number_y = 100; %齿高反向离散数
% number_H = 50;
% number_H = 10;
% number_b = 50;
% number_b = 10;

% u u_pro a_pro为齿廓修形参数
% u_pro = 1.2;
u_pro = 0;
%a=-100/10^3;%原始参数
a=0;%这种情况为可得到标准渐开线插齿刀齿廓
a_pro = a/(1.25*m/cos(alpha_s)-u_pro)^2;

%a_long、miu、u_long为齿长方向的抛物线修形参数
%a_long = 16.6493/10^5;%抛物线系数
a_long = 0;
u_long =0;%这个参数可以忽视

R_t_min = 90;%面齿轮齿面最小半径
R_t_max = 100;%面齿轮齿面最大半径

y_t_0 = -m;
y_t_1 = y_t_0+h_a*m;%等于0，对应面齿轮齿顶y坐标
y_t_2 = y_t_0-(h_a+c)*m;%等于-2.25m，对应面齿轮齿根y坐标
miu_max = toothwidth/2;
miu_min = -toothwidth/2;
R_span = (R_t_max-R_t_min)/(number_R-1);
y_span = (y_t_2-y_t_1)/(number_y-1);
% miu_span = (miu_max-miu_min)/(number_b-1);
i = 0;
theta_ss = (sqrt(r_ps^2-r_bs^2))/r_bs;
parameter0 = [theta_ss,R_t_min];

%% 画面齿轮齿面过渡曲线
figure;
for R_2 = R_t_min:R_span:R_t_max          
    i = i+1;
    theta_sa = (sqrt(r_as^2-r_bs^2))/r_bs;%插齿刀最大的theta_s值，对应插齿刀的齿顶轮廓线
    theta_s1 = theta_s0+theta_sa;%插齿刀最大的theta_s值，对应插齿刀的齿顶轮廓线
    options = optimset('Display','off');%off表示不显示输出
    parameter = fsolve(@(parameter) xph(parameter,q_2s,theta_s0,theta_sa,gama,r_sm,r_bs,R_2),parameter0,options);%计算phi_s与u_s
    parameter0 = parameter;
    phi_s = parameter(1);
    u_s = parameter(2);
    angle_transition_curve(1,i) = phi_s;
    angle_transition_curve(2,i) = theta_sa;
    phi_theta = phi_s+theta_s1;
    phi_2 = q_2s*phi_s;
    M_s0_s = [cos(phi_s)        cos(phi_s+pi/2)   0   0;
             cos(pi/2-phi_s)    cos(phi_s)        0   0;
             0                  0                 1   0;
             0                  0                 0   1];
    M_2_20 = [cos(phi_2)       cos(pi/2-phi_2) 0 0;
              cos(pi/2+phi_2)  cos(phi_2)      0 0;
              0                0               1 0;
              0                0               0 1];
    M_20_s0 = [1 0               0                0;
               0 cos(gama)       cos(3*pi/2-gama) 0;
               0 cos(gama-pi/2)  cos(gama)        0;
               0 0               0                1];
           %下面的矩阵是转换到面齿轮齿顶坐标系中
    M_t2 = [1  0              0               0;
            0  cos(gama)      cos(gama-pi/2)  r_sm;
            0  cos(gama+pi/2) cos(gama)      -tan(gama-pi/2)*r_sm; 
            0  0              0               1];
        
    RR_s = [r_bs*(sin(theta_s0+theta_sa)-theta_sa*cos(theta_s0+theta_sa));
          -r_bs*(cos(theta_s0+theta_sa)+theta_sa*sin(theta_s0+theta_sa));
           u_s;
           1];
    RR_2 = M_2_20*M_20_s0*M_s0_s*RR_s;
           
    x_2 = RR_2(1);
    y_2 = RR_2(2);
    z_2 = RR_2(3);
    RR_t = M_t2*RR_2;
           
    variable_matrix(1,i) = phi_s;
    variable_matrix(2,i)= u_s;
    transition_curve_t(1,i) = RR_t(1);
    transition_curve_t(2,i) = RR_t(2);
    transition_curve_t(3,i) = RR_t(3);
    transition_curve(1,i) = RR_2(1);
    transition_curve(2,i) = RR_2(2);
    transition_curve(3,i) = RR_2(3);
    plot3(transition_curve(1,:),transition_curve(2,:),transition_curve(3,:),'r');%面齿轮齿面过渡曲线
    hold on
end
%% 画面齿轮完整齿面点
% y_t_0 = -m;面齿轮St坐标系下分度圆所在位置
% y_t_1 = y_t_0+h_a*m;面齿轮齿顶圆所在位置
% y_t_2 = y_t_0-(h_a+c)*m;面齿轮齿根圆所在位置
i = 0;
for R_2 = R_t_min:R_span:R_t_max
    i = i+1;
   
    angle_0 = [0;0];
    variable_0 = zeros(2,1);
    variable_0(1,1) = variable_matrix(1,i);
    variable_0(2,1) = variable_matrix(2,i);
     
    j = 0;
    for y_2t = y_t_1:y_span:y_t_2   
        j = j+1;
        if y_2t > transition_curve_t(2,i)%在过渡曲线的下方 计算过渡齿面
           options = optimset('Display','off');
           angle = fsolve(@pz,angle_0,options,theta_s0,r_bs,...
                    q_2s,R_2,y_2t,gama,r_sm);
           angle_0 = angle;
           phi_s = angle(1);
           theta_s  = angle(2);
           phi_2 = q_2s*phi_s;
           phi_theta = phi_s+theta_s0+theta_s;
           A_gama = (sin(phi_theta)-theta_s*cos(phi_theta));
           B_gama = (cos(phi_theta)+theta_s*sin(phi_theta));
           C_gama = ((1-q_2s*cos(gama))/(q_2s*cos(phi_theta)));

           x_2t = r_bs*(A_gama*cos(phi_2)-B_gama*cos(gama)*sin(phi_2)-C_gama*sin(phi_2));
           z_2t = r_bs*sin(gama)*(A_gama*sin(phi_2)+B_gama*cos(gama)*(cos(phi_2)-1)+C_gama*(cos(phi_2)+cot(gama)^2))+r_sm*cot(gama);
        else%在过渡曲线的上方 计算工作齿面
           theta_s = sqrt(r_as^2-r_bs^2)/r_bs;
           options = optimset('Display','off');
           variable = fsolve(@gail,variable_0,options,theta_s0,...
                       theta_s,r_bs,q_2s,R_2,y_2t,gama,r_sm);
           variable_0 = variable;
           phi_s = variable(1);
           u_s = variable(2);
           phi_2 = q_2s*phi_s;
           phi_theta = phi_s+theta_s0+theta_s;
           A_gama = (sin(phi_s+theta_s1)-theta_s*cos(phi_s+theta_s1));
           B_gama = (cos(phi_s+theta_s1)+theta_s*sin(phi_s+theta_s1));
           C_gama = ((1-q_2s*cos(gama))/(q_2s*cos(phi_s+theta_s1)));

           x_2t = r_bs*(A_gama*cos(phi_2)-B_gama*cos(gama)*sin(phi_2))-u_s*sin(gama)*sin(phi_2);
           z_2t = r_bs*sin(gama)*(A_gama*sin(phi_2)+B_gama*cos(gama)*cos(phi_2)-B_gama*cos(gama))+u_s*(sin(gama)^2*cos(phi_2)+cos(gama)^2)+r_sm*cot(gama);
        end
           RR_t = [x_2t;y_2t;z_2t;1]; 
           M_2t = [1 0 0 0;
                   0 cos(gama) cos(3*pi/2-gama) 0;
                   0 cos(gama-pi/2) cos(gama) -r_sm/cos(gama-pi/2);
                   0 0 0 1];
           RR_2 = M_2t*RR_t;%最后都是在面齿轮固连坐标系下
           toothface(1,j,i) = RR_2(1);%i是面齿轮的径向方向 j是面齿轮的轴向方向
           toothface(2,j,i) = RR_2(2);
           toothface(3,j,i) = RR_2(3);
           plot3(toothface(1,j,i),toothface(2,j,i),toothface(3,j,i),'k.')
           angle_toothface(1,j,i) = phi_s;
           angle_toothface(2,j,i) = theta_s;
           
    end
end
axis equal
 
toothface_nocut = 'toothface_nocut.mat';
save(toothface_nocut,'toothface');

% lp=fopen('C:\Users\VanillaWang\Desktop\Patent\wt.txt','wt');%%%文件地址可以改变
% % fprintf(lp,'open arclength\n');
% for j=1:L
% fprintf(lp,'begin section\nbegin curve\n'); 
%     for i=1:2*P
%         for k=1:4
%             if k==4
%             fprintf(lp,'%d\n',leftprofile(i,k+(j-1)*4));
%             else
%             fprintf(lp,'%d\t',leftprofile(i,k+(j-1)*4));
%             end
%         end
%     end
% end
% fclose(lp);
