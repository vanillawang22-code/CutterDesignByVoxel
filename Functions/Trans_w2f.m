function Matrix = Trans_w2f(phi_s,i_ws,i_2w,lambda_w,Ews,lw)
    phi_w = phi_s * i_ws;
    phi_2 = phi_s * (i_2w*i_ws);

    Matrix_w0w =   [cos(phi_w)  ,sin(phi_w)  ,0    ,0;
                    -sin(phi_w) ,cos(phi_w)  ,0    ,0;
                    0           ,0           ,1    ,0;
                    0           ,0           ,0    ,1];
    Matrix_s0w0 = [1           ,0                    ,0               ,-Ews;
                   0           ,-sin(lambda_w)       , cos(lambda_w)  ,0;
                   0           ,-cos(lambda_w)       ,-sin(lambda_w)  ,0;
                   0           ,0                    ,0               ,1];
    Matrix_f0s0 = [0,1,0,0;
                   0,0,-1,-lw;
                   -1,0,0,0;
                   0,0,0,1];
    Matrix_f_f0 = [cos(phi_2),sin(phi_2),0,0;
                   -sin(phi_2),cos(phi_2),0,0;
                   0          ,0         ,1,0;
                   0          ,0         ,0,1];
    Matrix = Matrix_f_f0 * Matrix_f0s0 * Matrix_s0w0 * Matrix_w0w;


%     Matrix = [sin(phi_w)*sin(lambda_w-phi_2),  -cos(phi_w)*sin(lambda_w-phi_2),   cos(lambda_w-phi_2),     -lw*sin(phi_2);
%               -sin(phi_w)*cos(lambda_w-phi_2),  cos(phi_w)*cos(lambda_w-phi_2),   sin(lambda_w-phi_2),     -lw*cos(phi_2);
%               -cos(phi_w),                     -sin(phi_w),                       0,                       Ews;
%               0, 0, 0, 1];    

% [ sin(i_ws*phi_s)*sin(lambda_w - i_2w*i_ws*phi_s), -cos(i_ws*phi_s)*sin(lambda_w - i_2w*i_ws*phi_s), cos(lambda_w - i_2w*i_ws*phi_s), -lw*sin(i_2w*i_ws*phi_s)]
% [-sin(i_ws*phi_s)*cos(lambda_w - i_2w*i_ws*phi_s),  cos(i_ws*phi_s)*cos(lambda_w - i_2w*i_ws*phi_s), sin(lambda_w - i_2w*i_ws*phi_s), -lw*cos(i_2w*i_ws*phi_s)]
% [                                -cos(i_ws*phi_s),                                 -sin(i_ws*phi_s),                               0,                      Ews]
% [                                               0,                                                0,                               0,                        1]

end

