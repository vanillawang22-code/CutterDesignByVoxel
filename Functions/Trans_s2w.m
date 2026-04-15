function Matrix = Trans_s2w(phi_s,i_ws,lambda_w,Ews)
phi_w = phi_s * i_ws;
 
Matrix_s0s =  [cos(phi_s)  ,-sin(phi_s) ,0    ,0;
               sin(phi_s)  ,cos(phi_s)  ,0    ,0;
               0           ,0           ,1    ,0;
               0           ,0           ,0    ,1];
Matrix_w0s0 = [1           ,0                    ,0               ,Ews;
               0           ,-sin(lambda_w)       ,-cos(lambda_w)  ,0;
               0           , cos(lambda_w)       ,-sin(lambda_w)  ,0;
               0           ,0                    ,0               ,1];
Matrix_ww0 =  [cos(phi_w)  ,-sin(phi_w) ,0    ,0;
               sin(phi_w)  ,cos(phi_w)  ,0    ,0;
               0           ,0           ,1    ,0;
               0           ,0           ,0    ,1];

Matrix = Matrix_ww0 * Matrix_w0s0 * Matrix_s0s;
end