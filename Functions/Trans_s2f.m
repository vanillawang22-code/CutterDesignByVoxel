function Matrix = Trans_s2f(phi_s,i_s2)

phi_f = phi_s / i_s2;

TransMatrix_s0_s = [cos(phi_s),-sin(phi_s),0,0;
                    sin(phi_s),cos(phi_s),0,0;
                    0         ,0         ,1,0;
                    0         ,0         ,0,1];

TransMatrix_f0_s0 = [0,1,0,0;
                     0,0,-1,0;
                     -1,0,0,0;
                     0,0,0,1];

TransMatrix_f_f0 = [cos(phi_f),sin(phi_f),0,0;
                    -sin(phi_f),cos(phi_f),0,0;
                    0          ,0         ,1,0;
                    0          ,0         ,0,1];

Matrix = TransMatrix_f_f0 *  TransMatrix_f0_s0 * TransMatrix_s0_s;

end