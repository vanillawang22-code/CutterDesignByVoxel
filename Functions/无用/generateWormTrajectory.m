function [traj_lw, traj_norchange] = generateWormTrajectory(pt_w, pt_w_norchange, omega_w, Ns, i_ws, i_2w, lambda_w, Ews, u_s, phi_s, n)
    t_array = linspace(-0.01, 0.01, n);
    traj_lw = [];
    traj_norchange = [];
    for t = t_array
        phi_now = phi_s + t * (omega_w / Ns / 60 * 2 * pi);
        T_w2f = Trans_w2f(phi_now, i_ws, i_2w, lambda_w, Ews, u_s);
        traj_lw = [traj_lw, T_w2f *pt_w];
        traj_norchange = [traj_norchange, T_w2f * pt_w_norchange];
    end
    traj_lw = traj_lw(1:3,:);
    traj_norchange = traj_norchange(1:3,:);
end
