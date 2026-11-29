function D = rancang(P)
% RANCANG  Model diskrit, gain DLQR (K), dan gain observer (L).
D.Ts = 0.01;
M = pendulum.model_linear(P, D.Ts);
D.Ad = M.Ad;
D.Bd = M.Bd;
D.C = M.C;
% Bobot Bryson: deviasi terbesar yang diinginkan (pilihan desain, bisa di-tuning)
D.Q = diag([1/(0.5*P.X)^2, 1/P.v_maks^2, 1/deg2rad(6)^2, 1/(deg2rad(6)*P.omega)^2]);
D.R = 1/(0.7*P.um_maks)^2;
D.K = dlqr(D.Ad, D.Bd, D.Q, D.R);
D.alpha = 0.5;                                 % filter EMA untuk C1 dan swing-up
s = log(eig(D.Ad - D.Bd*D.K))/D.Ts;
cepat = min(2*max(abs(real(s))), 60);          % dibatasi karena noise kuantisasi
D.pole_obs = exp(-cepat*[1 1.1 1.2 1.3]*D.Ts);
D.L = place(D.Ad', D.C', D.pole_obs)';
end
