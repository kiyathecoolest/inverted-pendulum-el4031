function D = rancang(P, opsi_obs)
% RANCANG  Model diskrit, gain DLQR (K), dan gain observer (L).
% opsi_obs (opsional) diteruskan ke pendulum.rancang_observer (bagian Controller 2).
if nargin < 2, opsi_obs = struct(); end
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
% Observer Controller 2 (Anggota C): lihat pendulum.rancang_observer
O = pendulum.rancang_observer(D, P, opsi_obs);
D.L = O.L;
% jsonencode (rancangan.json) tidak menerima bilangan kompleks: simpan |z| bila kompleks.
if isreal(O.pole), D.pole_obs = O.pole; else, D.pole_obs = abs(O.pole); end
D.metode_obs = O.metode;
end
