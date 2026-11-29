function M = model_linear(P, Ts)
% MODEL_LINEAR  Model linear di posisi tegak dan menggantung, serta model diskrit ZOH.
% State [x-xref, v, sudut, kecepatan sudut]; sudut = phi (tegak) atau theta (gantung).
% Input u_model = input ternormalisasi setelah deadzone dikompensasi.
w2 = P.omega^2;
M.A = [0 1 0 0; 0 -1/P.tau 0 0; 0 0 0 1; 0 -P.c/P.tau w2 -P.b_theta];
M.B = [0; P.K/P.tau; 0; P.c*P.K/P.tau];
M.C = [1 0 0 0; 0 0 1 0];
M.D = zeros(2, 1);
% cos(theta) berganti tanda di posisi menggantung
M.A_gantung = [0 1 0 0; 0 -1/P.tau 0 0; 0 0 0 1; 0 P.c/P.tau -w2 -P.b_theta];
M.B_gantung = [0; P.K/P.tau; 0; -P.c*P.K/P.tau];
E = expm([M.A M.B; zeros(1, 5)]*Ts);
M.Ad = E(1:4, 1:4);
M.Bd = E(1:4, 5);
M.Ts = Ts;
end
