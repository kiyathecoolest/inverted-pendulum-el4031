function M = model_linear(P, Ts)
% MODEL_LINEAR  Model dua arah dilinearkan di posisi tegak dan menggantung, plus ZOH.
% State [x-xref, v, sudut, kecepatan sudut]; sudut = phi = theta - pi (tegak) atau theta (gantung).
% Input u_model = kecepatan tunak yang diminta w (m/s); duty dihitung dari invers peta motor
% (pendulum.duty_peta). Gaya motor linear = ku*w - beq*v dengan ku = beq = Mp/tau_bal.
%
% Tegak (theta = pi + phi, sin -> -phi, cos -> -1, suku ml*phi*phi'^2 dibuang):
%   Mp*x'' - ml*phi'' = ku*u - beq*v
%   -ml*x'' + Jp*phi'' = mgl*phi - b_th*phi'
% Gesekan Coulomb dan tanh poros tidak punya bentuk linear di kecepatan nol, jadi tidak masuk A, B.
% Urutan state di sini [x v phi dphi]; dokumen rujukan memakai [x phi v dphi].
F = pendulum.fisik(P);
D = F.Delta;
M.A = [0, 1, 0, 0;
       0, -F.Jp*F.beq/D, F.ml^2*F.g/D, -F.ml*F.b_th/D;
       0, 0, 0, 1;
       0, -F.ml*F.beq/D, F.Mp*F.mgl/D, -F.Mp*F.b_th/D];
M.B = [0; F.Jp*F.ku/D; 0; F.ml*F.ku/D];
M.C = [1 0 0 0; 0 0 1 0];
M.D = zeros(2, 1);
% Menggantung (theta kecil, cos -> 1): stabil, frekuensi alami lebih tinggi dari omega
% karena cart ikut bergerak.
M.A_gantung = [0, 1, 0, 0;
               0, -F.Jp*F.beq/D, F.ml^2*F.g/D, F.ml*F.b_th/D;
               0, 0, 0, 1;
               0, F.ml*F.beq/D, -F.Mp*F.mgl/D, -F.Mp*F.b_th/D];
M.B_gantung = [0; F.Jp*F.ku/D; 0; -F.ml*F.ku/D];
E = expm([M.A M.B; zeros(1, 5)]*Ts);
M.Ad = E(1:4, 1:4);
M.Bd = E(1:4, 5);
M.Ts = Ts;
M.fisik = F;
end
