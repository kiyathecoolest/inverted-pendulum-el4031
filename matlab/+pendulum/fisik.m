function F = fisik(P)
% FISIK  Parameter fisik model dua arah (Lagrange) dari hasil identifikasi.
%   F = pendulum.fisik(P)
%
% Model (docs/model_dinamika.md; rujukan Saco 2019, CTMS Michigan, Siradjuddin 2017):
%   Mp*x'' + ml*cos(th)*th'' = Fm + ml*sin(th)*th'^2
%   ml*cos(th)*x'' + Jp*th'' = -b_th*th' - Tk*tanh(th'/0.02) - b2*th'|th'| - mgl*sin(th)
%   Fm = Mp*(V(u) - x')/T(u)          motor menyala (peta tak linear, pendulum.peta_motor)
%   Fm = -bx*x' - Fk_lepas*sign(x')   motor dilepas / coast
%
% Dari mana tiap nilai berasal (tidak ada yang ditebak):
%   M, m, l      timbangan dan uji titik seimbang (lab_kalibrasi menu 11)
%   Jp           = m*g*l/omega^2, dari ayunan bebas dengan cart diklem (menu 5)
%   b_th, Tk     = b_theta*Jp, fp_theta*Jp (redaman ayunan, menu 5)
%   V(u), T(u)   peta per arah dari fit setiap uji step (menu 8). Gesekan saat motor menyala
%                sudah termasuk di dalamnya (keputusan 9 Des 2026; menggantikan K, uc, tau, rho).
%   bx, Fk_lepas = Mp*fv_lepas, Mp*fc_lepas (uji step yang diakhiri coast)
%   Mp           = M + m. Inersia rotor/pulley (Jm/r^2) tidak teridentifikasi terpisah;
%                  pengaruhnya diuji lewat variasi parameter (pendulum.variasi).
%
% Model LINEAR untuk LQR/observer memakai input kecepatan perintah w (m/s):
%   Mp*v' = ku*w - beq*v,  ku = beq = Mp/tau_bal
% tau_bal = rata-rata T kedua arah pada tingkat duty terendah yang diukur (titik kerja balancing,
% kecepatan kecil). Ini pilihan desain; T sebenarnya naik sampai sekitar 65 ms di duty 1, dan
% perbedaannya diuji lewat simulasi nonlinear (alat memakai peta penuh).
perlu = {'M_cart', 'm_batang', 'l_pm', 'omega', 'b_theta', 'fp_theta', 'motor_duty_plus', ...
    'motor_duty_minus', 'motor_v_plus', 'motor_v_minus', 'motor_tau_plus', 'motor_tau_minus', ...
    'fc_lepas', 'fv_lepas'};
kurang = perlu(~isfield(P, perlu));
if ~isempty(kurang)
    error('Parameter fisik belum lengkap: %s.', strjoin(kurang, ', '));
end
if isfield(P, 'g'), F.g = P.g; else, F.g = 9.81; end
F.M = P.M_cart;
F.m = P.m_batang;
F.l = P.l_pm;
F.Mp = F.M + F.m;
F.ml = F.m*F.l;
F.mgl = F.m*F.g*F.l;
F.Jp = F.mgl/P.omega^2;
F.b_th = P.b_theta*F.Jp;
F.Tk = P.fp_theta*F.Jp;
if isfield(P, 'b2_theta'), F.b2 = P.b2_theta*F.Jp; else, F.b2 = 0; end  % redaman kuadratik (amplitudo besar)
F.c = F.ml/F.Jp;                       % = omega^2/g; c_ukur dari data adalah pemeriksanya
F.Delta = F.Mp*F.Jp - F.ml^2;          % determinan matriks inersia di posisi tegak/gantung
if F.Delta <= 0
    error('Mp*Jp - (ml)^2 <= 0: cek massa, l, dan omega.');
end
F.tau_bal = (P.motor_tau_plus(2) + P.motor_tau_minus(2))/2;
F.ku = F.Mp/F.tau_bal;                 % N per (m/s) kecepatan perintah, hanya model linear
F.beq = F.Mp/F.tau_bal;
F.bx = F.Mp*P.fv_lepas;
F.Fk_lepas = F.Mp*P.fc_lepas;
end
