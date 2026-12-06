function F = fisik(P)
% FISIK  Parameter fisik model dua arah (Lagrange) dari hasil identifikasi.
%   F = pendulum.fisik(P)
%
% Model (docs/model_dinamika.md; rujukan Saco 2019, CTMS Michigan, Siradjuddin 2017):
%   Mp*x'' + ml*cos(th)*th'' = Fm - Ff + ml*sin(th)*th'^2
%   ml*cos(th)*x'' + Jp*th'' = -b_th*th' - Tk*tanh(th'/0.02) - b2*th'|th'| - mgl*sin(th)
%   Fm = ku*u - beq*x'  (motor menyala),  Fm = -bx*x'  (motor dilepas / coast)
%
% Dari mana tiap nilai berasal (tidak ada yang ditebak):
%   M, m, l      timbangan dan uji titik seimbang (lab_kalibrasi menu 11)
%   Jp           = m*g*l/omega^2, dari ayunan bebas dengan cart diklem (menu 5)
%   b_th, Tk     = b_theta*Jp, fp_theta*Jp (redaman ayunan, menu 5)
%   ku, beq      = Mp*K/tau, Mp/tau (uji step, menu 8). Persamaan cart saja
%                  Mp*v' = ku*u - beq*v - Fk sama dengan dv = (K(u - uc) - v)/tau.
%   Fk           = ku*rho*uc: bagian deadzone yang berasal dari gesekan (mengikuti arah gerak)
%   u_dz         = (1-rho)*uc: bagian deadzone dari driver (mengikuti arah input), dalam duty
%   bx, Fk_lepas = Mp*fv_lepas, Mp*fc_lepas (uji step yang diakhiri coast)
%   Mp           = M + m. Inersia rotor/pulley (Jm/r^2) tidak teridentifikasi terpisah;
%                  pengaruhnya diuji lewat variasi parameter (pendulum.variasi).
perlu = {'M_cart', 'm_batang', 'l_pm', 'omega', 'b_theta', 'fp_theta', 'K_plus', 'K_minus', ...
    'tau_plus', 'tau_minus', 'uc_plus', 'uc_minus', 'rho_gesekan', 'fc_lepas', 'fv_lepas'};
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
for s = {'plus', 'minus'}
    n = s{1};
    F.(['ku_' n]) = F.Mp*P.(['K_' n])/P.(['tau_' n]);
    F.(['beq_' n]) = F.Mp/P.(['tau_' n]);
    F.(['Fk_' n]) = F.(['ku_' n])*P.rho_gesekan*P.(['uc_' n]);
    F.(['udz_' n]) = (1 - P.rho_gesekan)*P.(['uc_' n]);
end
F.ku = (F.ku_plus + F.ku_minus)/2;     % nilai rata-rata untuk model linear
F.beq = (F.beq_plus + F.beq_minus)/2;
F.bx = F.Mp*P.fv_lepas;
F.Fk_lepas = F.Mp*P.fc_lepas;
end
