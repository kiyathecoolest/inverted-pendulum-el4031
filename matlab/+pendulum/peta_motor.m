function [V, T] = peta_motor(P, u)
% PETA_MOTOR  Kecepatan tunak V (m/s, bertanda) dan konstanta waktu T (s) untuk duty u (-1..1).
%   [V, T] = pendulum.peta_motor(P, u)
%
% Model motor menyala (identifikasi.m, keputusan 9 Des 2026):  dv/dt = (V(u) - v)/T(u)
% Tabel per arah: P.motor_duty_<arah> (naik, elemen pertama d0 = duty saat V = 0),
% P.motor_v_<arah> (naik, elemen pertama 0), P.motor_tau_<arah>.
% Interpolasi linear; di bawah d0, V = 0; di atas duty terakhir, nilai terakhir dipakai.
% Sama persis dengan inti::petaV di firmware/kendali/inti.h.
if u >= 0
    D = P.motor_duty_plus; Vt = P.motor_v_plus; Tt = P.motor_tau_plus; s = 1;
else
    D = P.motor_duty_minus; Vt = P.motor_v_minus; Tt = P.motor_tau_minus; s = -1;
end
d = abs(u);
V = s*interp_tabel(D, Vt, d);
T = interp_tabel(D, Tt, d);
end

function y = interp_tabel(x, y_, d)
n = numel(x);
if d <= x(1), y = y_(1); return; end
if d >= x(n), y = y_(n); return; end
i = 1;
while d > x(i+1), i = i + 1; end
y = y_(i) + (d - x(i))*(y_(i+1) - y_(i))/(x(i+1) - x(i));
end
