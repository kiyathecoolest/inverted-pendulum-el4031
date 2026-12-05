function [A1, A2, A2e] = matriks_loop(D)
% MATRIKS_LOOP  Matriks loop tertutup lengkap untuk pembuktian kestabilan.
%   [A1, A2, A2e] = pendulum.matriks_loop(D)
%
% A1: C1 = plant + pengukuran sebelumnya + filter EMA (orde 8)
%   state [x(k); y(k-1); vf(k-1)],  y = C*x = [x; phi],  vf = [v; dphi] terfilter
%   vf(k) = a/T*(y(k) - y(k-1)) + (1-a)*vf(k-1)
%   u(k)  = -Kp*y(k) - Kv*vf(k),  Kp = K([1 3]), Kv = K([2 4])
%
% A2: C2 = plant + prediction observer (orde 8), state [x(k); xh(k)]
%   x(k+1)  = Ad*x - Bd*K*xh
%   xh(k+1) = Ad*xh + Bd*u + L*(C*x - C*xh) = L*C*x + (Ad - Bd*K - L*C)*xh
%
% A2e: A2 setelah transformasi ke [x; e], e = x - xh (separation principle):
%   A2e = [Ad - Bd*K,  Bd*K;  0,  Ad - L*C]
%   segitiga atas blok, jadi eig(A2) = eig(Ad - Bd*K) U eig(Ad - L*C).
a = D.alpha; T = D.Ts;
Kp = D.K([1 3]); Kv = D.K([2 4]);
F = [D.Ad zeros(4); D.C zeros(2, 4); a/T*D.C, -a/T*eye(2), (1-a)*eye(2)];
U = [-(Kp*D.C + a/T*Kv*D.C), a/T*Kv, -(1-a)*Kv];
A1 = F + [D.Bd; zeros(4, 1)]*U;
A2 = [D.Ad, -D.Bd*D.K; D.L*D.C, D.Ad - D.Bd*D.K - D.L*D.C];
Tr = [eye(4) zeros(4); eye(4) -eye(4)];     % [x; e] = Tr*[x; xh], Tr = inv(Tr)
A2e = Tr*A2/Tr;
end
