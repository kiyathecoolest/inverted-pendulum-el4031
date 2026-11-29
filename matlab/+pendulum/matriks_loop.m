function [A1, A2] = matriks_loop(D)
% MATRIKS_LOOP  Matriks loop tertutup lengkap untuk pembuktian kestabilan.
% A1: C1 = plant + pengukuran sebelumnya + filter EMA (orde 8)
% A2: C2 = plant + prediction observer (orde 8)
a = D.alpha; T = D.Ts;
Kp = D.K([1 3]); Kv = D.K([2 4]);
F = [D.Ad zeros(4); D.C zeros(2, 4); a/T*D.C, -a/T*eye(2), (1-a)*eye(2)];
U = [-(Kp*D.C + a/T*Kv*D.C), a/T*Kv, -(1-a)*Kv];
A1 = F + [D.Bd; zeros(4, 1)]*U;
A2 = [D.Ad, -D.Bd*D.K; D.L*D.C, D.Ad - D.Bd*D.K - D.L*D.C];
end
