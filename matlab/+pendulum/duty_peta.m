function d = duty_peta(P, w)
% DUTY_PETA  Invers peta motor: duty (bertanda, belum dibulatkan) yang memberi kecepatan tunak w.
%   d = pendulum.duty_peta(P, w)
%
% w <= 0 pada arahnya memberi duty 0; w di atas V terakhir memberi duty terakhir.
% Sama persis dengan inti::dutyPeta di firmware/kendali/inti.h.
if w >= 0
    D = P.motor_duty_plus; V = P.motor_v_plus; s = 1;
else
    D = P.motor_duty_minus; V = P.motor_v_minus; s = -1;
end
a = abs(w);
n = numel(V);
if a <= 0
    d = 0;
    return
end
if a >= V(n)
    d = s*D(n);
    return
end
i = 1;
while a > V(i+1), i = i + 1; end
d = s*(D(i) + (a - V(i))*(D(i+1) - D(i))/(V(i+1) - V(i)));
end
