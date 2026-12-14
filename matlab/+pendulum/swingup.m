function [um, a] = swingup(P, S, t, x, v, th, w, skala)
% SWINGUP  Hukum swing-up untuk model dua arah (sama persis dengan inti::Kendali::swingup).
%   [um, a] = pendulum.swingup(P, S, t, x, v, theta, dtheta, skala)
%
% 1) Target posisi cart dari energi (sama dengan hukum lama):
%       E  = w^2/(2 omega^2) - cos(theta) - 1        (-2 menggantung diam, 0 tegak diam)
%       xr = A*sat(-3E)*sign(w_p cos theta_p)        (theta_p, w_p: fase S.lead detik ke depan)
%    Dalam S.zona dari tegak (|phi| < zona) xr = 0: cart kembali ke tengah dan batang meluncur
%    tanpa dipompa, supaya pembalikan cart tidak mendorong batang turun lagi sebelum ditangkap.
%    Servo posisi menghasilkan percepatan yang diminta, seperti pada model cart satu arah:
%       u1 = sat(kp (xr - x), um_maks),   a = (u1 - v)/tau_sw
%    (um dan u1 = kecepatan tunak yang diminta, m/s; tau_sw = T peta motor di duty teruji)
% 2) Input motor yang menghasilkan a pada model dua arah (pendulum.fisik):
%       Me x'' = Mp (um - v)/tau_sw + R,  R = ml sin(th) w^2 + ml cos(th)(b_th w + mgl sin(th))/Jp
%    dibagi Mp (gesekan sudah termasuk di peta motor):
%       um = tau_sw*(1 - mu*c*cos^2) a + v - tau_sw*mu*(sin*w^2 + cos*(b_theta w + omega^2 sin))
%    mu = ml/Mp (m), c = ml/Jp = omega^2/g. Tanpa suku R, gaya reaksi batang melawan dorongan
%    motor pada sudut besar dan energi berhenti naik (temuan 5 Des 2026).
if nargin < 8, skala = 1; end
A = S.A*skala;
if t < 0.2
    xr = A;                                  % dorongan awal: batang masih diam
else
    E = w^2/(2*P.omega^2) - cos(th) - 1;
    tp = th; wp = w;
    for j = 1:4                              % prediksi fase singkat ke depan
        wp = wp - P.omega^2*sin(tp)*S.lead/4;
        tp = tp + wp*S.lead/4;
    end
    xr = A*max(-1, min(1, -3*E))*sign(wp*cos(tp));
    if abs(pendulum.wrap(th - pi)) < S.zona, xr = 0; end   % zona luncur: batang meluncur ke atas
end
u1 = max(-P.um_maks, min(P.um_maks, S.kp*(xr - x)));
a = (u1 - v)/P.tau_sw;
st = sin(th); ct = cos(th);
R = P.mu*(st*w^2 + ct*(P.b_theta*w + P.omega^2*st));     % reaksi batang / Mp (m/s^2)
um = P.tau_sw*(1 - P.mu*P.c*ct^2)*a + v - P.tau_sw*R;
end
