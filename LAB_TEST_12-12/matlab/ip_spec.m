function S = ip_spec(P, Q, R, quiet)
% IP_SPEC  Spesifikasi LINEAR desain kendali: kestabilan, settling time, overshoot, error tunak, margin
%
%   ip_spec                  pakai ip_params.mat (rig yang terakhir diidentifikasi) + bobot dari ip_design.mat
%   ip_spec(P)               struct parameter lain
%   ip_spec(P, Q, R)         bobot LQI lain
%   ip_spec(P, Q, R, true)   tanpa cetak & tanpa grafik (dipakai ip_master)
%
% Semua hitungan memakai model LINEAR di titik tegak (diskrit ZOH, Ts = 5 ms) + gain LQI.
% Tidak butuh Control System Toolbox.

if nargin < 1 || isempty(P), s = load('ip_params.mat'); P = s.P; end
if nargin < 2 || isempty(Q) || nargin < 3 || isempty(R)
  Q = [800 60 20 1 100]; R = 0.3;
  if exist('ip_design.mat', 'file') == 2
    d = load('ip_design.mat'); if isfield(d, 'cfg'), Q = d.cfg.Q; R = d.cfg.R; end
  end
end
if nargin < 4, quiet = false; end
if ~isfield(P, 'Ts'), P.Ts = 0.005; end
if ~isfield(P, 'w0sq'), P.w0sq = (2*pi/P.T0)^2; end
if ~isfield(P, 'g'), P.g = 9.81; end
if ~isfield(P, 'dpend'), P.dpend = 2*P.zeta*sqrt(P.w0sq); end
Ts = P.Ts;

%% ---- model linear (state [x th v w], th = 0 tegak) ----
w2 = P.w0sq; iL = w2/P.g;
Ac = [0 0 1 0; 0 0 0 1; 0 0 -P.C 0; 0 w2 iL*P.C -P.dpend];
Bc = [0; 0; P.B; -iL*P.B];
M  = expm([Ac Bc; zeros(1,5)]*Ts); Ad = M(1:4,1:4); Bd = M(1:4,5);
Cy = [1 0 0 0; 0 1 0 0];                       % yang diukur: x dan theta

% augmentasi integral posisi: z[k+1] = z[k] + Ts (r - x)
Aa = [Ad zeros(4,1); -Ts 0 0 0 1]; Ba = [Bd; 0];
K  = dare_gain(Aa, Ba, diag(Q), R);
Acl = Aa - Ba*K;

S.K = K;
S.olPoles   = eig(Ac);
S.ctrbRank  = rank(ctrb_(Ac, Bc));
S.obsvRank  = rank(obsv_(Ac, Cy));
zc = eig(Acl); sc = log(zc)/Ts;
S.clPolesZ  = zc; S.clPolesS = sc;
S.clAbsMax  = max(abs(zc));
S.zetaCL    = -real(sc)./abs(sc);
S.wnCL      = abs(sc);

%% ---- respon 1: batang miring 0.1 rad, r = 0 (regulasi) ----
N = round(8/Ts); X = [0; 0.10; 0; 0; 0];
[t, Y1, U1] = run_lin(Acl, Ba, K, X, N, Ts, 0);
th = Y1(2,:); x = Y1(1,:);
S.reg.th_settle  = settle_time(t, th, 0, 0.02*0.10);     % 2 % dari simpangan awal
S.reg.th_under   = -min(th)/0.10*100;                     % lewat ke sisi lain [% dari awal]
S.reg.x_peak_cm  = max(abs(x))*100;
S.reg.x_settle   = settle_time(t, x, 0, 0.005);           % +-0.5 cm
S.reg.u_peak     = max(abs(U1));

%% ---- respon 2: step posisi cart r = 5 cm (tracking dengan integral) ----
r = 0.05; X = zeros(5,1);
[t2, Y2, U2] = run_lin(Acl, Ba, K, X, round(20/Ts), Ts, r);
x2 = Y2(1,:); th2 = Y2(2,:);
S.step.r_cm      = r*100;
S.step.rise      = rise_time(t2, x2, r);
S.step.settle    = settle_time(t2, x2, r, 0.02*r);
S.step.overshoot = max(0, (max(x2) - r)/r*100);
S.step.under     = max(0, -min(x2)/r*100);               % fase non-minimum: cart mundur dulu
S.step.ess_cm    = abs(x2(end) - r)*100;
S.step.th_peak   = max(abs(th2));
S.step.u_peak    = max(abs(U2));

%% ---- margin kestabilan (loop diputus di input motor u) ----
w = logspace(-1, log10(pi/Ts*0.999), 4000);
L = zeros(size(w));
for i = 1:numel(w)
  zz = exp(1j*w(i)*Ts);
  L(i) = K*((zz*eye(5) - Aa)\Ba);
end
[~, ~, S.PM_deg, S.wPM, S.DM_ms] = margins_(w, L);
% rentang pengali gain k (u = -k K x) yang masih stabil -> margin gain bawah & atas
ks = logspace(-2, 2, 2000); ok = false(size(ks));
for i = 1:numel(ks), ok(i) = max(abs(eig(Aa - ks(i)*Ba*K))) < 1; end
i1 = find(ok, 1); i2 = find(ok, 1, 'last');
S.kMin = ks(i1); S.kMax = ks(i2);
S.GMlow_dB = 20*log10(S.kMin); S.GMup_dB = 20*log10(S.kMax);
if i2 == numel(ks), S.GMup_dB = Inf; S.kMax = Inf; end

S.Q = Q; S.R = R;
%% ---- cetak ----
if ~quiet, print_report(S, P, Q, R, t, Y1, t2, Y2); end
end

%% =====================================================================
function [t, Y, U] = run_lin(Acl, Ba, K, X, N, Ts, r)
Er = [0; 0; 0; 0; Ts];            % masukan referensi ke integrator
t = (0:N-1)*Ts; Y = zeros(5, N); U = zeros(1, N);
for k = 1:N
  Y(:,k) = X; U(k) = -K*X;
  X = Acl*X + Er*r;
end
end

function ts = settle_time(t, y, yf, band)
i = find(abs(y - yf) > band, 1, 'last');
if isempty(i), ts = 0; elseif i == numel(t), ts = NaN; else, ts = t(i+1); end
end

function tr = rise_time(t, y, yf)
i1 = find(y >= 0.1*yf, 1); i2 = find(y >= 0.9*yf, 1);
if isempty(i1) || isempty(i2), tr = NaN; else, tr = t(i2) - t(i1); end
end

function Co = ctrb_(A, B)
n = size(A,1); Co = B; for k = 1:n-1, Co = [Co A^k*B]; end %#ok<AGROW>
end
function Ob = obsv_(A, C)
n = size(A,1); Ob = C; for k = 1:n-1, Ob = [Ob; C*A^k]; end %#ok<AGROW>
end

function [GM, wGM, PM, wPM, DM] = margins_(w, L)
% L = loop gain (u -> -u), sistem stabil loop tertutup dengan umpan balik negatif 1 + L
ph = unwrap(angle(L)); mag = abs(L);
GM = Inf; wGM = NaN; PM = Inf; wPM = NaN;
% gain margin: tempat fase = -180 (mod 360)
for i = 1:numel(w)-1
  a = mod(ph(i) + pi, 2*pi) - pi; b = mod(ph(i+1) + pi, 2*pi) - pi;
  if abs(a) > pi/2 && sign(a) ~= sign(b)            % lewat -180/+180
    g = -20*log10(mag(i));
    if abs(g) < abs(GM), GM = g; wGM = w(i); end
  end
end
% phase margin: tempat |L| = 1
for i = 1:numel(w)-1
  if (mag(i) - 1)*(mag(i+1) - 1) < 0
    p = mod(ph(i)*180/pi + 180, 360); if p > 180, p = p - 360; end
    if abs(p) < abs(PM), PM = abs(p); wPM = w(i); end
  end
end
DM = PM/180*pi/wPM*1000;           % delay margin [ms]
end

function K = dare_gain(A, B, Q, R)
n = size(A,1);
Ak = A; Gk = B*(R\B'); Hk = Q;
for it = 1:200
  W = inv(eye(n) + Gk*Hk);
  An = Ak*W*Ak; Gn = Gk + Ak*W*Gk*Ak'; Hn = Hk + Ak'*Hk*W*Ak;
  done = max(abs(Hn(:) - Hk(:))) < 1e-11*max(abs(Hn(:)));
  Ak = An; Gk = Gn; Hk = Hn;
  if done, break; end
end
K = (R + B'*Hk*B) \ (B'*Hk*A);
end

function print_report(S, P, Q, R, t, Y1, t2, Y2)
fprintf('\n===== SPESIFIKASI DESAIN KENDALI (model linear, rig) =====\n');
fprintf('C = %.2f 1/s, B = %.3f m/s^2/V, VF = %.2f V, T0 = %.3f s, w0^2 = %.2f, zeta = %.3f\n', ...
  P.C, P.B, P.VF, P.T0, P.w0sq, P.zeta);
fprintf('Q = diag(%s), R = %.2f\nK = %s\n', mat2str(Q), R, mat2str(S.K, 4));
fprintf('pole open loop (kontinu): %s\n', mat2str(S.olPoles.', 4));
fprintf('rank keterkendalian = %d / 4, rank keteramatan (ukur x, th) = %d / 4\n', S.ctrbRank, S.obsvRank);
fprintf('pole loop tertutup |z| maks = %.4f  -> %s\n', S.clAbsMax, ifelse(S.clAbsMax < 1, 'STABIL', 'TIDAK STABIL'));
for i = 1:numel(S.clPolesS)
  fprintf('   s = %8.3f %+8.3fj   wn = %7.2f rad/s   zeta = %.3f\n', real(S.clPolesS(i)), imag(S.clPolesS(i)), S.wnCL(i), S.zetaCL(i));
end
fprintf('[regulasi th0 = 0.1 rad] ts(th, 2%%) = %.2f s, lewat ke sisi lain = %.1f %%, x puncak = %.2f cm, ts(x, 0.5 cm) = %.2f s, u puncak = %.1f V\n', ...
  S.reg.th_settle, S.reg.th_under, S.reg.x_peak_cm, S.reg.x_settle, S.reg.u_peak);
fprintf('[step x = %.0f cm] tr = %.2f s, ts(2%%) = %.2f s, overshoot = %.1f %%, undershoot = %.1f %%, ess = %.3f cm, th puncak = %.3f rad, u puncak = %.1f V\n', ...
  S.step.r_cm, S.step.rise, S.step.settle, S.step.overshoot, S.step.under, S.step.ess_cm, S.step.th_peak, S.step.u_peak);
fprintf('margin gain: stabil untuk pengali K antara %.2f dan %.2f (GM bawah %.1f dB, GM atas %.1f dB)\n', S.kMin, S.kMax, S.GMlow_dB, S.GMup_dB);
fprintf('phase margin = %.1f deg (di %.1f rad/s), delay margin = %.0f ms\n', S.PM_deg, S.wPM, S.DM_ms);
try
  figure('Name', 'Spesifikasi: respon linear', 'Color', 'w');
  subplot(2,2,1); plot(t, Y1(2,:)); grid on; ylabel('\theta [rad]'); title('regulasi \theta_0 = 0.1 rad');
  subplot(2,2,3); plot(t, Y1(1,:)*100); grid on; ylabel('x [cm]'); xlabel('t [s]');
  subplot(2,2,2); plot(t2, Y2(1,:)*100, t2, S.step.r_cm*ones(size(t2)), '--'); grid on; ylabel('x [cm]'); title('step posisi cart');
  subplot(2,2,4); plot(t2, Y2(2,:)); grid on; ylabel('\theta [rad]'); xlabel('t [s]');
catch
end
end

function s = ifelse(c, a, b)
if c, s = a; else, s = b; end
end
