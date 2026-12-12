function R = ip_sim_ekf_lqi(P, K, opt)
% IP_SIM_EKF_LQI  (MATLAB 3) Simulasi EKF + LQI inverted pendulum
%
%   R = ip_sim_ekf_lqi()           pakai ip_params.mat, gain LQI dihitung ulang
%   R = ip_sim_ekf_lqi(P, K)       K dari ip_sim_lqi
%   R = ip_sim_ekf_lqi(P, K, opt)  opt.sa, opt.sw, opt.rscale, opt.tune = true (cari Q terbaik)
%
% Sama dengan Arduino 3: EKF dengan model nonlinear saat swing-up, kinematik saat balance.
% Untuk perbandingan, estimator alpha-beta (Arduino 2) ikut dijalankan pasif.
%   EKF state  : [x th v w]
%   prediksi   : model nonlinear (motor + batang), Jacobian F = I + Ts*J
%   Q (proses) : percepatan acak sa [m/s^2] (cart), sw [rad/s^2] (batang)
%   R (ukur)   : rscale * q^2/12  (kuantisasi encoder)

if nargin < 1 || isempty(P), P = load_params(); end
if nargin < 3, opt = struct(); end
opt = fill_opt(opt);
if nargin < 2 || isempty(K)
  [Ad, Bd] = linear_model(P);
  Aa = [Ad zeros(4,1); -P.Ts*[1 0 0 0] 1]; Ba = [Bd; 0];
  K = dare_gain(Aa, Ba, diag(opt.Q), opt.R);
end
S = swing_cfg(P);
fprintf('\n=== MATLAB 3: EKF + LQI ===\n');
fprintf('K = [%s]\n', sprintf('%.2f ', K));

%% ---------- (opsional) tuning Q EKF ----------
if opt.tune
  fprintf('tuning EKF: coba kombinasi sa, sw...\n');
  best = inf;
  for sa = opt.tuneSa
    for sw = opt.tuneSw
      o2 = opt; o2.sa = sa; o2.sw = sw; o2.Tswing = 25;
      L = simulate(P, K, S, o2, 'bottom');
      J = sqrt(mean((L.E(:,4) - L.X(:,4)).^2)) + 10*sqrt(mean((L.E(:,3) - L.X(:,3)).^2));
      ok = ~isnan(L.tCatch);
      fprintf('  sa=%5.2f sw=%5.2f  rms_w=%.4f  rms_v=%.4f  %s\n', sa, sw, ...
        sqrt(mean((L.E(:,4)-L.X(:,4)).^2)), sqrt(mean((L.E(:,3)-L.X(:,3)).^2)), ifelse(ok,'balance OK','GAGAL'));
      if ok && J < best, best = J; opt.sa = sa; opt.sw = sw; end
    end
  end
  fprintf('terpilih: sa = %.2f, sw = %.2f\n', opt.sa, opt.sw);
end

%% ---------- simulasi ----------
fprintf('EKF: sa = %.2f m/s^2, sw = %.2f rad/s^2, rscale = %.1f\n', opt.sa, opt.sw, opt.rscale);
fprintf('simulasi 1: balance dari 0.10 rad + toelan...\n');
logTop = simulate(P, K, S, opt, 'top');
fprintf('simulasi 2: swing-up dari bawah + toelan...\n');
logSw = simulate(P, K, S, opt, 'bottom');
report('balance', logTop);
report('swing-up', logSw);

R.K = K; R.sa = opt.sa; R.sw = opt.sw; R.rscale = opt.rscale;
R.logTop = logTop; R.logSwing = logSw;
R.rms = est_rms(logSw);
fprintf('error estimasi (swing-up): EKF  rms_v = %.4f m/s, rms_w = %.4f rad/s\n', R.rms.ekf);
fprintf('                           a-b  rms_v = %.4f m/s, rms_w = %.4f rad/s\n', R.rms.ab);

if opt.doPlot
  plot_log(logTop, 'MATLAB 3 - EKF+LQI: balance + toelan');
  plot_log(logSw, 'MATLAB 3 - EKF+LQI: swing-up + balance');
  plot_est(logSw, 'MATLAB 3 - kualitas estimasi EKF vs alpha-beta');
end
end

%% ======================================================================
function opt = fill_opt(opt)
d.Q = [800 60 20 1 100];      % bobot [x th v w z]
d.R = 0.3;
d.mismatch = [1 1 1 1];      % pengali C, B, VF, w0^2 untuk plant "asli" (uji ketahanan)
d.doPlot = true;
d.Ttop = 15; d.Tswing = 35;
d.poke = 0.5;                % toelan [rad/s]
d.sa = 1.5; d.sw = 10.0; d.rscale = 4.0;   % tuning EKF
d.tune = false; d.tuneSa = [0.5 1.5 4]; d.tuneSw = [1 4 12];
f = fieldnames(d);
for i = 1:numel(f), if ~isfield(opt, f{i}), opt.(f{i}) = d.(f{i}); end, end
end

function P = load_params()
if exist('ip_params.mat', 'file')
  s = load('ip_params.mat'); P = s.P;
  fprintf('pakai ip_params.mat\n');
else
  fprintf('ip_params.mat tidak ada -> pakai nilai default\n');
  P = struct('dirCart',1,'dirPole',-1,'dirMotor',1,'travel',0.275,'span',9482, ...
    'qCart',2.9e-5,'poleCpr',4000,'vsupply',12,'vsPos',1.1,'vsNeg',1.1, ...
    'C',20,'B',0.74,'VF',0.8,'T0',1.06,'w0sq',35.1,'zeta',0.004,'dpend',0.05, ...
    'Ts',0.005,'g',9.81,'Umax',10,'Ilim',0.25);
end
end

function [Ad, Bd, Ac, Bc] = linear_model(P)
% state [x th v w], linearisasi di tegak
w2 = P.w0sq; iL = w2 / P.g;
Ac = [0 0 1 0; 0 0 0 1; 0 0 -P.C 0; 0 w2 iL*P.C -P.dpend];
Bc = [0; 0; P.B; -iL*P.B];
M = expm([Ac Bc; zeros(1,5)] * P.Ts);     % zero-order hold
Ad = M(1:4,1:4); Bd = M(1:4,5);
end

function K = dare_gain(A, B, Q, R)
% gain LQR diskrit lewat Structured Doubling Algorithm (tanpa toolbox)
n = size(A,1);
Ak = A; Gk = B*(R\B'); Hk = Q;
for it = 1:100
  W = inv(eye(n) + Gk*Hk);
  An = Ak*W*Ak;
  Gn = Gk + Ak*W*Gk*Ak';
  Hn = Hk + Ak'*Hk*W*Ak;
  done = max(abs(Hn(:) - Hk(:))) < 1e-11*max(abs(Hn(:)));
  Ak = An; Gk = Gn; Hk = Hn;
  if done, break; end
end
Pr = Hk;
K = (R + B'*Pr*B) \ (B'*Pr*A);
end

function S = swing_cfg(P)
% sama dengan #define di Arduino 2/3
S.Xsw = 0.08; S.Wsw = 1.2; S.Ken = 4.0; S.EnAim = 0.05; S.Tlead = 0.20;
S.Kp = 220; S.Kd = 28; S.Xstart = 0.04; S.Abrake = 8;
S.catchAng = 0.30; S.catchEn = -0.25; S.catchU = 2.0; S.fallAng = 0.60;
S.guard = 0.015;
S.xHalt = 0.5*P.travel - S.guard; S.xWall = S.xHalt - 0.01;
S.abCart = 0.5; S.abPole = 0.4;
end

%% ---------------------- simulasi nonlinear ----------------------
function L = simulate(P, K, S, opt, scenario)
mm = opt.mismatch;
T.C = P.C*mm(1); T.B = P.B*mm(2); T.VF = P.VF*mm(3); T.w2 = P.w0sq*mm(4);
T.VS = max(T.VF, 0.5*(P.vsPos + P.vsNeg)); T.d = P.dpend; T.g = P.g;
xStop = 0.5*P.travel;
qth = 2*pi/P.poleCpr;

if strcmp(scenario, 'top')
  X = [0; 0.10; 0; 0]; mode = 4; Tend = opt.Ttop; tPoke = [5 10];
else
  X = [0; pi; 0; 0]; mode = 2; Tend = opt.Tswing; tPoke = [];
end
% X = [x th v w] (plant sebenarnya)
c = ctrl_init(mode);
est = [X(1); X(2); 0; 0];
Pk = diag([1e-6 1e-5 1e-2 1e-1]);
ab = est;
u = 0; acc = 0;
N = round(Tend / P.Ts);
L = struct('t',zeros(N,1),'mode',zeros(N,1),'X',zeros(N,4),'E',zeros(N,4),'u',zeros(N,1),'en',zeros(N,1), ...
  'AB',zeros(N,4),'sd',zeros(N,4),'innov',zeros(N,2));
tCatch = NaN; poked = false(1,2);
for k = 1:N
  t = (k-1)*P.Ts;
  % toelan
  if strcmp(scenario,'bottom') && ~isnan(tCatch) && isempty(tPoke), tPoke = tCatch + [5 10]; end
  for j = 1:numel(tPoke)
    if ~poked(j) && t >= tPoke(j), X(4) = X(4) + opt.poke*(-1)^(j+1); poked(j) = true; end
  end
  % ukur (encoder terkuantisasi)
  zx = round(X(1)/P.qCart)*P.qCart;
  zth = pi + round((X(2)-pi)/qth)*qth;
  % estimator: EKF (dipakai kontroler) + alpha-beta (pembanding)
  useModel = any(c.mode == [2 4]);
  [est, Pk, inn] = ekf_update(est, Pk, u, any(c.mode == 2), zx, zth, P, opt);   % model hanya saat swing-up (sama dengan Arduino 3)
  ab = ab_update(ab, u, useModel, zx, zth, P, S);
  % kontroler
  [u, c] = ctrl_step(c, est, P, K, S);
  if ~isnan(c.tCatch) && isnan(tCatch), tCatch = t; end
  % plant 5 x 1 ms
  for s = 1:5
    [X, acc] = plant_step(X, u, T, 0.001, xStop);
  end
  L.t(k) = t; L.mode(k) = c.mode; L.X(k,:) = [X(1) wrap(X(2)) X(3) X(4)];
  L.E(k,:) = [est(1) wrap(est(2)) est(3) est(4)]; L.u(k) = u;
  L.AB(k,:) = [ab(1) wrap(ab(2)) ab(3) ab(4)]; L.sd(k,:) = sqrt(diag(Pk))'; L.innov(k,:) = inn';
  L.en(k) = X(4)^2/(2*T.w2) + cos(X(2)) - 1;
end
L.tCatch = tCatch; L.scenario = scenario;
end

function [X, a] = plant_step(X, u, T, h, xStop)
x = X(1); th = X(2); v = X(3); w = X(4);
if abs(v) < 1e-4 && abs(u) <= T.VS
  a = 0; v = 0;                                   % gesek statis menahan
else
  sv = sign(v); if sv == 0, sv = sign(u); end
  a = -T.C*v + T.B*(u - T.VF*sv);
end
vn = v + a*h;
if v ~= 0 && vn*v < 0 && abs(u) <= T.VF, vn = 0; end
a = (vn - v)/h; v = vn; x = x + v*h;
if x > xStop,  x = xStop;  if v > 0, v = 0; end, a = 0; end
if x < -xStop, x = -xStop; if v < 0, v = 0; end, a = 0; end
thdd = T.w2*sin(th) - (T.w2/T.g)*a*cos(th) - T.d*w;
w = w + thdd*h; th = th + w*h;
X = [x; th; v; w];
end

function [s, Pk, inn] = ekf_update(s, Pk, u, useModel, zx, zth, P, opt)
% sama persis dengan ekfUpdate() di Arduino 3
h = P.Ts; epsF = 0.03;
if useModel
  c = P.C; b = P.B; vf = P.VF; w2 = P.w0sq; ig = P.w0sq/P.g; dp = P.dpend; sa = opt.sa; sw = opt.sw;
else
  c = 0; b = 0; vf = 0; w2 = 0; ig = 0; dp = 0; sa = 8; sw = 40;
end
v = s(3); th = s(2); w = s(4);
tf = tanh(v/epsF);
a = -c*v + b*(u - vf*tf);
dadv = -c - b*vf*(1 - tf^2)/epsF;
al = w2*sin(th) - ig*a*cos(th) - dp*w;
s = s + [h*v + 0.5*h^2*a; h*w + 0.5*h^2*al; h*a; h*al];
F = [1 0 h 0; 0 1 0 h; 0 0 1+h*dadv 0; 0 h*(w2*cos(th) + ig*a*sin(th)) -h*ig*cos(th)*dadv 1-h*dp];
G1 = [0.5*h^2; h];
Q = zeros(4); Q([1 3],[1 3]) = sa^2*(G1*G1'); Q([2 4],[2 4]) = sw^2*(G1*G1');
Pn = F*Pk*F' + Q;
H = [1 0 0 0; 0 1 0 0];
qth = 2*pi/P.poleCpr;
Rm = opt.rscale*diag([P.qCart^2 qth^2])/12;
Sm = H*Pn*H' + Rm;
G = Pn*H'/Sm;
inn = [zx; zth] - H*s;
s = s + G*inn;
Pk = (eye(4) - G*H)*Pn;
Pk = 0.5*(Pk + Pk');
end

function est = ab_update(est, u, useModel, zx, zth, P, S)
h = P.Ts; aC = 0; aP = 0;
if useModel
  aC = -P.C*est(3) + P.B*(u - P.VF*tanh(est(3)/0.01));
  aP = P.w0sq*sin(est(2)) - (P.w0sq/P.g)*aC*cos(est(2)) - P.dpend*est(4);
end
[est(1), est(3)] = ab_track(est(1), est(3), zx, aC, S.abCart, h);
[est(2), est(4)] = ab_track(est(2), est(4), zth, aP, S.abPole, h);
end

function [p, v] = ab_track(p, v, z, acc, alpha, h)
beta = alpha^2/(2 - alpha);
pp = p + h*v + 0.5*h*h*acc; vp = v + h*acc;
r = z - pp;
p = pp + alpha*r; v = vp + (beta/h)*r;
end

%% ---------------------- kontroler (port dari Arduino) ----------------------
function c = ctrl_init(mode)
c.mode = mode; c.tMode = 0; c.xInt = 0; c.swStart = true; c.swClock = 0;
c.swPrev = 0; c.swDs = 0; c.mvPush = 0; c.mvOk = 0; c.tCatch = NaN;
end

function [u, c] = ctrl_step(c, e, P, K, S)
x = e(1); th = e(2); v = e(3); w = e(4); h = P.Ts; u = 0;
en = w^2/(2*P.w0sq) + cos(th) - 1;
switch c.mode
  case 2   % swing-up
    if en < -1.995, c.swStart = true; elseif en > -1.99, c.swStart = false; end
    if c.swStart
      c.swClock = c.swClock + h;
      xr = S.Xstart*sin(sqrt(P.w0sq)*c.swClock);
      c.swPrev = w*cos(th);
    else
      s = w*cos(th); ds = (s - c.swPrev)/h; c.swPrev = s;
      c.swDs = c.swDs + 0.2*(ds - c.swDs);
      g = min(max(S.Ken*(S.EnAim - en), -0.5), 1.0);
      xr = S.Xsw*g*tanh((s + S.Tlead*c.swDs)/S.Wsw);
    end
    a = S.Kp*(xr - x) - S.Kd*v;
    room = S.xWall - abs(x);
    if x*v > 0 && room < v^2/(2*S.Abrake) + 0.005, a = -sign(v)*S.Abrake; end
    thw = wrap(th);
    uL = -(K(1)*x + K(2)*thw + K(3)*v + K(4)*w);
    if abs(thw) < S.catchAng && en > S.catchEn && abs(uL) < S.catchU*P.Umax && abs(x) < S.xWall - 0.035
      c = set_mode(c, 4); c.xInt = 0; c.tCatch = 1; u = 0; return;
    end
    fr = P.VF; if abs(v) < 0.01, fr = max(P.VF, 0.5*(P.vsPos + P.vsNeg)); end
    u = (a + P.C*v)/P.B + fr*tanh((v + 0.04*a)/0.01);
    u = min(max(u, -P.Umax), P.Umax);
  case 4   % balance LQI
    thw = wrap(th);
    stopD = v^2/(2*(P.B*P.Umax + P.C*abs(v)));
    if abs(thw) > S.fallAng || (x*v > 0 && abs(x) + 1.5*stopD + 0.005 > S.xWall)
      c = set_mode(c, 3); return;
    end
    u = -(K(1)*x + K(2)*thw + K(3)*v + K(4)*w + K(5)*c.xInt);
    if abs(u) < P.Umax, c.xInt = min(max(c.xInt - h*x, -P.Ilim), P.Ilim); end
    aP = -P.C*v + P.B*u;
    u = u + 0.7*P.VF*tanh((v + 0.03*aP)/0.04);
    u = min(max(u, -P.Umax), P.Umax);
  case 3   % jatuh: rem, ke tengah, swing lagi
    if abs(v) > 0.05 && c.tMode < 1.0
      u = -sign(v)*P.Umax; c.mvPush = 0;
    else
      ev = min(max(1.5*(0 - x), -0.08), 0.08) - v;
      if abs(x) < 0.01 && abs(v) < 0.01
        c.mvOk = c.mvOk + h; u = 0;
        if c.mvOk > 0.25, c = set_mode(c, 2); c.swStart = true; c.swClock = 0; c.swDs = 0; end
      else
        c.mvOk = 0;
        c.mvPush = min(max(c.mvPush + 25*ev*h, -6), 6);
        u = min(max(c.mvPush + 40*ev, -6), 6);
      end
    end
end
c.tMode = c.tMode + h;
end

function c = set_mode(c, m)
c.mode = m; c.tMode = 0; c.mvPush = 0; c.mvOk = 0;
end

function a = wrap(a)
a = mod(a + pi, 2*pi) - pi;
end

%% ---------------------- laporan & grafik ----------------------
function report(name, L)
bal = L.mode == 4;
fprintf('[%s] ', name);
if ~isnan(L.tCatch), fprintf('balance mulai t = %.1f s, ', L.t(find(bal,1))); end
fprintf('waktu balance %.1f s dari %.1f s, max|x| %.3f m, max|u| %.1f V\n', ...
  sum(bal)*(L.t(2)-L.t(1)), L.t(end), max(abs(L.X(:,1))), max(abs(L.u)));
end

function r = est_rms(L)
r.ekf = [sqrt(mean((L.E(:,3)-L.X(:,3)).^2)) sqrt(mean((L.E(:,4)-L.X(:,4)).^2))];
r.ab  = [sqrt(mean((L.AB(:,3)-L.X(:,3)).^2)) sqrt(mean((L.AB(:,4)-L.X(:,4)).^2))];
end

function y = ifelse(c, a, b)
if c, y = a; else, y = b; end
end

function plot_est(L, ttl)
figure('Name', ttl, 'Color', 'w');
subplot(3,1,1);
plot(L.t, L.X(:,4), 'k', L.t, L.E(:,4), 'b', L.t, L.AB(:,4), 'r:'); grid on;
ylabel('\omega [rad/s]'); legend('asli', 'EKF', 'alpha-beta'); title(ttl);
subplot(3,1,2);
e = L.E(:,4) - L.X(:,4);
plot(L.t, e, 'b', L.t, 3*L.sd(:,4), 'k--', L.t, -3*L.sd(:,4), 'k--'); grid on;
ylabel('error \omega EKF'); legend('error', '\pm3\sigma (dari P)');
subplot(3,1,3);
plot(L.t, L.E(:,3) - L.X(:,3), 'b', L.t, L.AB(:,3) - L.X(:,3), 'r:'); grid on;
ylabel('error v [m/s]'); xlabel('t [s]'); legend('EKF', 'alpha-beta');
end

function plot_log(L, ttl)
figure('Name', ttl, 'Color', 'w');
subplot(4,1,1); plot(L.t, L.X(:,2), L.t, L.E(:,2), '--'); grid on; ylabel('\theta [rad]');
legend('asli', 'estimasi'); title(ttl);
subplot(4,1,2); plot(L.t, L.X(:,1)*100, L.t, L.E(:,1)*100, '--'); grid on; ylabel('x [cm]');
subplot(4,1,3); plot(L.t, L.u); grid on; ylabel('u [V]');
subplot(4,1,4); plot(L.t, L.en, L.t, L.mode/2 - 2.5); grid on; ylabel('energi / mode');
xlabel('t [s]'); legend('energi', 'mode (skala)');
end
