function R = ip_openloop_compare(src, P)
% IP_OPENLOOP_COMPARE  Bandingkan respon OPEN LOOP rig asli dengan model hasil identifikasi
%
%   ip_openloop_compare('ip_live_lqi_xxx.mat')   hasil rekaman ip_live_lqi saat Arduino 0 (open loop) jalan
%   ip_openloop_compare('log.txt')               log teks berisi baris "D,..."
%   ip_openloop_compare(src, P)                  P = struct parameter (default: ip_params.mat)
%
% Tiap uji (mode 2 = input jalan, mode 3 = ayunan bebas) disimulasikan dengan model nonlinear
%   v'   = -C v + B (u - VF sgn v)            (gesek statis VS menahan cart yang diam)
%   th'' = w0^2 sin th - (w0^2/g) v' cos th - d th'
% memakai tegangan u yang SAMA dengan yang direkam, mulai dari keadaan awal yang terukur.

if nargin < 2 || isempty(P)
  s = load('ip_params.mat'); P = s.P;
end
D = load_data(src);
if ~isfield(P, 'g'), P.g = 9.81; end
if ~isfield(P, 'dpend'), P.dpend = 2*P.zeta*sqrt(P.w0sq); end

% cari potongan uji: mulai mode 2, berakhir saat mode keluar dari {2,3}
m = D.mode(:);
st = find(m == 2 & [true; m(1:end-1) ~= 2]);
if isempty(st), error('tidak ada uji open loop (mode 2) di data ini'); end
R = struct('t', {}, 'x', {}, 'xm', {}, 'phi', {}, 'phim', {}, 'u', {}, 'fitX', {}, 'fitPhi', {});
for k = 1:numel(st)
  i0 = st(k);
  i1 = i0;
  while i1 < numel(m) && any(m(i1+1) == [2 3]), i1 = i1 + 1; end
  r = i0:i1;
  t  = D.t(r) - D.t(i0);
  u  = D.u(r);
  xm = D.xm(r);
  phim = wrap(D.thm(r) - pi);          % simpangan dari posisi menggantung
  [xs, phis] = simulate(P, t, u, xm(1), phim(1));
  fx = fitpct(xm, xs); fp = fitpct(phim, phis);
  R(k) = struct('t', t, 'x', xs, 'xm', xm, 'phi', phis, 'phim', phim, 'u', u, 'fitX', fx, 'fitPhi', fp);
  fprintf('uji %d (%.1f s): fit x = %.0f %%, fit sudut = %.0f %%  | RMS error x = %.2f cm, sudut = %.3f rad\n', ...
    k, t(end), fx, fp, 100*sqrt(mean((xm - xs).^2)), sqrt(mean((phim - phis).^2)));
  plot_one(R(k), k);
end
fprintf('fit = 100 (1 - ||ukur - model|| / ||ukur - rata2||);  100 %% = sama persis, 0 %% = sama buruknya dengan garis rata\n');
end

%% =====================================================================
function D = load_data(src)
[~, ~, ext] = fileparts(src);
if strcmpi(ext, '.mat')
  s = load(src); D = s.D; return;
end
L = strsplit(fileread(src), {sprintf('\r\n'), sprintf('\n')});
M = [];
for i = 1:numel(L)
  ln = strtrim(L{i});
  if strncmp(ln, 'D,', 2)
    f = sscanf(ln(3:end), '%f,')';
    if numel(f) >= 9, M(end+1, :) = f(1:9); end %#ok<AGROW>
  end
end
D.t = M(:,1)/1000; D.mode = M(:,2); D.x = M(:,3); D.th = M(:,4); D.v = M(:,5);
D.w = M(:,6); D.u = M(:,7); D.xm = M(:,8); D.thm = M(:,9);
end

function [xs, phis] = simulate(P, t, u, x0, phi0)
VS = max(P.VF, 0.5*(P.vsPos + P.vsNeg));
X = [x0; pi + phi0; 0; 0];
h = 0.001;
xs = zeros(size(t)); phis = zeros(size(t));
xs(1) = x0; phis(1) = phi0;
for k = 2:numel(t)
  n = max(1, round((t(k) - t(k-1))/h));
  for j = 1:n
    X = plant_step(X, u(k-1), P, VS, h);
  end
  xs(k) = X(1); phis(k) = wrap(X(2) - pi);
end
end

function X = plant_step(X, u, P, VS, h)
x = X(1); th = X(2); v = X(3); w = X(4);
xStop = 0.5*P.travel;
if abs(v) < 1e-4 && abs(u) <= VS
  a = 0; v = 0;
else
  sv = sign(v); if sv == 0, sv = sign(u); end
  a = -P.C*v + P.B*(u - P.VF*sv);
end
vn = v + a*h;
if v ~= 0 && vn*v < 0 && abs(u) <= P.VF, vn = 0; end
a = (vn - v)/h; v = vn; x = x + v*h;
if abs(x) > xStop, x = sign(x)*xStop; v = 0; a = 0; end
thdd = P.w0sq*sin(th) - (P.w0sq/P.g)*a*cos(th) - P.dpend*w;
w = w + thdd*h; th = th + w*h;
X = [x; th; v; w];
end

function f = fitpct(y, ym)
f = 100*(1 - norm(y - ym)/max(norm(y - mean(y)), eps));
end

function a = wrap(a)
a = mod(a + pi, 2*pi) - pi;
end

function plot_one(r, k)
figure('Name', sprintf('Open loop uji %d: ukur vs model', k), 'Color', 'w', 'NumberTitle', 'off');
subplot(3,1,1); plot(r.t, r.xm*100, 'k', r.t, r.x*100, 'r--'); grid on;
ylabel('x [cm]'); legend('ukur', 'model', 'Location', 'best');
title(sprintf('uji %d open loop: fit x %.0f %%, fit sudut %.0f %%', k, r.fitX, r.fitPhi));
subplot(3,1,2); plot(r.t, r.phim, 'k', r.t, r.phi, 'r--'); grid on;
ylabel('\phi dari bawah [rad]');
subplot(3,1,3); plot(r.t, r.u, 'b'); grid on; ylabel('u [V]'); xlabel('t [s]');
end
