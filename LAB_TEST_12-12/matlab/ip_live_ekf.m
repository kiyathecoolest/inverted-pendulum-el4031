function D = ip_live_ekf(src, baud)
% IP_LIVE_EKF  (MATLAB 5) Grafik live untuk Arduino 3 (EKF + LQI)
%
%   ip_live_ekf('COM8')                   live dari ESP32 (tutup Serial Monitor Arduino IDE dulu)
%   ip_live_ekf('log.txt')                putar ulang log teks (baris "D,...")
%   ip_live_ekf('ip_live_ekf_xxx.mat')    tampilkan lagi hasil yang tersimpan
%
% Tombol: Swing-up (s), Balance (b), Stop (x), Cari tengah (c), Selesai & simpan.
% Telemetri Arduino 3: D,t_ms,mode,x,th,v,w,u,x_ukur,th_ukur,sd_x,sd_th,sd_v,sd_w
% (sd = akar diagonal kovarians P dari EKF)

if nargin < 1, src = 'COM4'; end
if nargin < 2, baud = 115200; end
NCOL = 13;       % t,mode,x,th,v,w,u,x_ukur,th_ukur,sd_x,sd_th,sd_v,sd_w
TITLE = 'MATLAB 5 - live EKF + LQI (Arduino 3)';

[~, ~, ext] = fileparts(src);
if strcmpi(ext, '.mat')
  s = load(src); D = s.D; plot_summary(D, TITLE); return;
end

%% ---------- sumber data ----------
isFile = exist(src, 'file') == 2;
if isFile
  allLines = strsplit(fileread(src), {sprintf('\r\n'), sprintf('\n')});
  li = 1; sp = [];
  fprintf('putar ulang %s\n', src);
else
  fprintf('membuka %s ...\n', src);
  sp = serialport(src, baud);
  configureTerminator(sp, 'LF');
  pause(1.0); flush(sp);
end

%% ---------- figure ----------
WIN = 10;     % detik yang ditampilkan
fig = figure('Name', TITLE, 'Color', 'w', 'NumberTitle', 'off');
setappdata(fig, 'cmd', ''); setappdata(fig, 'stop', false);
set(fig, 'CloseRequestFcn', @(h, e) setappdata(h, 'stop', true));
ax(1) = subplot(4,1,1); hold on; grid on; ylabel('\theta [rad]');
hTh = plot(nan, nan, 'b'); hThm = plot(nan, nan, 'Color', [0.6 0.6 0.6]);
legend([hTh hThm], {'estimasi', 'encoder'}, 'Location', 'northwest');
hTitle = title(TITLE);
ax(2) = subplot(4,1,2); hold on; grid on; ylabel('x [cm]');
hX = plot(nan, nan, 'b'); hXm = plot(nan, nan, 'Color', [0.6 0.6 0.6]);
ax(3) = subplot(4,1,3); hold on; grid on; ylabel('\omega [rad/s]');
hW = plot(nan, nan, 'r'); hWp = plot(nan, nan, 'k:'); hWn = plot(nan, nan, 'k:');
legend([hW hWp], {'estimasi EKF', '\pm3\sigma'}, 'Location', 'northwest');
ax(4) = subplot(4,1,4); hold on; grid on; ylabel('u [V]'); xlabel('t [s]');
hU = plot(nan, nan, 'k');
set(ax(4), 'YLim', [-11 11]);
add_buttons(fig);

%% ---------- loop ----------
D = zeros(20000, NCOL); n = 0; ev = {}; buf = '';
tWall = tic; tDraw = 0; t0data = NaN;
while ~getappdata(fig, 'stop')
  % perintah dari tombol
  c = getappdata(fig, 'cmd');
  if ~isempty(c)
    setappdata(fig, 'cmd', '');
    if c == 'q', break; end
    if ~isempty(sp), write(sp, c, 'char'); end
    ev{end+1} = sprintf('[kirim] %s', c); %#ok<AGROW>
  end
  % ambil baris baru
  newLines = {};
  if isFile
    tNow = toc(tWall);
    while li <= numel(allLines)
      ln = allLines{li};
      if strncmp(ln, 'D,', 2)
        f = sscanf(ln(3:end), '%f,');
        if isnan(t0data), t0data = f(1)/1000; end
        if f(1)/1000 - t0data > tNow * 4, break; end   % putar ulang 4x lebih cepat
      end
      newLines{end+1} = ln; li = li + 1; %#ok<AGROW>
    end
    if li > numel(allLines), setappdata(fig, 'stop', true); end
  else
    nb = sp.NumBytesAvailable;
    if nb > 0
      buf = [buf char(read(sp, nb, 'char'))]; %#ok<AGROW>
      k = find(buf == sprintf('\n'), 1, 'last');
      if ~isempty(k)
        newLines = strsplit(buf(1:k-1), sprintf('\n'));
        buf = buf(k+1:end);
      end
    end
  end
  % parse
  for i = 1:numel(newLines)
    ln = strtrim(newLines{i});
    if strncmp(ln, 'D,', 2)
      f = sscanf(ln(3:end), '%f,')';
      if numel(f) ~= NCOL, continue; end
      n = n + 1;
      if n > size(D,1), D = [D; zeros(20000, NCOL)]; end %#ok<AGROW>
      D(n,:) = [f(1)/1000 f(2:end)];
    elseif strncmp(ln, '#', 1)
      fprintf('%s\n', ln);
      ev{end+1} = ln; %#ok<AGROW>
      set(hTitle, 'String', [TITLE '   ' ln(2:end)]);
    end
  end
  % gambar 20 Hz
  if n > 1 && toc(tWall) - tDraw > 0.05
    tDraw = toc(tWall);
    t = D(1:n,1); tEnd = t(end);
    i0 = find(t >= tEnd - WIN, 1);
    r = i0:n;
    set(hTh, 'XData', t(r), 'YData', D(r,4)); set(hThm, 'XData', t(r), 'YData', D(r,9));
    set(hX, 'XData', t(r), 'YData', D(r,3)*100); set(hXm, 'XData', t(r), 'YData', D(r,8)*100);
    set(hW, 'XData', t(r), 'YData', D(r,6));
    set(hWp, 'XData', t(r), 'YData', D(r,6) + 3*D(r,13)); set(hWn, 'XData', t(r), 'YData', D(r,6) - 3*D(r,13));
    set(hU, 'XData', t(r), 'YData', D(r,7));
    set(ax, 'XLim', [max(tEnd - WIN, t(1)) max(tEnd, t(1) + 0.1)]);
    fastdraw();
  else
    pause(0.01);
  end
end

%% ---------- simpan ----------
if ~isempty(sp), clear sp; end
delete(fig);
D = to_struct(D(1:n,:), ev);
fn = sprintf('ip_live_ekf_%s.mat', datestr(now, 'yyyymmdd_HHMMSS'));
save(fn, 'D');
fprintf('%d sampel disimpan di %s\n', n, fn);
plot_summary(D, TITLE);
end

%% =====================================================================
function fastdraw()
try
  drawnow limitrate;
catch
  drawnow;
end
end

function add_buttons(fig)
names = {'Swing-up', 'Balance', 'Stop', 'Cari tengah', 'Selesai & simpan'};
cmds = 'sbxcq';
try
  for i = 1:numel(names)
    uicontrol(fig, 'Style', 'pushbutton', 'String', names{i}, 'Units', 'normalized', ...
      'Position', [0.01 + (i-1)*0.196, 0.005, 0.19, 0.04], ...
      'Callback', @(h, e) setappdata(fig, 'cmd', cmds(i)));
  end
catch
  fprintf('(tombol tidak tersedia, tutup jendela untuk selesai)\n');
end
end

function S = to_struct(M, ev)
S.t = M(:,1); S.mode = M(:,2); S.x = M(:,3); S.th = M(:,4); S.v = M(:,5); S.w = M(:,6);
S.u = M(:,7); S.xm = M(:,8); S.thm = M(:,9); S.sd = M(:,10:13); S.events = ev;
end

function plot_summary(D, ttl)
if isempty(D.t), fprintf('tidak ada data\n'); return; end
t = D.t - D.t(1);
figure('Name', [ttl ' - ringkasan'], 'Color', 'w', 'NumberTitle', 'off');
subplot(3,2,1); plot(t, D.thm, 'Color', [0.6 0.6 0.6]); hold on; plot(t, D.th, 'b'); grid on;
ylabel('\theta [rad]'); legend('encoder', 'EKF'); title('sudut');
subplot(3,2,3); plot(t, D.x*100, 'b'); grid on; ylabel('x [cm]'); title('posisi cart');
subplot(3,2,5); plot(t, D.u, 'k'); hold on; stairs(t, D.mode*2, 'm'); grid on;
ylabel('u [V] / mode x2'); xlabel('t [s]'); legend('u', 'mode');
subplot(3,2,2); plot(t, D.w, 'r', t, D.w + 3*D.sd(:,4), 'k:', t, D.w - 3*D.sd(:,4), 'k:'); grid on;
ylabel('\omega [rad/s]'); title('kecepatan sudut EKF \pm3\sigma');
subplot(3,2,4); plot(t, D.v, 'b', t, D.v + 3*D.sd(:,3), 'k:', t, D.v - 3*D.sd(:,3), 'k:'); grid on;
ylabel('v [m/s]'); title('kecepatan cart EKF \pm3\sigma');
dth = mod(D.thm - D.th + pi, 2*pi) - pi;
subplot(3,2,6); plot(t, 1000*dth, 'b', t, 1000*(D.xm - D.x), 'r'); grid on;
ylabel('ukur - estimasi'); xlabel('t [s]'); legend('\theta [mrad]', 'x [mm]'); title('residu');
bal = D.mode == 4;
if any(bal)
  fprintf('saat balance (%.1f s): RMS theta = %.4f rad, RMS x = %.2f cm, max|u| = %.1f V\n', ...
    sum(bal)*median(diff(D.t)), sqrt(mean(D.th(bal).^2)), 100*sqrt(mean(D.x(bal).^2)), max(abs(D.u(bal))));
  fprintf('                     sigma EKF rata-rata: v %.4f m/s, omega %.4f rad/s\n', mean(D.sd(bal,3)), mean(D.sd(bal,4)));
end
end
