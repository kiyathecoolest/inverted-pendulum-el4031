function ip_master(src)
% IP_MASTER  (MATLAB 1) Pipeline utama inverted pendulum
%
%   Langkah:
%     1. ambil hasil identifikasi dari ESP32 (Arduino 1: ip_1_identify)  -> ip_params.mat
%     2. desain + simulasi LQI           (MATLAB 2: ip_sim_lqi)
%     3. desain + simulasi EKF + LQI     (MATLAB 3: ip_sim_ekf_lqi)
%     4. tulis library PendulumParams.h untuk Arduino 2 & 3
%     5. spesifikasi desain (settling time, overshoot, error tunak, margin, swing-up)
%        -> dicetak, disimpan di ip_design.mat (SPEC) dan ip_spec.csv
%     6. parameter yang bisa diambil dari rig (hasil identifikasi + Table 1 yang terisi dari rig)
%        -> dicetak, disimpan di ip_design.mat (TABLE1) dan ip_table1.csv
%        (M, m, b, I, Im, Bm, Km, Kb, Rm, r tidak bisa diukur rig -> isi manual / ip_phys)
%   Setelah itu: upload Arduino 2 lalu jalankan ip_live_lqi (MATLAB 4),
%                upload Arduino 3 lalu jalankan ip_live_ekf (MATLAB 5).
%
%   Ubah bagian SETTING di bawah sesuai komputer Anda.
%   ip_master('mat')  = pakai ip_params.mat yang ada (tanpa identifikasi ulang)

%% ===================== SETTING =====================
cfg.source  = 'serial';               % 'serial' = langsung dari ESP32 (Arduino 1 sudah di-upload)
                                      % 'file'   = baca log teks hasil sebelumnya (cfg.logFile)
                                      % 'mat'    = pakai ip_params.mat yang sudah ada
cfg.port    = 'COM8';                 % cek di Device Manager / Arduino IDE (Linux: '/dev/ttyUSB0')
cfg.baud    = 115200;
cfg.logFile = 'ip_identify_log.txt';  % log mentah identifikasi disimpan di sini
cfg.libDir  = default_lib_dir();      % folder library Arduino tujuan
cfg.doPlot  = true;
cfg.tuneEkf = false;                  % true = MATLAB 3 mencari Q EKF terbaik (lebih lama)
if nargin >= 1, cfg.source = src; end   % contoh: ip_master('mat')

% bobot LQI [x th v w integral] dan R
cfg.Q = [800 60 20 1 100];             % bobot [x th v w z] (rig gesek besar: x & v lebih berat, integral lebih ringan)
cfg.R = 0.3;                          % makin besar -> gain lebih lembut
cfg.Umax = 12;                        % tegangan maksimum ke motor [V]
cfg.Ilim = 0.25;                      % batas integrator posisi

% target spesifikasi desain (dipakai langkah 5)
cfg.spec.tsTh    = 2.0;    % settling time sudut 2 % (linear) [s]
cfg.spec.osTh    = 50;     % overshoot sudut ke sisi lain [% dari sudut awal]
cfg.spec.xPeak   = 8;      % simpangan cart saat koreksi 0.1 rad [cm]
cfg.spec.tsX     = 3.0;    % settling time cart +-0.5 cm (linear) [s]
cfg.spec.osStep  = 10;     % overshoot step posisi 5 cm [%]
cfg.spec.tsStep  = NaN;    % settling time step posisi 2 % [s]; NaN = hanya info (rig selalu x_ref = 0)
cfg.spec.gmLow   = -6;     % margin gain bawah [dB] (harus <= ini)
cfg.spec.pm      = 45;     % phase margin [deg]
cfg.spec.dm      = 10;     % delay margin [ms]
cfg.spec.thBand  = 0.05;   % pita sudut tunak +-[rad] (gesek -> osilasi kecil, tidak pernah 0)
cfg.spec.xBand   = 6;      % pita posisi cart tunak +-[cm]
cfg.spec.tEnter  = 1.0;    % waktu masuk pita sudut dari 0.1 rad [s]
cfg.spec.tRecov  = 1.0;    % waktu kembali ke pita sudut setelah toelan [s]
cfg.spec.tSwing  = 15;     % swing-up sampai tertangkap [s]
cfg.spec.tSat    = 0.5;    % lama total tegangan jenuh saat balance [s]
cfg.spec.estW    = 0.3;    % RMS error estimasi omega saat swing-up [rad/s]


%% ===================== 1. IDENTIFIKASI =====================
fprintf('\n========== 1. IDENTIFIKASI PARAMETER ==========\n');
switch cfg.source
  case 'serial'
    lines = read_from_esp32(cfg);
    P = parse_identification(lines);
  case 'file'
    lines = read_text_lines(cfg.logFile);
    P = parse_identification(lines);
  case 'mat'
    s = load('ip_params.mat'); P = s.P;
  otherwise
    error('cfg.source harus serial / file / mat');
end
P.Umax = cfg.Umax; P.Ilim = cfg.Ilim;
save('ip_params.mat', 'P');
print_params(P);
if cfg.doPlot && isfield(P, 'raw'), plot_identification(P); end

%% ===================== 2. LQI =====================
fprintf('\n========== 2. DESAIN + SIMULASI LQI ==========\n');
optL.Q = cfg.Q; optL.R = cfg.R; optL.doPlot = cfg.doPlot;
RL = ip_sim_lqi(P, optL);

%% ===================== 3. EKF + LQI =====================
fprintf('\n========== 3. SIMULASI EKF + LQI ==========\n');
optE.Q = cfg.Q; optE.R = cfg.R; optE.doPlot = cfg.doPlot; optE.tune = cfg.tuneEkf;
RE = ip_sim_ekf_lqi(P, RL.K, optE);

%% ===================== 4. LIBRARY ARDUINO =====================
fprintf('\n========== 4. TULIS LIBRARY PendulumParams ==========\n');
txt = header_text(P, RL, RE);
write_header(txt, fullfile(pwd, 'PendulumParams'));
try
  write_header(txt, cfg.libDir);
catch err
  fprintf('!! gagal menulis ke %s (%s)\n   salin folder ./PendulumParams ke Documents/Arduino/libraries secara manual\n', ...
    cfg.libDir, err.message);
end

%% ===================== 5. SPESIFIKASI =====================
fprintf('\n========== 5. SPESIFIKASI DESAIN ==========\n');
SPEC = make_spec(P, RL, RE, cfg);

%% ===================== 6. PARAMETER DARI RIG =====================
fprintf('\n========== 6. PARAMETER YANG DIAMBIL DARI RIG ==========\n');
TABLE1 = rig_table(P);
save('ip_design.mat', 'P', 'RL', 'RE', 'cfg', 'SPEC', 'TABLE1');

fprintf('\n========== SELESAI ==========\n');
fprintf('Berikutnya:\n');
fprintf('  5. Arduino IDE: upload ip_2_lqi      (LQI)      -> MATLAB: ip_live_lqi(''%s'')\n', cfg.port);
fprintf('  7. Arduino IDE: upload ip_3_ekf_lqi  (EKF+LQI)  -> MATLAB: ip_live_ekf(''%s'')\n', cfg.port);
fprintf('  (tutup Serial Monitor Arduino IDE sebelum menjalankan skrip MATLAB)\n');
end

%% =====================================================================
function T = rig_table(P)
% hanya nilai yang memang didapat dari rig (identifikasi, kode, konstanta)
Leq = P.g/P.w0sq;
id = {
 'Panjang lintasan cart',            'L_rel', P.travel*100,            'cm',       'diukur (penggaris, dipakai ip_1)';
 'Count encoder cart sepanjang rel', 'N',     P.span,                  'count',    'identifikasi [2]';
 'Resolusi encoder cart',            'q',     P.qCart*1e6,             'um/count', 'identifikasi [2]';
 'Resolusi encoder batang',          '-',     2*pi/P.poleCpr*1000,     'mrad',     'spesifikasi encoder';
 'Tegangan mulai bergerak (kanan)',  'V_S+',  P.vsPos,                 'V',        'identifikasi [3]';
 'Tegangan mulai bergerak (kiri)',   'V_S-',  P.vsNeg,                 'V',        'identifikasi [3]';
 'Konstanta motor + cart',           'C',     P.C,                     '1/s',      'identifikasi [4]';
 'Konstanta waktu motor + cart',     'tau',   1000/P.C,                'ms',       'identifikasi [4]';
 'Gain motor',                       'B',     P.B,                     'm/s^2/V',  'identifikasi [4]';
 'Gesek Coulomb (dalam volt)',       'V_F',   P.VF,                    'V',        'identifikasi [4]';
 'Kecepatan tunak per volt',         'B/C',   P.B/P.C,                 '(m/s)/V',  'identifikasi [4]';
 'Periode ayunan kecil batang',      'T0',    P.T0,                    's',        'identifikasi [5]';
 'Frekuensi alami kuadrat',          'w0^2',  P.w0sq,                  '1/s^2',    'identifikasi [5]';
 'Panjang pendulum ekuivalen',       'L_eq',  Leq,                     'm',        'identifikasi [5] (g/w0^2)';
 'Rasio redaman batang',             'zeta',  P.zeta,                  '-',        'identifikasi [5]';
 'Redaman batang',                   'd',     P.dpend,                 '1/s',      'identifikasi [5]';
};
t1 = {
 'Pendulum length from pivot to center of mass', 'l',  0.75*Leq, 'm',     'identifikasi [5]: 0,75 L_eq (batang seragam)';
 'Acceleration due to gravity',                  'g',  P.g,      'm/s^2', 'konstanta';
 'Sampling period',                              'Ts', P.Ts,     's',     'kode (loop 200 Hz)';
};
fprintf('-- hasil identifikasi rig --\n');
fprintf('%-36s %-6s %12s  %-9s %s\n', 'besaran', 'simbol', 'nilai', 'satuan', 'sumber');
for i = 1:size(id,1), fprintf('%-36s %-6s %12.4g  %-9s %s\n', id{i,:}); end
fprintf('-- Table 1: baris yang bisa diisi dari rig --\n');
for i = 1:size(t1,1), fprintf('%-46s %-3s %10.4g  %-6s %s\n', t1{i,:}); end
fprintf('M, m, b, I, Im, Bm, Km, Kb, Rm, r tidak bisa diukur rig: timbang / ukur / datasheet, lalu hitung (ip_phys)\n');
T.ident = id; T.table1 = t1;
try
  fid = fopen('ip_table1.csv', 'w');
  fprintf(fid, 'bagian,besaran,simbol,nilai,satuan,sumber\n');
  for i = 1:size(id,1), fprintf(fid, 'identifikasi,%s,%s,%.4g,%s,%s\n', id{i,1}, id{i,2}, id{i,3}, id{i,4}, strrep(id{i,5}, ',', ';')); end
  for i = 1:size(t1,1), fprintf(fid, 'Table 1,%s,%s,%.4g,%s,%s\n', t1{i,1}, t1{i,2}, t1{i,3}, t1{i,4}, strrep(t1{i,5}, ',', ';')); end
  fclose(fid);
  fprintf('disimpan di ip_table1.csv\n');
catch
end
end

function SPEC = make_spec(P, RL, RE, cfg)
% spesifikasi linear (ip_spec) + kinerja di simulasi nonlinear (gesek, saturasi, encoder)
t = cfg.spec;
L = ip_spec(P, cfg.Q, cfg.R, true);
NL = nl_metrics(RL, P, t, 'lqi');
NE = nl_metrics(RE, P, t, 'ekf');
rows = {};
add = @(name, unit, target, okfun, vL, vE) {name, unit, target, vL, vE, okfun(vL) && (isnan(vE) || okfun(vE))};
le = @(lim) @(v) v <= lim; ge = @(lim) @(v) v >= lim;
rows(end+1,:) = add('pole loop tertutup |z| maks', '-', '< 1', le(0.99999), L.clAbsMax, NaN);
rows(end+1,:) = add('settling time sudut 2% (linear)', 's', sprintf('<= %.1f', t.tsTh), le(t.tsTh), L.reg.th_settle, NaN);
rows(end+1,:) = add('overshoot sudut ke sisi lain (linear)', '%', sprintf('<= %g', t.osTh), le(t.osTh), L.reg.th_under, NaN);
rows(end+1,:) = add('simpangan cart maks koreksi 0.1 rad (linear)', 'cm', sprintf('<= %g', t.xPeak), le(t.xPeak), L.reg.x_peak_cm, NaN);
rows(end+1,:) = add('settling time cart +-0.5 cm (linear)', 's', sprintf('<= %.1f', t.tsX), le(t.tsX), L.reg.x_settle, NaN);
rows(end+1,:) = add('overshoot step posisi 5 cm (linear)', '%', sprintf('<= %g', t.osStep), le(t.osStep), L.step.overshoot, NaN);
if isnan(t.tsStep)
  rows(end+1,:) = add('settling time step posisi 2% (linear, info)', 's', '-', @(v) true, nan2inf(L.step.settle), NaN);
else
  rows(end+1,:) = add('settling time step posisi 2% (linear)', 's', sprintf('<= %.1f', t.tsStep), le(t.tsStep), nan2inf(L.step.settle), NaN);
end
rows(end+1,:) = add('margin gain bawah', 'dB', sprintf('<= %g', t.gmLow), le(t.gmLow), L.GMlow_dB, NaN);
rows(end+1,:) = add('phase margin', 'deg', sprintf('>= %g', t.pm), ge(t.pm), L.PM_deg, NaN);
rows(end+1,:) = add('delay margin', 'ms', sprintf('>= %g', t.dm), ge(t.dm), L.DM_ms, NaN);
rows(end+1,:) = add('balance 15 s tanpa jatuh (nonlinear)', '1=ya', '= 1', ge(1), NL.noFall, NE.noFall);
rows(end+1,:) = add('waktu masuk pita sudut dari 0.1 rad', 's', sprintf('<= %.1f', t.tEnter), le(t.tEnter), NL.tEnter, NE.tEnter);
rows(end+1,:) = add('error tunak sudut: puncak osilasi', 'rad', sprintf('<= %.2f', t.thBand), le(t.thBand), NL.thPk, NE.thPk);
rows(end+1,:) = add('error tunak sudut: RMS', 'rad', '-', @(v) true, NL.thRms, NE.thRms);
rows(end+1,:) = add('error tunak cart: puncak osilasi', 'cm', sprintf('<= %g', t.xBand), le(t.xBand), NL.xPk, NE.xPk);
rows(end+1,:) = add('error tunak cart: RMS', 'cm', '-', @(v) true, NL.xRms, NE.xRms);
rows(end+1,:) = add('error tunak cart: rata-rata (offset)', 'cm', '-', @(v) true, NL.xMean, NE.xMean);
rows(end+1,:) = add('puncak sudut setelah toelan', 'rad', '<= 0.1', le(0.1), NL.pokePk, NE.pokePk);
rows(end+1,:) = add('kembali ke pita sudut setelah toelan', 's', sprintf('<= %.1f', t.tRecov), le(t.tRecov), NL.tRecov, NE.tRecov);
rows(end+1,:) = add('lama tegangan jenuh saat balance', 's', sprintf('<= %.1f', t.tSat), le(t.tSat), NL.tSat, NE.tSat);
rows(end+1,:) = add('swing-up sampai tertangkap', 's', sprintf('<= %g', t.tSwing), le(t.tSwing), NL.tCatch, NE.tCatch);
rows(end+1,:) = add('RMS error estimasi omega (swing-up)', 'rad/s', sprintf('<= %.2f', t.estW), le(t.estW), NL.estW, NE.estW);

fprintf('%-46s %-6s %-9s %10s %10s  %s\n', 'spesifikasi', 'satuan', 'target', 'LQI', 'EKF+LQI', 'status');
for i = 1:size(rows,1)
  fprintf('%-46s %-6s %-9s %10s %10s  %s\n', rows{i,1}, rows{i,2}, rows{i,3}, num(rows{i,4}), num(rows{i,5}), okstr(rows{i,6}));
end
fprintf('catatan: rig bergesek tidak pernah diam sempurna; error tunak ditulis sebagai puncak & RMS osilasi (2-5 s)\n');
SPEC.linear = L; SPEC.lqi = NL; SPEC.ekf = NE; SPEC.rows = rows; SPEC.target = t;
try
  fid = fopen('ip_spec.csv', 'w');
  fprintf(fid, 'spesifikasi,satuan,target,LQI,EKF+LQI,status\n');
  for i = 1:size(rows,1)
    fprintf(fid, '%s,%s,%s,%s,%s,%s\n', rows{i,1}, rows{i,2}, rows{i,3}, num(rows{i,4}), num(rows{i,5}), okstr(rows{i,6}));
  end
  fclose(fid);
  fprintf('tabel spesifikasi disimpan di ip_spec.csv\n');
catch
end
end

function M = nl_metrics(R, P, t, kind)
% kinerja dari log simulasi nonlinear: balance dari 0.10 rad + toelan di 5 s dan 10 s, lalu swing-up
L = R.logTop; dt = L.t(2) - L.t(1); th = L.X(:,2); x = L.X(:,1)*100;
M.noFall = double(all(L.mode == 4));
M.tEnter = enter_time(L.t, th, t.thBand, 0, 5);
w = L.t >= 2 & L.t < 5;                       % jendela tunak sebelum toelan pertama
M.thPk = max(abs(th(w))); M.thRms = sqrt(mean(th(w).^2));
M.xPk = max(abs(x(w))); M.xRms = sqrt(mean(x(w).^2)); M.xMean = mean(x(w));
pk = []; rc = [];
for tp = [5 10]
  pk(end+1) = max(abs(th(L.t >= tp & L.t < tp + 5))); %#ok<AGROW>
  rc(end+1) = enter_time(L.t, th, t.thBand, tp, min(tp + 5, L.t(end))); %#ok<AGROW>
end
M.pokePk = max(pk); M.tRecov = max(rc);
M.tSat = sum(abs(L.u) >= 0.99*P.Umax & L.mode == 4)*dt;
S = R.logSwing; ic = find(S.mode == 4, 1);
if isempty(ic), M.tCatch = Inf; else, M.tCatch = S.t(ic); end
if strcmp(kind, 'ekf') && isfield(R, 'rms'), M.estW = R.rms.ekf(2);
else, M.estW = sqrt(mean((S.E(:,4) - S.X(:,4)).^2)); end
end

function te = enter_time(t, y, band, t0, t1)
% waktu sejak t0 sampai |y| masuk pita dan TETAP di dalamnya sampai t1 (Inf kalau tidak pernah)
m = t >= t0 & t < t1; tt = t(m); yy = abs(y(m));
i = find(yy > band, 1, 'last');
if isempty(i), te = 0; elseif i == numel(tt), te = Inf; else, te = tt(i+1) - t0; end
end

function v = nan2inf(v)
if isnan(v), v = Inf; end
end

function s = num(v)
if isnan(v), s = '-'; elseif isinf(v), s = 'tidak'; else, s = sprintf('%.3g', v); end
end

function s = okstr(ok)
if ok, s = 'LULUS'; else, s = 'GAGAL'; end
end

%% =====================================================================
function d = default_lib_dir()
if ispc
  home = getenv('USERPROFILE'); d = fullfile(home, 'Documents', 'Arduino', 'libraries', 'PendulumParams');
elseif ismac
  home = getenv('HOME'); d = fullfile(home, 'Documents', 'Arduino', 'libraries', 'PendulumParams');
else
  home = getenv('HOME'); d = fullfile(home, 'Arduino', 'libraries', 'PendulumParams');
end
end

function lines = read_from_esp32(cfg)
fprintf('membuka %s ... (tutup Serial Monitor Arduino IDE dulu)\n', cfg.port);
sp = serialport(cfg.port, cfg.baud);
configureTerminator(sp, 'LF');
sp.Timeout = 120;
pause(2.5);                          % ESP32 bisa reset saat port dibuka
flush(sp);
write(sp, 'r', 'char');
fprintf('identifikasi berjalan (sekitar 1-2 menit), batang harus menggantung diam...\n');
fid = fopen(cfg.logFile, 'w');
lines = {};
t0 = tic;
while toc(t0) < 600
  ln = readline(sp);
  if isempty(ln) || (isstring(ln) && ismissing(ln))
    error('tidak ada data dari ESP32 selama %d s. Cek port / apakah Arduino 1 sudah di-upload', sp.Timeout);
  end
  ln = strtrim(char(ln));
  fprintf(fid, '%s\n', ln);
  lines{end+1} = ln; %#ok<AGROW>
  if strncmp(ln, '#', 1), fprintf('%s\n', ln); end
  if strcmp(ln, 'P,DONE,1') || strncmp(ln, 'P,FAIL', 6), break; end
end
fclose(fid);
clear sp
fprintf('log disimpan di %s\n', cfg.logFile);
end

function lines = read_text_lines(fn)
txt = fileread(fn);
lines = strsplit(txt, {sprintf('\r\n'), sprintf('\n')});
end

function P = parse_identification(lines)
P = struct(); S = []; W = []; vss = []; failMsg = '';
for i = 1:numel(lines)
  ln = strtrim(lines{i});
  if isempty(ln), continue; end
  if ~isempty(strfind(ln, '!!')), failMsg = ln; end
  f = strsplit(ln, ',');
  switch f{1}
    case 'P'
      if numel(f) < 3, continue; end
      if strncmp(f{2}, 'VSS_', 4)
        vss(end+1,:) = [str2double(f{3}) str2double(f{4})]; %#ok<AGROW>
      else
        P.(f{2}) = str2double(f{3});
      end
    case 'S'
      S(end+1,:) = str2double(f(2:5)); %#ok<AGROW>
    case 'W'
      W(end+1,:) = str2double(f(2:3)); %#ok<AGROW>
  end
end
if isfield(P, 'FAIL'), error('identifikasi GAGAL di ESP32:\n%s\n(log lengkap: ip_identify_log.txt)', failMsg); end
if ~isfield(P, 'DONE'), error('data identifikasi tidak lengkap (tidak ada P,DONE)'); end
Q.dirCart = P.DIR_CART; Q.dirPole = P.DIR_POLE; Q.dirMotor = P.DIR_MOTOR;
Q.travel = P.TRAVEL; Q.span = P.SPAN_COUNTS; Q.qCart = P.Q_CART; Q.poleCpr = P.POLE_CPR;
Q.vsupply = P.VSUPPLY; Q.vsPos = P.VS_POS; Q.vsNeg = P.VS_NEG;
Q.C = P.C; Q.B = P.B; Q.VF = P.VF;
Q.T0 = P.T0; Q.w0sq = P.W0SQ; Q.zeta = P.ZETA; Q.dpend = P.DPEND;
Q.Ts = 0.005; Q.g = 9.81; Q.Umax = 10; Q.Ilim = 0.25;
Q.raw.step = S;       % [run V t_ms v]
Q.raw.swing = W;      % [t_ms phi]
Q.raw.vss = vss;      % [V v_tunak]
P = Q;
end

function print_params(P)
fprintf('arah        : DIR_CART=%d DIR_POLE=%d DIR_MOTOR=%d\n', P.dirCart, P.dirPole, P.dirMotor);
fprintf('rel         : %.1f cm = %d count -> %.3f um/count\n', P.travel*100, P.span, P.qCart*1e6);
fprintf('mulai gerak : kanan %.2f V (PWM %.1f%%), kiri %.2f V (PWM %.1f%%)\n', ...
  P.vsPos, 100*P.vsPos/P.vsupply, P.vsNeg, 100*P.vsNeg/P.vsupply);
fprintf('motor       : C = %.2f 1/s (tau %.0f ms), B = %.3f m/s^2/V, VF = %.2f V\n', P.C, 1000/P.C, P.B, P.VF);
fprintf('              kecepatan tunak %.4f (m/s)/V\n', P.B/P.C);
fprintf('batang      : T0 = %.3f s, w0^2 = %.2f, L_ekuivalen = %.3f m, zeta = %.4f\n', ...
  P.T0, P.w0sq, P.g/P.w0sq, P.zeta);
end

function plot_identification(P)
figure('Name', 'MATLAB 1 - identifikasi', 'Color', 'w');
% respon step: data vs model
subplot(2,2,[1 2]); hold on; grid on;
st = P.raw.step; runs = unique(st(:,1))';
hs = 0.01; phi = exp(-P.C*hs); gam = P.B*(1 - phi)/P.C;
for r = runs
  d = st(st(:,1) == r, :);
  V = d(1,2); vm = zeros(size(d,1),1); vprev = 0;
  for k = 1:size(d,1)
    if k == 1, vm(k) = d(1,4); else, vm(k) = phi*vprev + gam*(V - P.VF*sign(V)); end
    vprev = vm(k);
  end
  plot(d(:,3)/1000, d(:,4), '.', d(:,3)/1000, vm, '-');
end
xlabel('t [s]'); ylabel('v [m/s]'); title('respon step motor: titik = ukur, garis = model');
% kecepatan tunak vs tegangan
subplot(2,2,3); grid on; hold on;
V = linspace(-10, 10, 200);
vmod = (P.B/P.C)*(V - P.VF*sign(V)); vmod(abs(V) < P.VF) = 0;
plot(P.raw.vss(:,1), P.raw.vss(:,2), 'o', V, vmod, '-');
xlabel('u [V]'); ylabel('v tunak [m/s]'); title('kecepatan tunak vs tegangan');
legend('ukur', 'model', 'Location', 'northwest');
% ayunan bebas
subplot(2,2,4); grid on; hold on;
w = P.raw.swing;
if ~isempty(w)
  t = w(:,1)/1000; ph = w(:,2) - mean(w(:,2));
  A0 = max(abs(ph(1:min(end,200))));
  env = A0*exp(-P.zeta*sqrt(P.w0sq)*(t - t(1)));
  plot(t, ph, '-', t, env, 'r--', t, -env, 'r--');
end
xlabel('t [s]'); ylabel('\phi [rad]'); title(sprintf('ayunan bebas: T0 = %.3f s, zeta = %.4f', P.T0, P.zeta));
end

function txt = header_text(P, RL, RE)
K = RL.K;
L = {};
L{end+1} = '// PendulumParams.h - dibuat otomatis oleh ip_master.m (MATLAB). Jangan diedit manual,';
L{end+1} = '// jalankan ulang ip_master untuk memperbarui.';
L{end+1} = sprintf('// dibuat: %s', datestr(now, 'yyyy-mm-dd HH:MM:SS'));
L{end+1} = '#pragma once';
L{end+1} = sprintf('#define IP_BUILD "%s"   // waktu header dibuat (dicetak sketch saat menyala)', datestr(now, 'yyyy-mm-dd HH:MM:SS'));
L{end+1} = '';
L{end+1} = '// ---- arah ----';
L{end+1} = sprintf('#define IP_DIR_CART  %d', P.dirCart);
L{end+1} = sprintf('#define IP_DIR_POLE  %d', P.dirPole);
L{end+1} = sprintf('#define IP_DIR_MOTOR %d', P.dirMotor);
L{end+1} = '';
L{end+1} = '// ---- rel & encoder ----';
L{end+1} = sprintf('#define IP_TRAVEL      %.5ff', P.travel);
L{end+1} = sprintf('#define IP_SPAN_COUNTS %dL', round(P.span));
L{end+1} = sprintf('#define IP_Q_CART      %.6ef', P.qCart);
L{end+1} = sprintf('#define IP_POLE_CPR    %.1ff', P.poleCpr);
L{end+1} = '';
L{end+1} = '// ---- motor + cart: dv/dt = -C v + B (u - VF sgn v) ----';
L{end+1} = sprintf('#define IP_VSUPPLY %.2ff', P.vsupply);
L{end+1} = sprintf('#define IP_C       %.4ff', P.C);
L{end+1} = sprintf('#define IP_B       %.4ff', P.B);
L{end+1} = sprintf('#define IP_VF      %.4ff', P.VF);
L{end+1} = sprintf('#define IP_VS      %.4ff', 0.5*(P.vsPos + P.vsNeg));
L{end+1} = '';
L{end+1} = '// ---- batang: th'''' = W0SQ sin(th) - (W0SQ/g) a cos(th) - DPEND th'' ----';
L{end+1} = sprintf('#define IP_T0    %.4ff', P.T0);
L{end+1} = sprintf('#define IP_W0SQ  %.4ff', P.w0sq);
L{end+1} = sprintf('#define IP_DPEND %.5ff', P.dpend);
L{end+1} = '';
L{end+1} = '// ---- kontrol ----';
L{end+1} = sprintf('#define IP_TS    %.4ff', P.Ts);
L{end+1} = sprintf('#define IP_UMAX  %.1ff', P.Umax);
L{end+1} = sprintf('#define IP_I_LIM %.3ff', P.Ilim);
L{end+1} = sprintf('// LQI: Q = diag([%s]), R = %g', num2str(RL.Q), RL.R);
L{end+1} = '// u = -(K0 x + K1 th + K2 v + K3 w + K4 z),  z[k+1] = z[k] + Ts (0 - x)';
L{end+1} = sprintf('static const float IP_K[5] = {%.4ff, %.4ff, %.4ff, %.4ff, %.4ff};', K);
L{end+1} = '';
L{end+1} = '// ---- estimator ----';
L{end+1} = sprintf('#define IP_AB_CART    %.3ff   // alpha-beta (Arduino 2)', RL.ab(1));
L{end+1} = sprintf('#define IP_AB_POLE    %.3ff', RL.ab(2));
L{end+1} = sprintf('#define IP_EKF_SA     %.3ff   // EKF (Arduino 3)', RE.sa);
L{end+1} = sprintf('#define IP_EKF_SW     %.3ff', RE.sw);
L{end+1} = sprintf('#define IP_EKF_RSCALE %.3ff', RE.rscale);
txt = strjoin(L, sprintf('\n'));
txt = [txt sprintf('\n')];
end

function write_header(txt, folder)
if ~exist(folder, 'dir'), mkdir(folder); end
fn = fullfile(folder, 'PendulumParams.h');
fid = fopen(fn, 'w');
if fid < 0, error('tidak bisa menulis %s', fn); end
fprintf(fid, '%s', txt);
fclose(fid);
fprintf('ditulis: %s\n', fn);
end
