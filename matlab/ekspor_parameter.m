function ekspor_parameter(sesi, tujuan)
% EKSPOR_PARAMETER  Tulis hasil ukur dan rancangan ke firmware kendali.
%   ekspor_parameter('../data/2026-12-02_alat1')
%
% Perlu: konfig.json (lab_kalibrasi), hasil/parameter.json (identifikasi), dan
% hasil/rancangan.json (simulasi_swingup). Hasil: ../firmware/kendali/parameter.h
%
% Izin yang ditulis ke firmware:
%   balancing C1/C2 : pulih dari gangguan di simulasi
%   swing-up        : C1 dan C2 berhasil pada model nominal dan SEMUA variasi

if nargin < 2
    tujuan = fullfile(fileparts(mfilename('fullpath')), '..', 'firmware', 'kendali', 'parameter.h');
end
fk = fullfile(sesi, 'konfig.json');
fp = fullfile(sesi, 'hasil', 'parameter.json');
fr = fullfile(sesi, 'hasil', 'rancangan.json');
for f = {fk, fp, fr}
    if ~isfile(f{1}), error('Tidak ditemukan: %s', f{1}); end
end
if dir(fr).datenum < dir(fp).datenum
    error('rancangan.json lebih lama dari parameter.json. Jalankan ulang simulasi_swingup.');
end
konfig = jsondecode(fileread(fk));
[P, D, S, ~, H] = pendulum.muat_rancangan(sesi);

perlu = {'sx', 'st', 'sm', 'lim'};
kurang = perlu(~isfield(konfig, perlu));
if ~isempty(kurang)
    error('konfig.json belum lengkap: %s. Selesaikan menu 1, 2, dan 6 lab_kalibrasi.', strjoin(kurang, ', '));
end
% Pastikan rancangan dibuat dari parameter dan batas rel sesi ini.
A = jsondecode(fileread(fp));
nama = {'omega', 'c_ukur', 'motor_duty_plus', 'motor_duty_minus', 'motor_v_plus', 'motor_v_minus', ...
    'motor_tau_plus', 'motor_tau_minus', 'ub_plus', 'ub_minus', 'x_min', 'x_max', 'tstop_ms', ...
    'm_per_count', 'rad_per_count', 'duty_uji_plus', 'duty_uji_minus', ...
    'duty_level', 'pwm_hz'};
for n = nama
    a = A.(n{1}); b = P.(n{1});
    if numel(a) ~= numel(b) || max(abs(a(:) - b(:))) > 1e-9*max(1, max(abs(a(:))))
        error('%s di rancangan berbeda dari hasil identifikasi. Jalankan ulang simulasi_swingup.', n{1});
    end
end
Xukur = (P.x_max - P.x_min)/2;
if P.X > Xukur + 1e-9
    error('Setengah rel di rancangan (%.1f mm) lebih lebar dari hasil ukur (%.1f mm).', 1e3*P.X, 1e3*Xukur);
end
lim = [P.x_min, P.x_max]/P.m_per_count;
if max(abs(lim(:) - konfig.lim(:))) > 1
    error('Batas rel di konfig.json berbeda dari identifikasi. Jalankan ulang identifikasi dan simulasi.');
end
% Rel yang dipersempit saat simulasi (simulasi_swingup(sumber, X)) juga dipakai firmware.
limFw = konfig.lim(:)';
if P.X < Xukur - 1e-9
    limFw = [ceil((P.x_ref - P.X)/P.m_per_count), floor((P.x_ref + P.X)/P.m_per_count)];
    fprintf('Rel dipersempit: +/-%.1f mm dari tengah (hasil ukur +/-%.1f mm).\n', 1e3*P.X, 1e3*Xukur);
end

bal = [H.C1.gangguan_maks, H.C2.gangguan_maks] > 0;
swing = all(bal) && isfield(H, 'swingup') && isfield(H, 'skor_variasi') && ...
    H.skor_variasi == H.jumlah_variasi && H.C1.swingup_berhasil && H.C2.swingup_berhasil;
if isempty(S)
    S = struct('A', 0, 'kp', 0, 'lead', 0, 'tangkap', 0, 'zona', 0);
end

[~, namaSesi] = fileparts(char(strip(string(sesi), 'right', '/')));
id = [regexprep(namaSesi, '[^A-Za-z0-9_-]', '_'), '_', char(datetime('now', 'Format', 'MMdd-HHmmss'))];

t = {};
t{end+1} = '#pragma once';
t{end+1} = sprintf('// DIBUAT OTOMATIS oleh ekspor_parameter.m pada %s. Jangan diubah dengan tangan.', ...
    char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));
t{end+1} = '#define PARAMETER_TERISI 1';
t{end+1} = '';
t{end+1} = 'namespace par {';
t{end+1} = sprintf('constexpr char ID[] = "%s";', id);
t{end+1} = sprintf('constexpr bool BALANCE_C1 = %s, BALANCE_C2 = %s, SWINGUP = %s;', ...
    logis(bal(1)), logis(bal(2)), logis(swing));
t{end+1} = '// Alat';
t{end+1} = sprintf('constexpr int SIGN_X = %d, SIGN_T = %d, SIGN_M = %d;', konfig.sx, konfig.st, konfig.sm);
t{end+1} = sprintf('constexpr float M_PER_COUNT = %s, RAD_PER_COUNT = %s;', num(P.m_per_count), num(P.rad_per_count));
t{end+1} = sprintf('constexpr long LIM_MIN = %d, LIM_MAX = %d;      // count dari ujung A', limFw(1), limFw(2));
t{end+1} = sprintf('constexpr float X_REF = %s, X_SETENGAH = %s;', num(P.x_ref), num(P.X));
t{end+1} = sprintf('constexpr float DUTY_TERUJI = %s;      // duty tertinggi yang diuji di kedua arah', num(P.duty_batas));
t{end+1} = sprintf('constexpr int DUTY_LEVEL = %d;      // resolusi PWM saat kalibrasi', P.duty_level);
t{end+1} = sprintf('constexpr unsigned PWM_HZ = %d;      // frekuensi PWM saat kalibrasi', P.pwm_hz);
t{end+1} = sprintf('constexpr unsigned TSTOP_MS = %d;', round(P.tstop_ms));
Fz = pendulum.fisik(P);
t{end+1} = sprintf(['// Model dua arah (pendulum.fisik): Mp = %.4f kg, Jp = %.3e kg m^2, ml = %.4f kg m; ' ...
    'linear: tau_bal = %.1f ms, ku = beq = %.3f N s/m.'], Fz.Mp, Fz.Jp, Fz.ml, 1e3*Fz.tau_bal, Fz.ku);
t{end+1} = '// Firmware memakai model ini lewat AD/BD/K/L. Swing-up: C_KOPLING = ml/Jp, MU = ml/Mp (m), B_THETA, TAU_SW.';
t{end+1} = '// Input model = kecepatan tunak yang diminta (m/s); duty dari invers peta motor MOTOR_*.';
t{end+1} = sprintf('constexpr float OMEGA = %s, C_KOPLING = %s, TAU_SW = %s;', ...
    num(P.omega), num(P.c), num(P.tau_sw));
t{end+1} = sprintf('constexpr float MU = %s, B_THETA = %s;', num(P.mu), num(P.b_theta));
t{end+1} = sprintf('constexpr float UB_PLUS = %s, UB_MINUS = %s;', num(P.ub_plus), num(P.ub_minus));
t{end+1} = sprintf('constexpr float UM_MAKS = %s, V_MAKS = %s, W_HALUS = %s;', ...
    num(P.um_maks), num(P.v_maks), num(P.w_halus));
t{end+1} = '// Peta motor: duty -> kecepatan tunak (m/s), per arah (pendulum.peta_motor)';
t{end+1} = sprintf('constexpr int MOTOR_N_PLUS = %d, MOTOR_N_MINUS = %d;', ...
    numel(P.motor_duty_plus), numel(P.motor_duty_minus));
t{end+1} = sprintf('constexpr float MOTOR_D_PLUS[%d] = %s, MOTOR_V_PLUS[%d] = %s;', ...
    numel(P.motor_duty_plus), baris(P.motor_duty_plus), numel(P.motor_v_plus), baris(P.motor_v_plus));
t{end+1} = sprintf('constexpr float MOTOR_D_MINUS[%d] = %s, MOTOR_V_MINUS[%d] = %s;', ...
    numel(P.motor_duty_minus), baris(P.motor_duty_minus), numel(P.motor_v_minus), baris(P.motor_v_minus));
t{end+1} = '// Rancangan';
t{end+1} = sprintf('constexpr float TS = %s, ALPHA = %s;', num(D.Ts), num(D.alpha));
t{end+1} = sprintf('constexpr float K[4] = %s;', baris(D.K));
t{end+1} = sprintf('constexpr float AD[4][4] = %s;', matriks(D.Ad));
t{end+1} = sprintf('constexpr float BD[4] = %s;', baris(D.Bd));
t{end+1} = sprintf('constexpr float L[4][2] = %s;', matriks(D.L));
t{end+1} = sprintf('constexpr float SW_A = %s, SW_KP = %s, SW_LEAD = %s, SW_TANGKAP = %s, SW_ZONA = %s;', ...
    num(S.A), num(S.kp), num(S.lead), num(S.tangkap), num(S.zona));
t{end+1} = '}  // namespace par';

if D.Ts ~= 0.01
    error('Firmware memakai Ts = 10 ms, tetapi rancangan memakai %.4g s.', D.Ts);
end
f = fopen(tujuan, 'w');
if f < 0, error('Tidak bisa menulis %s', tujuan); end
fprintf(f, '%s\n', t{:});
fclose(f);

% Simpan salinan per ID supaya setiap log kendali bisa ditelusuri ke rancangannya.
arsip = fullfile(sesi, 'hasil', 'ekspor', id);
mkdir(arsip);
copyfile(tujuan, fullfile(arsip, 'parameter.h'));
copyfile(fp, arsip);
copyfile(fr, arsip);

fprintf('Tersimpan: %s\nArsip    : %s\nID parameter: %s\n', tujuan, arsip, id);
fprintf('Balancing C1: %s, C2: %s | Swing-up: %s\n', izin(bal(1)), izin(bal(2)), izin(swing));
if ~swing
    fprintf(2, 'Swing-up DIKUNCI: simulasi C1 dan C2 harus berhasil pada model nominal dan semua variasi.\n');
end
fprintf('Upload ulang firmware/kendali, lalu cocokkan ID di lab_kendali.\n');
end

function s = num(v)
% Format float C++ yang selalu sah, misalnya 1.000000000e+00f
if ~isscalar(v) || ~isfinite(v), error('Nilai tidak sah untuk diekspor.'); end
s = sprintf('%.9ef', v);
end

function s = baris(v)
s = ['{', strjoin(arrayfun(@num, v(:)', 'UniformOutput', false), ', '), '}'];
end

function s = matriks(M)
r = arrayfun(@(i) baris(M(i, :)), 1:size(M, 1), 'UniformOutput', false);
s = ['{', strjoin(r, ', '), '}'];
end

function s = logis(b)
if b, s = 'true'; else, s = 'false'; end
end

function s = izin(b)
if b, s = 'diizinkan'; else, s = 'DIKUNCI'; end
end
