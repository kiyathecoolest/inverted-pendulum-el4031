function [P, folder] = muat_parameter(sumber)
% MUAT_PARAMETER  Baca parameter.json, atau 'contoh' (angka KARANGAN).
folder = '';
if strcmp(sumber, 'contoh')
    fprintf(2, '*** MODE CONTOH: semua angka KARANGAN. Jangan dipakai untuk alat atau laporan. ***\n');
    P = struct('g', 9.81, 'omega', 6.5, 'b_theta', 0.12, 'fp_theta', 0, 'c_ukur', 4.307, ...
        'motor_duty_plus', [0.40; 0.65; 0.82; 1], 'motor_v_plus', [0; 0.10; 0.22; 0.45], ...
        'motor_tau_plus', [0.03; 0.03; 0.045; 0.06], ...
        'motor_duty_minus', [0.40; 0.65; 0.82; 1], 'motor_v_minus', [0; 0.10; 0.22; 0.45], ...
        'motor_tau_minus', [0.03; 0.03; 0.045; 0.06], ...
        'ub_plus', 0.45, 'ub_minus', 0.45, 'fc_lepas', 3.0, 'fv_lepas', 4.0, ...
        'm_per_count', 4.2e-5, 'rad_per_count', 2*pi/4000, 'x_min', 0.03, 'x_max', 0.21, ...
        'duty_uji_plus', 1, 'duty_uji_minus', 1, 'tstop_ms', 80, ...
        'duty_level', 256, 'pwm_hz', 1000, 'M_cart', 0.30, 'm_batang', 0.15, 'l_pm', 0.15);
else
    P = jsondecode(fileread(sumber));
    folder = fileparts(sumber);
    perlu = {'omega', 'b_theta', 'fp_theta', 'c_ukur', 'motor_duty_plus', 'motor_duty_minus', ...
        'motor_v_plus', 'motor_v_minus', 'motor_tau_plus', 'motor_tau_minus', ...
        'ub_plus', 'ub_minus', 'fc_lepas', 'fv_lepas', ...
        'm_per_count', 'rad_per_count', 'x_min', 'x_max', 'duty_uji_plus', 'duty_uji_minus', 'tstop_ms', ...
        'duty_level', 'pwm_hz', 'M_cart', 'm_batang', 'l_pm'};
    kurang = perlu(~isfield(P, perlu));
    if ~isempty(kurang)
        error(['Parameter belum diukur: %s. Lengkapi dulu datanya; nilai tidak akan diasumsikan.\n' ...
            '(parameter.json sebelum 9 Des 2026 memakai K/uc/tau: jalankan ulang identifikasi.)'], ...
            strjoin(kurang, ', '));
    end
    if P.c_ukur <= 0
        error('c_ukur <= 0: tanda theta terhadap x masih salah. Ulangi menu 1 lab_kalibrasi.');
    end
end
for n = {'plus', 'minus'}
    d = P.(['motor_duty_' n{1}]); v = P.(['motor_v_' n{1}]); t = P.(['motor_tau_' n{1}]);
    if numel(d) < 3 || numel(v) ~= numel(d) || numel(t) ~= numel(d) || any(diff(d) <= 0) || ...
            any(diff(v) <= 0) || v(1) ~= 0 || any(t <= 0)
        error('Peta motor arah %s tidak sah (duty dan V harus naik, V(1) = 0, T > 0).', n{1});
    end
end
% Model dua arah (pendulum.fisik): kopling c = ml/Jp = omega^2/g. c_ukur hanya pemeriksa tanda dan besar.
F = pendulum.fisik(P);
P.c = F.c;
P.mu = F.ml/F.Mp;                       % ml/(M+m): reaksi batang ke cart, untuk swing-up
P.X = (P.x_max - P.x_min)/2;
% Input pengendali um = kecepatan tunak yang diminta (m/s); kompensasi deadzone memakai invers
% peta motor (pendulum.duty_peta). Karena itu penguatan model linear K = 1.
P.K = 1;
P.tau = F.tau_bal;                      % model linear balancing (lihat pendulum.fisik)
P.duty_batas = min(P.duty_uji_plus, P.duty_uji_minus);       % duty tertinggi yang diuji di kedua arah
% Konstanta waktu untuk swing-up: rata-rata T kedua arah pada duty teruji (kecepatan tinggi).
[~, Tp] = pendulum.peta_motor(P, P.duty_batas);
[~, Tm] = pendulum.peta_motor(P, -P.duty_batas);
P.tau_sw = (Tp + Tm)/2;
% Kecepatan perintah terbesar yang masih bisa dicapai di kedua arah pada duty teruji.
P.um_maks = min(pendulum.peta_motor(P, P.duty_batas), -pendulum.peta_motor(P, -P.duty_batas));
if P.um_maks <= 0
    error('Duty teruji (%.3f) belum melewati titik nol peta motor.', P.duty_batas);
end
P.v_maks = P.um_maks;
P.w_halus = 0.02;   % m/s: di bawah ini duty dinaikkan halus dari 0 (pilihan desain, sama di firmware)
end
