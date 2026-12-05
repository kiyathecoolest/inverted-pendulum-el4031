function [P, folder] = muat_parameter(sumber)
% MUAT_PARAMETER  Baca parameter.json, atau 'contoh' (angka KARANGAN).
folder = '';
if strcmp(sumber, 'contoh')
    fprintf(2, '*** MODE CONTOH: semua angka KARANGAN. Jangan dipakai untuk alat atau laporan. ***\n');
    P = struct('g', 9.81, 'omega', 6.5, 'b_theta', 0.12, 'fp_theta', 0, 'c_ukur', 4.307, ...
        'K_plus', 0.70, 'K_minus', 0.70, 'uc_plus', 0.36, 'uc_minus', 0.36, ...
        'tau_plus', 0.05, 'tau_minus', 0.05, 'ub_plus', 0.42, 'ub_minus', 0.42, ...
        'rho_gesekan', 0.6, 'fc_lepas', 3.0, 'fv_lepas', 4.0, ...
        'm_per_count', 4.2e-5, 'rad_per_count', 2*pi/4000, 'x_min', 0.03, 'x_max', 0.21, ...
        'duty_uji_plus', 1, 'duty_uji_minus', 1, 'tstop_ms', 80, ...
        'duty_level', 256, 'pwm_hz', 1000, 'M_cart', 0.30, 'm_batang', 0.15, 'l_pm', 0.15);
else
    P = jsondecode(fileread(sumber));
    folder = fileparts(sumber);
    perlu = {'omega', 'b_theta', 'fp_theta', 'c_ukur', 'K_plus', 'K_minus', 'uc_plus', 'uc_minus', ...
        'tau_plus', 'tau_minus', 'ub_plus', 'ub_minus', 'rho_gesekan', 'fc_lepas', 'fv_lepas', ...
        'm_per_count', 'rad_per_count', 'x_min', 'x_max', 'duty_uji_plus', 'duty_uji_minus', 'tstop_ms', ...
        'duty_level', 'pwm_hz', 'M_cart', 'm_batang', 'l_pm'};
    kurang = perlu(~isfield(P, perlu));
    if ~isempty(kurang)
        error('Parameter belum diukur: %s. Lengkapi dulu datanya; nilai tidak akan diasumsikan.', ...
            strjoin(kurang, ', '));
    end
    if P.c_ukur <= 0
        error('c_ukur <= 0: tanda theta terhadap x masih salah. Ulangi menu 1 lab_kalibrasi.');
    end
end
% Model dua arah (pendulum.fisik): kopling c = ml/Jp = omega^2/g. c_ukur hanya pemeriksa tanda dan besar.
F = pendulum.fisik(P);
P.c = F.c;
P.mu = F.ml/F.Mp;                       % ml/(M+m): reaksi batang ke cart, untuk swing-up
P.X = (P.x_max - P.x_min)/2;
% Rata-rata dua arah untuk desain; simulasi tetap memakai nilai tiap arah.
P.K = (P.K_plus + P.K_minus)/2;
P.tau = (P.tau_plus + P.tau_minus)/2;
P.uc = (P.uc_plus + P.uc_minus)/2;
P.duty_batas = min(P.duty_uji_plus, P.duty_uji_minus);       % duty tertinggi yang diuji di kedua arah
P.um_maks = P.duty_batas - max(P.uc_plus, P.uc_minus);       % sisa input setelah kompensasi uc
if P.um_maks <= 0
    error('Duty teruji (%.3f) belum melewati uc. Lakukan uji step dengan duty lebih tinggi.', P.duty_batas);
end
P.v_maks = P.K*P.um_maks;
end
