%% ========================================================================
%  FILE: model_inverted_pendulum.m
%  DESKRIPSI:
%  Skrip Identifikasi Sistem (Tahap 1) & Pemodelan Matematis (Tahap 2)
%  untuk Linear Cart-Pole Inverted Pendulum (Motor DC + Timing Belt + ESP32).
%
%  LEGENDA STATUS PARAMETER:
%  - [TERUKUR] : Nilai valid hasil pengukuran langsung di lab / kode ESP32
%  - [ASUMSI]  : Nilai estimasi sementara -> GANTI dengan output kalibrasi.ino
%  - [TURUNAN] : Otomatis dihitung dari persamaan fisika & geometri
% =========================================================================

clear; clc; close all;

%% 1. PARAMETER FISIK & MEKANIK
L = 0.32;           % [TERUKUR] Panjang total batang pendulum dari poros ke ujung atas [m]
M = 0.32;           % [TERUKUR] Massa kereta (cart) + massa efektif sabuk timing [kg]
m = 0.175;          % [TERUKUR] Massa batang pendulum [kg]
g = 9.81;           % [TERUKUR] Percepatan gravitasi bumi [m/s^2]

%% 2. PARAMETER BATAS LINTASAN & TARGET OPERASI
x_safe_min     = 0.004;                       % [TERUKUR] Batas posisi aman minimum pada rel (0.4 cm) [m]
x_safe_max     = 0.120;                       % [TERUKUR] Batas posisi aman maksimum pada rel (12.0 cm) [m]
x_trk          = x_safe_max - x_safe_min;     % [TURUNAN] Panjang lintasan kerja aman total (0.116 m) [m]
x_ref          = (x_safe_min + x_safe_max)/2; % [TURUNAN] Titik tengah referensi posisi cart (0.062 m) [m]
x_max          = x_trk / 2;                   % [TURUNAN] Batas simpangan maksimum dari titik tengah (±0.058 m) [m]

theta_ref      = pi;                          % [TERUKUR] Sudut target pendulum tegak di atas (180 deg) [rad]
theta_safe_min = deg2rad(145);                % [ASUMSI]  Batas sudut aman minimum sebelum failsafe memutus motor [rad]
theta_safe_max = deg2rad(215);                % [ASUMSI]  Batas sudut aman maksimum sebelum failsafe memutus motor [rad]

%% 3. PARAMETER AKTUATOR MOTOR DC, TIMING BELT & ESP32
PWM_max  = 255;     % [TERUKUR] Resolusi nilai PWM maksimum ESP32 (8-bit: 0 s.d. 255) [-]

% ---> PARAMETER DI BAWAH INI MASIH ASUMSI (UPDATE DARI kalibrasi_pendulum.ino) <---
v_max    = 0.48;    % [ASUMSI]  Kecepatan tunak cart pada PWM 255 (estimasi dari log 100ms -> update via Mode 3) [m/s]
tau      = 0.07;    % [ASUMSI]  Konstanta waktu transien motor mencapai 63.2% v_max (update via Mode 3) [s]
PWM_dz   = 0;       % [ASUMSI]  Nilai PWM deadzone minimum gesekan awal (BELUM DIUKUR -> update via Mode 2) [-]
Ts       = 0.01;    % [ASUMSI]  Periode pencuplikan loop kendali ESP32 yang direncanakan (10 ms / 100 Hz) [s]
% -----------------------------------------------------------------------------------

fs       = 1 / Ts;  % [TURUNAN] Frekuensi pencuplikan sistem kendali [Hz]

%% 4. PARAMETER SENSOR ROTARY ENCODER (VALID DARI KODE ESP32)
COUNT_PER_REV_A = 1000.0;                    % [TERUKUR] Jumlah pulsa per putaran Encoder A (sudut, mode 1x) [count/rev]
COUNT_PER_REV_B = 600.0;                     % [TERUKUR] Jumlah pulsa per putaran Encoder B (posisi, mode 1x) [count/rev]
CM_PER_DEG      = 27.5 / 981.84;             % [TERUKUR] Faktor kalibrasi jarak tempuh rel per derajat pulley [cm/deg]

res_theta_deg   = 360.0 / COUNT_PER_REV_A;   % [TURUNAN] Resolusi sudut pendulum per pulsa encoder (0.36 deg) [deg/count]
res_theta       = deg2rad(res_theta_deg);    % [TURUNAN] Resolusi sudut pendulum per pulsa encoder (0.006283 rad) [rad/count]

CM_PER_COUNT_B  = (360.0 / COUNT_PER_REV_B) * CM_PER_DEG; % [TURUNAN] Resolusi posisi cart (0.016805 cm/count) [cm/count]
res_x           = CM_PER_COUNT_B * 0.01;     % [TURUNAN] Resolusi posisi cart (0.000168 m/count) [m/count]

d_pulley        = (COUNT_PER_REV_B * res_x) / pi; % [TURUNAN] Diameter efektif pitch pulley timing belt (~0.0321 m) [m]
r_pulley        = d_pulley / 2;              % [TURUNAN] Jari-jari efektif pitch pulley timing belt (~0.01605 m) [m]

%% 5. PARAMETER PUSAT MASSA & MOMEN INERSIA PENDULUM
% ---> PARAMETER DI BAWAH INI MASIH ASUMSI BATANG SERAGAM IDEAL <---
l = L / 2;             % [ASUMSI]  Jarak poros ke pusat massa (asumsi batang seragam; ukur titik seimbang jika ada beban) [m]
I = (1/12) * m * L^2;  % [ASUMSI]  Momen inersia pusat massa (asumsi batang seragam -> update via Mode 4 T_swing) [kg.m^2]
% ------------------------------------------------------------------

I_pivot      = I + m * l^2;                  % [TURUNAN] Momen inersia batang terhadap titik poros putar [kg.m^2]
b_eq         = M / tau;                      % [TURUNAN] Koefisien redaman ekuivalen total (bergantung pada tau) [N.s/m]
alpha        = (b_eq * v_max) / PWM_max;     % [TURUNAN] Gain gaya dorong sabuk per satuan PWM (bergantung v_max & tau) [N/PWM]
F_max        = alpha * PWM_max;              % [TURUNAN] Gaya tarik maksimum sabuk timing saat PWM = 255 [N]
T_pulley_max = F_max * r_pulley;             % [TURUNAN] Torsi maksimum pada poros pulley saat PWM = 255 [N.m]
q            = (M + m) * I_pivot - (m * l)^2;% [TURUNAN] Determinan inersia kopling sistem cart-pole [kg^2.m^2]

%% 6. KARAKTERISTIK ALAMI & BATAS FISIK PENDULUM
omega_n_fixed = sqrt((m * g * l) / I_pivot); % [TURUNAN] Frekuensi alami jatuhnya pendulum jika cart diam [rad/s]
T_swing       = 2 * pi / omega_n_fixed;      % [TURUNAN] Periode ayunan alami teoritis (bandingkan dengan Mode 4) [s]
phi_max_est   = (m * l * v_max) / (I_pivot * omega_n_fixed); % [TURUNAN] Batas kemiringan maksimal yg bisa ditangkap [rad]
phi_max_deg   = rad2deg(phi_max_est);        % [TURUNAN] Batas kemiringan maksimal dalam derajat [deg]

%% 7. PEMBENTUKAN MODEL STATE-SPACE KONTINU & DISKRIT
A = [0,  1,                           0,                       0;
     0, -(I + m*l^2)*b_eq/q,         (m^2 * g * l^2)/q,        0;
     0,  0,                           0,                       1;
     0, -m*l*b_eq/q,                 (m * g * l * (M + m))/q,  0];

B = [0;
     (I + m*l^2) * alpha / q;
     0;
     (m * l * alpha) / q];

C = [1, 0, 0, 0;
     0, 0, 1, 0];

D = [0;
     0];

sys_ss = ss(A, B, C, D, ...
    'StateName', {'x_dev [m]', 'x_dot [m/s]', 'phi [rad]', 'phi_dot [rad/s]'}, ...
    'InputName', {'u_pwm [-]'}, ...
    'OutputName', {'x_dev [m]', 'phi [rad]'});

sys_tf = tf(sys_ss);
P_cart = sys_tf(1);
P_pend = sys_tf(2);

sys_d  = c2d(sys_ss, Ts, 'zoh');
Ad     = sys_d.A;
Bd     = sys_d.B;

%% 8. LAPORAN STATUS PARAMETER DI COMMAND WINDOW
fprintf('=========================================================================\n');
fprintf(' STATUS PEMODELAN INVERTED PENDULUM (TERUKUR vs ASUMSI)\n');
fprintf('=========================================================================\n');
fprintf('[!] DAFTAR PARAMETER YANG MASIH MENGGUNAKAN ASUMSI (PERLU KALIBRASI):\n');
fprintf('    1. PWM_dz = %d         -> Jalankan Mode [2] di kalibrasi_pendulum.ino\n', PWM_dz);
fprintf('    2. v_max  = %.5f m/s -> Jalankan Mode [3] di kalibrasi_pendulum.ino\n', v_max);
fprintf('    3. tau    = %.4f s    -> Jalankan Mode [3] di kalibrasi_pendulum.ino\n', tau);
fprintf('    4. I      = %.6f   -> Jalankan Mode [4] di kalibrasi_pendulum.ino\n', I);
fprintf('    5. l      = %.4f m    -> Ukur titik seimbang jika batang tidak seragam\n', l);
fprintf('    6. Ts     = %.4f s    -> Dikonfirmasi saat implementasi timer ESP32\n\n', Ts);

fprintf('[OK] HASIL PERHITUNGAN MODEL SAAT INI:\n');
fprintf('    - Open-Loop Poles      : [%.4f, %.4f, %.4f, %.4f]\n', eig(A));
fprintf('    - Controllability Rank : %d / 4\n', rank(ctrb(A, B)));
fprintf('    - Batas Sudut Tangkap  : ±%.2f deg\n', phi_max_deg);
fprintf('=========================================================================\n');