%% TAHAP 4: PERANCANGAN CONTROLLER DISCRETE-TIME LQR (DLQR)
clear; clc; close all;

% 1. Panggil model terkalibrasi dari Tahap 1 & 2
model_inverted_pendulum;

% Pastikan waktu sampling ESP32 (100 Hz) terdefinisi
if ~exist('Ts', 'var')
    Ts = 0.01; % [detik]
end

% 2. Diskritisasi Model State-Space (Zero-Order Hold, Ts = 0.01 s)
sys_c = ss(A, B, C, D);
sys_d = c2d(sys_c, Ts, 'zoh');
[Ad, Bd, Cd, Dd] = ssdata(sys_d);

% 3. Verifikasi Controllability & Observability
rank_Co = rank(ctrb(A, B));
rank_Ob = rank(obsv(A, C));
fprintf('=== VERIFIKASI SISTEM ===\n');
fprintf('Rank Controllability = %d (Harus 4)\n', rank_Co);
fprintf('Rank Observability   = %d (Harus 4)\n\n', rank_Ob);

if rank_Co < 4 || rank_Ob < 4
    error('Sistem tidak full-rank! Periksa kembali matriks A, B, C pada model_inverted_pendulum.m');
end

% 4. Pembobotan Matriks Q dan R (Aturan Bryson untuk Rel +/- 5.8 cm)
x_lim      = 0.018;          % [m]   Batas desain deviasi posisi (1.8 cm)
xdot_lim   = 0.35;           % [m/s] Batas desain kecepatan kereta
phi_lim    = deg2rad(7.0);   % [rad] Batas desain deviasi sudut (7 deg)
phidot_lim = 1.2;            % [rad/s] Batas desain kecepatan sudut
u_lim      = 210;            % [-]   Batas desain PWM sebelum kompensasi deadzone

Q = diag([1/x_lim^2, 1/xdot_lim^2, 1/phi_lim^2, 1/phidot_lim^2]);
R = 1 / u_lim^2;

% 5. Hitung Gain LQR Kontinu & Diskrit (DLQR)
[K_c, ~, poles_cl_c] = lqr(A, B, Q, R);
[K_d, ~, poles_cl_d] = dlqr(Ad, Bd, Q, R);

fprintf('=== HASIL PERHITUNGAN GAIN LQR ===\n');
fprintf('Gain LQR Kontinu K_c  = [%.2f, %.2f, %.2f, %.2f]\n', K_c);
fprintf('Gain DLQR Diskrit K_d = [%.2f, %.2f, %.2f, %.2f]\n\n', K_d);

fprintf('Closed-Loop Poles Kontinu (Re(s) < 0):\n');
disp(poles_cl_c);
fprintf('Magnitudo Closed-Loop Poles Diskrit (|z| < 1):\n');
disp(abs(poles_cl_d));

% 6. Plot Perbandingan Pole Open-Loop vs Closed-Loop
poles_ol_c = eig(A);
poles_ol_d = eig(Ad);

figure('Name', 'Tahap 4: Analisis Pole Closed-Loop DLQR', 'Color', 'w', 'Position', [100 100 900 400]);

% Subplot 1: Bidang-s (Kontinu)
subplot(1,2,1);
plot(real(poles_ol_c), imag(poles_ol_c), 'rx', 'MarkerSize', 10, 'LineWidth', 2); hold on;
plot(real(poles_cl_c), imag(poles_cl_c), 'bo', 'MarkerSize', 8, 'LineWidth', 2);
xline(0, 'k--', 'LineWidth', 1);
yline(0, 'k:', 'LineWidth', 0.8);
xlim([-30 10]); ylim([-5 5]); grid on;
xlabel('Real Axis [s^{-1}]'); ylabel('Imaginary Axis [s^{-1}]');
title('Bidang-s: Open-Loop vs Closed-Loop');
legend('Open-Loop (Unstable)', 'Closed-Loop LQR (Stabil)', 'Location', 'northwest');

% Subplot 2: Bidang-z (Diskrit Ts = 0.01 s)
subplot(1,2,2);
zgrid; hold on;
plot(real(poles_ol_d), imag(poles_ol_d), 'rx', 'MarkerSize', 10, 'LineWidth', 2);
plot(real(poles_cl_d), imag(poles_cl_d), 'bo', 'MarkerSize', 8, 'LineWidth', 2);
axis equal; xlim([-1.2 1.2]); ylim([-1.2 1.2]);
xlabel('Real Axis'); ylabel('Imaginary Axis');
title('Bidang-z (T_s = 0.01 s): Semua Pole di Dalam Unit Circle');
legend('Grid', 'Open-Loop Diskrit', 'Closed-Loop DLQR', 'Location', 'southwest');