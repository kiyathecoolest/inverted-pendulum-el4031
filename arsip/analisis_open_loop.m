%% ========================================================================
%  FILE: analisis_open_loop.m
%  DESKRIPSI:
%  Tahap 3 - Analisis Sistem Open-Loop (Poles-Zeros, Kestabilan,
%  Controllability/Observability, dan Simulasi Respon Waktu).
% =========================================================================

% Panggil model terkalibrasi dari Tahap 1 & 2
model_inverted_pendulum;

% Hitung poles dan zeros open-loop dari model yang dimuat
poles_ol = eig(A);
zeros_x  = zero(P_cart);

%% 1. ANALISIS KECEPATAN JATUH ALAMI & SYARAT SAMPLING
p_unstable = max(real(poles_ol));      % Pole positif di Right-Half Plane [rad/s]
tau_fall   = 1 / p_unstable;           % Konstanta waktu jatuh eksponensial [s]
t_double   = log(2) / p_unstable;      % Waktu sudut kemiringan menjadi 2x lipat [s]
Ts_max_rec = tau_fall / 10;            % Rekomendasi batas maksimum Ts mikrokontroler [s]

fprintf('\n================ ANALISIS OPEN-LOOP (TAHAP 3) ================\n');
fprintf('Pole Tidak Stabil (RHP)    : +%.4f rad/s\n', p_unstable);
fprintf('Konstanta Waktu Jatuh      : %.2f ms\n', tau_fall * 1000);
fprintf('Doubling Time Kemiringan   : %.2f ms\n', t_double * 1000);
fprintf('Rekomendasi Ts Maksimum    : <= %.2f ms (Saat ini Ts = %.1f ms)\n', Ts_max_rec*1000, Ts*1000);
fprintf('Zeros P_cart(s)            : [%.4f, %.4f] -> Non-Minimum Phase!\n', zeros_x);
fprintf('==============================================================\n');

%% 2. SIMULASI RESPON OPEN-LOOP (DURASI 0.4 DETIK)
t = 0:0.001:0.4; % Rentang waktu simulasi 0 s.d. 0.4 detik

% A. Respon Step untuk u_pwm = 100 PWM konstan
u_step_val = 100;
[y_step, t_out] = step(u_step_val * sys_ss, t);

% B. Respon Impuls untuk pulsa u_pwm = 255 selama 10 ms (luas = 2.55 PWM.s)
imp_area = 255 * 0.01;
[y_imp, ~] = impulse(imp_area * sys_ss, t);

% C. Respon Kondisi Awal (u_pwm = 0, pendulum miring awal phi_0 = 5 deg)
x0 = [0; 0; deg2rad(5); 0];
[y_init, ~] = initial(sys_ss, x0, t);

%% 3. VISUALISASI GRAFIK ANALISIS OPEN-LOOP
figure('Name', 'Tahap 3: Analisis Open-Loop Inverted Pendulum', 'Position', [100, 100, 1100, 700]);

% Plot 1: Pole-Zero Map
subplot(2, 2, 1);
pzmap(P_cart, 'b', P_pend, 'r');
grid on;
title('Pole-Zero Map Open-Loop (RHP Pole = Tidak Stabil)');
legend('P_{cart} (Posisi)', 'P_{pend} (Sudut)', 'Location', 'best');

% Plot 2: Respon Step (u = 100 PWM)
subplot(2, 2, 2);
yyaxis left;
plot(t_out, y_step(:,1)*100, 'b-', 'LineWidth', 1.8);
ylabel('Deviasi Posisi \Delta x [cm]');
yyaxis right;
plot(t_out, rad2deg(y_step(:,2)), 'r--', 'LineWidth', 1.8);
ylabel('Deviasi Sudut \phi [deg]');
grid on;
xlabel('Waktu [detik]');
title('Respon Step Open-Loop (Input = +100 PWM)');
legend('\Delta x [cm]', '\phi [deg]', 'Location', 'northwest');

% Plot 3: Respon Impuls (Pulsa 255 PWM selama 10 ms)
subplot(2, 2, 3);
yyaxis left;
plot(t_out, y_imp(:,1)*100, 'b-', 'LineWidth', 1.8);
ylabel('Deviasi Posisi \Delta x [cm]');
yyaxis right;
plot(t_out, rad2deg(y_imp(:,2)), 'r--', 'LineWidth', 1.8);
ylabel('Deviasi Sudut \phi [deg]');
grid on;
xlabel('Waktu [detik]');
title('Respon Impuls Open-Loop (255 PWM x 10 ms)');
legend('\Delta x [cm]', '\phi [deg]', 'Location', 'northwest');

% Plot 4: Respon Jatuh Bebas dari Kemiringan Awal 5 Derajat (u = 0)
subplot(2, 2, 4);
yyaxis left;
plot(t_out, y_init(:,1)*100, 'b-', 'LineWidth', 1.8);
ylabel('Pergeseran Cart \Delta x [cm]');
yyaxis right;
plot(t_out, rad2deg(y_init(:,2)), 'r--', 'LineWidth', 1.8);
ylabel('Sudut Jatuh \phi [deg]');
grid on;
xlabel('Waktu [detik]');
title('Respon Kondisi Awal (\phi_0 = 5^\circ, PWM = 0)');
legend('\Delta x [cm]', '\phi [deg]', 'Location', 'northwest');