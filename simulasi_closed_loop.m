%% ========================================================================
%  FILE: simulasi_closed_loop.m
%  DESKRIPSI:
%  Tahap 5 - Simulasi Closed-Loop Nonlinear dengan Emulasi ESP32 (100 Hz),
%  Kuantisasi Encoder, Filter Kecepatan EMA, Kompensasi Deadzone, Saturasi
%  PWM [-255, 255], dan Pengaman Batas Rel [0.4 cm, 12.0 cm].
% =========================================================================

% 1. Panggil Tahap 4 (yang otomatis memuat model_inverted_pendulum.m)
perancangan_lqr;

%% 2. KONFIGURASI EMULASI ESP32 & PARAMETER SIMULASI
T_sim       = 3.5;          % Durasi simulasi per skenario [s]
dt_plant    = 0.0005;       % Langkah integrasi RK4 plant kontinu (0.5 ms) [s]
sub_steps   = round(Ts / dt_plant); % 20 sub-langkah plant per 1 siklus ESP32 (10 ms)

alpha_lpf   = 0.35;         % Koefisien Low-Pass EMA filter kecepatan (0 < alpha <= 1)
phi_cutoff  = deg2rad(15);  % Batas sudut failsafe pemutus motor (±15 deg) [rad]

% Gunakan PWM_dz dari model; jika masih 0, pakai simulasi gesekan 35 PWM pada Skenario 3
dz_plant_test = max(PWM_dz, 35);

%% 3. JALANKAN 3 SKENARIO UJI CLOSED-LOOP NONLINEAR
% Skenario 1: Kemiringan awal phi_0 = 4.5 deg, dengan kuantisasi & filter
res1 = run_nonlinear_sim( ...
    [x_ref; 0; deg2rad(4.5); 0], T_sim, Ts, dt_plant, sub_steps, ...
    K_d, alpha_lpf, res_x, res_theta, PWM_dz, PWM_dz, ...
    x_ref, x_safe_min, x_safe_max, phi_cutoff, PWM_max, ...
    M, m, l, I_pivot, g, b_eq, alpha, 0, 0);

% Skenario 2: Penolakan gangguan sentilan (impuls phi_dot +0.55 rad/s pada t = 1.5 s)
res2 = run_nonlinear_sim( ...
    [x_ref; 0; 0; 0], T_sim, Ts, dt_plant, sub_steps, ...
    K_d, alpha_lpf, res_x, res_theta, PWM_dz, PWM_dz, ...
    x_ref, x_safe_min, x_safe_max, phi_cutoff, PWM_max, ...
    M, m, l, I_pivot, g, b_eq, alpha, 1.5, 0.55);

% Skenario 3A & 3B: Efek Deadzone Sabuk (35 PWM) Tanpa vs Dengan Kompensasi
res3_no_comp = run_nonlinear_sim( ...
    [x_ref; 0; deg2rad(3.5); 0], T_sim, Ts, dt_plant, sub_steps, ...
    K_d, alpha_lpf, res_x, res_theta, dz_plant_test, 0, ...
    x_ref, x_safe_min, x_safe_max, phi_cutoff, PWM_max, ...
    M, m, l, I_pivot, g, b_eq, alpha, 0, 0);

res3_comp = run_nonlinear_sim( ...
    [x_ref; 0; deg2rad(3.5); 0], T_sim, Ts, dt_plant, sub_steps, ...
    K_d, alpha_lpf, res_x, res_theta, dz_plant_test, dz_plant_test, ...
    x_ref, x_safe_min, x_safe_max, phi_cutoff, PWM_max, ...
    M, m, l, I_pivot, g, b_eq, alpha, 0, 0);

%% 4. LAPORAN DIAGNOSTIK KELAYAKAN KE HARDWARE ESP32
fprintf('\n================ HASIL SIMULASI CLOSED-LOOP (TAHAP 5) ================\n');
cetak_laporan('Skenario 1 (Miring Awal 4.5 deg)', res1, x_safe_min, x_safe_max);
cetak_laporan('Skenario 2 (Sentilan t = 1.5 s) ', res2, x_safe_min, x_safe_max);
cetak_laporan('Skenario 3A (Deadzone TANPA Komp)', res3_no_comp, x_safe_min, x_safe_max);
cetak_laporan('Skenario 3B (Deadzone + Kompensasi)', res3_comp, x_safe_min, x_safe_max);
fprintf('======================================================================\n');

%% 5. VISUALISASI GRAFIK SIMULASI CLOSED-LOOP
figure('Name', 'Tahap 5: Simulasi Closed-Loop Nonlinear (DLQR + ESP32 100 Hz)', ...
       'Color', 'w', 'Position', [80, 60, 1200, 760]);

% --- KOLOM 1: SKENARIO 1 (KEMIRINGAN AWAL 4.5 DEG) ---
subplot(3, 3, 1);
plot(res1.t, res1.x * 100, 'b-', 'LineWidth', 1.6); hold on;
yline(x_ref * 100, 'k--', 'Target 6.2 cm');
yline(x_safe_max * 100, 'r--', 'Batas 12.0 cm');
yline(x_safe_min * 100, 'r--', 'Batas 0.4 cm');
ylim([0, 13]); grid on; ylabel('Posisi Cart [cm]');
title('Skenario 1: Posisi Cart (\phi_0 = 4.5^\circ)');

subplot(3, 3, 4);
plot(res1.t, rad2deg(res1.phi), 'r-', 'LineWidth', 1.6); hold on;
yline(0, 'k--'); grid on; ylabel('Deviasi Sudut \phi [deg]');
title('Skenario 1: Sudut Pendulum (\theta - 180^\circ)');

subplot(3, 3, 7);
stairs(res1.t_d, res1.u, 'm-', 'LineWidth', 1.3); hold on;
yline(255, 'k:'); yline(-255, 'k:');
ylim([-280, 280]); grid on; xlabel('Waktu [s]'); ylabel('Sinyal PWM [-]');
title('Skenario 1: Sinyal Kontrol ESP32');

% --- KOLOM 2: SKENARIO 2 (GANGGUAN SENTILAN t = 1.5 s) ---
subplot(3, 3, 2);
plot(res2.t, res2.x * 100, 'b-', 'LineWidth', 1.6); hold on;
yline(x_ref * 100, 'k--');
yline(x_safe_max * 100, 'r--'); yline(x_safe_min * 100, 'r--');
ylim([0, 13]); grid on; ylabel('Posisi Cart [cm]');
title('Skenario 2: Posisi Cart (Sentilan t = 1.5 s)');

subplot(3, 3, 5);
plot(res2.t, rad2deg(res2.phi), 'r-', 'LineWidth', 1.6); hold on;
yline(0, 'k--'); grid on; ylabel('Deviasi Sudut \phi [deg]');
title('Skenario 2: Pemulihan Sudut Setelah Sentilan');

subplot(3, 3, 8);
stairs(res2.t_d, res2.u, 'm-', 'LineWidth', 1.3); hold on;
yline(255, 'k:'); yline(-255, 'k:');
ylim([-280, 280]); grid on; xlabel('Waktu [s]'); ylabel('Sinyal PWM [-]');
title('Skenario 2: Respon PWM Terhadap Gangguan');

% --- KOLOM 3: SKENARIO 3 (EFEK DEADZONE SABUK TIMING) ---
subplot(3, 3, 3);
plot(res3_no_comp.t, res3_no_comp.x * 100, 'Color', [0.85 0.45 0.1], 'LineWidth', 1.5); hold on;
plot(res3_comp.t, res3_comp.x * 100, 'b-', 'LineWidth', 1.6);
yline(x_ref * 100, 'k--');
yline(x_safe_max * 100, 'r--'); yline(x_safe_min * 100, 'r--');
ylim([0, 13]); grid on; ylabel('Posisi Cart [cm]');
title('Skenario 3: Posisi Cart (Deadzone = 35 PWM)');
legend('Tanpa Kompensasi', 'Dengan Kompensasi', 'Location', 'best');

subplot(3, 3, 6);
plot(res3_no_comp.t, rad2deg(res3_no_comp.phi), 'Color', [0.85 0.45 0.1], 'LineWidth', 1.5); hold on;
plot(res3_comp.t, rad2deg(res3_comp.phi), 'r-', 'LineWidth', 1.6);
yline(0, 'k--'); grid on; ylabel('Deviasi Sudut \phi [deg]');
title('Skenario 3: Osilasi Sudut (Limit Cycle vs Stabil)');
legend('Tanpa Kompensasi', 'Dengan Kompensasi', 'Location', 'best');

subplot(3, 3, 9);
stairs(res3_no_comp.t_d, res3_no_comp.u, 'Color', [0.85 0.45 0.1], 'LineWidth', 1.2); hold on;
stairs(res3_comp.t_d, res3_comp.u, 'm-', 'LineWidth', 1.3);
ylim([-280, 280]); grid on; xlabel('Waktu [s]'); ylabel('Sinyal PWM [-]');
title('Skenario 3: Sinyal Kontrol PWM');
legend('Tanpa Kompensasi', 'Dengan Kompensasi', 'Location', 'best');

%% ========================================================================
%  FUNGSI LOKAL: SIMULATOR NONLINEAR RK4 + EMULASI LOOP DISKRIT ESP32
% ========================================================================
function out = run_nonlinear_sim(x0, T_sim, Ts, dt, sub_steps, ...
    K_d, alpha_lpf, res_x, res_theta, dz_actual, dz_comp, ...
    x_ref, x_min_safe, x_max_safe, phi_cutoff, PWM_max, ...
    M, m, l, I_pivot, g, b_eq, alpha, t_dist, dphidot_dist)

    N_steps = round(T_sim / Ts);
    total_pts = N_steps * sub_steps + 1;

    t_hist   = zeros(total_pts, 1);
    x_hist   = zeros(total_pts, 4);
    t_d_hist = zeros(N_steps, 1);
    u_hist   = zeros(N_steps, 1);

    state = x0;
    t_hist(1)   = 0;
    x_hist(1,:) = state';

    % Variabel internal encoder & filter ESP32
    x_enc_prev   = round(state(1) / res_x) * res_x;
    phi_enc_prev = round(state(3) / res_theta) * res_theta;
    xdot_filt    = 0;
    phidot_filt  = 0;

    tripped      = false;
    trip_reason  = 'AMAN (Tidak ada cutoff)';
    dist_applied = false;
    idx          = 1;

    for k = 1:N_steps
        t_now = (k - 1) * Ts;
        t_d_hist(k) = t_now;

        % Suntikkan gangguan sentilan pada t_dist
        if ~dist_applied && t_dist > 0 && t_now >= t_dist
            state(4) = state(4) + dphidot_dist;
            dist_applied = true;
        end

        % 1. Pembacaan Encoder Terkuantisasi (Emulasi Pulsa ESP32)
        x_meas   = round(state(1) / res_x) * res_x;
        phi_meas = round(state(3) / res_theta) * res_theta;

        % 2. Estimasi Kecepatan Diskrit + Low-Pass EMA Filter
        xdot_raw   = (x_meas - x_enc_prev) / Ts;
        phidot_raw = (phi_meas - phi_enc_prev) / Ts;

        xdot_filt   = alpha_lpf * xdot_raw   + (1 - alpha_lpf) * xdot_filt;
        phidot_filt = alpha_lpf * phidot_raw + (1 - alpha_lpf) * phidot_filt;

        x_enc_prev   = x_meas;
        phi_enc_prev = phi_meas;

        % 3. Cek Pengaman Batas Rel & Sudut Failsafe
        if x_meas <= x_min_safe || x_meas >= x_max_safe
            tripped = true;
            trip_reason = sprintf('CUTOFF BATAS REL (x = %.2f cm pada t = %.2f s)', x_meas*100, t_now);
        elseif abs(phi_meas) >= phi_cutoff
            tripped = true;
            trip_reason = sprintf('CUTOFF SUDUT JATUH (phi = %.1f deg pada t = %.2f s)', rad2deg(phi_meas), t_now);
        end

        % 4. Hukum Kontrol DLQR + Kompensasi Deadzone + Saturasi
        if tripped
            u_pwm = 0;
        else
            err = [x_meas - x_ref; xdot_filt; phi_meas; phidot_filt];
            u_lqr = -K_d * err;

            if u_lqr > 1.0
                u_cmd = u_lqr + dz_comp;
            elseif u_lqr < -1.0
                u_cmd = u_lqr - dz_comp;
            else
                u_cmd = 0;
            end
            u_pwm = max(-PWM_max, min(PWM_max, round(u_cmd)));
        end
        u_hist(k) = u_pwm;

        % 5. Integrasi RK4 Plant Nonlinear selama 1 periode Ts (ZOH)
        for s = 1:sub_steps
            k1 = plant_ode(state,              u_pwm, dz_actual, M, m, l, I_pivot, g, b_eq, alpha);
            k2 = plant_ode(state + 0.5*dt*k1,  u_pwm, dz_actual, M, m, l, I_pivot, g, b_eq, alpha);
            k3 = plant_ode(state + 0.5*dt*k2,  u_pwm, dz_actual, M, m, l, I_pivot, g, b_eq, alpha);
            k4 = plant_ode(state + dt*k3,      u_pwm, dz_actual, M, m, l, I_pivot, g, b_eq, alpha);

            state = state + (dt / 6) * (k1 + 2*k2 + 2*k3 + k4);
            idx = idx + 1;
            t_hist(idx)   = t_hist(idx - 1) + dt;
            x_hist(idx,:) = state';
        end
    end

    out.t           = t_hist;
    out.x           = x_hist(:, 1);
    out.xdot        = x_hist(:, 2);
    out.phi         = x_hist(:, 3);
    out.phidot      = x_hist(:, 4);
    out.t_d         = t_d_hist;
    out.u           = u_hist;
    out.tripped     = tripped;
    out.trip_reason = trip_reason;
end

function dstate = plant_ode(state, u_pwm, dz_actual, M, m, l, I_pivot, g, b_eq, alpha)
    xdot   = state(2);
    phi    = state(3);
    phidot = state(4);

    % Model gesekan statis (deadzone) sabuk timing pada plant fisik
    if abs(u_pwm) <= dz_actual && abs(xdot) < 1e-4
        u_eff = 0;
    else
        u_eff = u_pwm - sign(u_pwm) * min(abs(u_pwm), dz_actual);
    end

    F_net  = alpha * u_eff - b_eq * xdot;
    sin_p  = sin(phi);
    cos_p  = cos(phi);
    denom  = (M + m) * I_pivot - (m * l * cos_p)^2;

    xddot   = (I_pivot * (F_net - m * l * (phidot^2) * sin_p) + (m^2) * g * (l^2) * sin_p * cos_p) / denom;
    phiddot = (m * l * cos_p * (F_net - m * l * (phidot^2) * sin_p) + (M + m) * m * g * l * sin_p) / denom;

    dstate = [xdot; xddot; phidot; phiddot];
end

function cetak_laporan(nama, res, x_min_safe, x_max_safe)
    x_min_cm = min(res.x) * 100;
    x_max_cm = max(res.x) * 100;
    phi_max_deg = max(abs(rad2deg(res.phi)));
    pwm_peak = max(abs(res.u));

    fprintf('%s:\n', nama);
    fprintf('  - Rentang Posisi Cart : %.2f cm s.d. %.2f cm (Batas Aman: %.1f - %.1f cm)\n', ...
            x_min_cm, x_max_cm, x_min_safe*100, x_max_safe*100);
    fprintf('  - Puncak Deviasi Sudut: %.2f deg | Puncak PWM: %d / 255\n', phi_max_deg, pwm_peak);
    fprintf('  - Status Pengaman     : %s\n\n', res.trip_reason);
end