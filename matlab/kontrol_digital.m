function H = kontrol_digital(sumber)
% KONTROL_DIGITAL  Langkah CTMS "Inverted Pendulum: Digital Controller Design" pada pipeline proyek.
%   kontrol_digital('../data/2026-12-02_alat1')     % rancangan yang SAMA dengan yang diekspor
%   kontrol_digital('../data/<sesi>/hasil/parameter.json')   % rancang ulang dari parameter
%   kontrol_digital('contoh')                       % angka KARANGAN, gambar tidak disimpan
%
% Peta langkah CTMS ke file proyek dan pemiliknya: docs/ctms_ke_proyek.md
%   CTMS                                   Proyek                                Siapa
%   0 Design criteria                      Task 5 (docs/design_specs.md)         B
%   1 ss (model linear)                    +pendulum/model_linear.m              A
%   2 c2d(...,'zoh')                       model_linear.m (expm, sama dgn c2d)   A
%   3 ctrb, obsv                           Task 4                                A
%   4-5 dlqr, Q = C'C lalu tuning          +pendulum/rancang.m (Q, R Bryson)     B
%   6 Precompensator Nbar                  tidak dipakai di alat (x_ref = 0)     B
%   7 Observer: eig(A-BK), place           +pendulum/rancang_observer.m          C
%   8 Ace = [A-BK BK; 0 A-LC], lsim        +pendulum/matriks_loop.m              C
%   9 (proyek) loop ESP32 = Ace?            firmware/kendali/inti.h, parameter.h  C
%
% Perbedaan penting dari CTMS:
%   - input u = duty ternormalisasi setelah kompensasi deadzone (u_model), bukan gaya F (N);
%     gaya motor = ku*u - beq*v (ku dalam N/duty). Deadzone/Coulomb dikompensasi di firmware
%     (inti.h, terapkan), jadi model linear tetap berlaku. Model = CTMS dengan b -> beq, F -> ku*u,
%     ditambah redaman poros b_th (pendulum.fisik, model_linear)
%   - di alat tidak ada referensi step: x_ref = tengah rel, r = 0. Uji step + Nbar hanya analisis
%   - step 0.2 m CTMS tidak muat di rel; dipakai 30% setengah rel
%   - analisis ini LINEAR; versi nonlinear + kuantisasi ada di analisis_observer.m
% Gambar disimpan di data/<sesi>/hasil/kontrol_digital/ (PNG + PDF).

%% Muat parameter dan rancangan (pipeline README langkah 2)
if strcmp(sumber, 'contoh') || endsWith(sumber, 'parameter.json')
    [P, folder] = pendulum.muat_parameter(sumber);
    Dsg = pendulum.rancang(P);
    sesi = '';
    if ~isempty(folder), sesi = fileparts(folder); end
else
    % Folder sesi: pakai hasil/rancangan.json (dibuat simulasi_swingup, dipakai ekspor_parameter)
    sesi = sumber;
    [P, Dsg, ~, folder] = pendulum.muat_rancangan(sesi);
end
keluar = '';
if ~isempty(folder)
    keluar = fullfile(folder, 'kontrol_digital');
    if ~isfolder(keluar), mkdir(keluar); end
end
H = struct('sumber', sumber);

%% 0. Kriteria desain (CTMS). GANTI dengan spesifikasi Task 5 (B) setelah disepakati.
spek.ts     = 5;      % settling time x dan phi (s)
spek.tr_x   = 0.5;    % rise time x (s)
spek.phi_mx = 20;     % |phi| maksimum (deg)
spek.ess    = 0.02;   % steady-state error (relatif)

%% 1. Model state-space kontinu  [A]
Ts = Dsg.Ts;                                 % 1/100 s, sama dengan CTMS dan firmware
Mdl = pendulum.model_linear(P, Ts);
states = {'x' 'x_dot' 'phi' 'phi_dot'};
outputs = {'x'; 'phi'};
sys_ss = ss(Mdl.A, Mdl.B, Mdl.C, Mdl.D, 'statename', states, 'inputname', {'u'}, 'outputname', outputs);
fprintf('\n===== 1. MODEL KONTINU [A] =====\n');
Fz = Mdl.fisik;
fprintf(['Model dua arah (Lagrange, struktur sama dengan CTMS): Mp = %.4f kg, Jp = %.3e kg m^2, ' ...
    'ml = %.4f kg m\n  ku = %.3f N/duty, beq = %.3f N s/m, b_th = %.2e N m s, Delta = %.3e\n'], ...
    Fz.Mp, Fz.Jp, Fz.ml, Fz.ku, Fz.beq, Fz.b_th, Fz.Delta);
fprintf('Pole open-loop s: %s\n', mat2str(eig(Mdl.A).', 4));

%% 2. Diskretisasi ZOH  [A]
sys_d = c2d(sys_ss, Ts, 'zoh');
A = sys_d.a; B = sys_d.b; C = sys_d.c; D = sys_d.d;
fprintf('\n===== 2. c2d ZOH, Ts = %g s [A] =====\n', Ts);
fprintf('|c2d - Ad yang diekspor| = %.1e (harus ~0)\n', norm(A - Dsg.Ad) + norm(B - Dsg.Bd));
fprintf('Pole open-loop |z|: %s\n', mat2str(abs(eig(A)).', 4));

%% 3. Controllability dan observability  [A]
fprintf('\n===== 3. RANK [A] =====\n');
fprintf('controllability = %d, observability = %d (harus 4)\n', rank(ctrb(sys_d)), rank(obsv(sys_d)));

%% 4. dlqr dengan Q = C'C, R = 1 (desain awal CTMS)  [B]
t = 0:Ts:5;
r_step = 0.3*P.X;                             % CTMS: 0.2 m
r = r_step*ones(size(t));
K0 = dlqr(A, B, C'*C, 1);
fprintf('\n===== 4. dlqr Q = C''C, R = 1 [B] =====\nK = %s\n', mat2str(K0, 4));
y = lsim(ss(A - B*K0, B, C, D, Ts), r, t);
plot_dua_sumbu(t, y, 'Digital LQR, Q = C''C, R = 1', keluar, 'ctms_4_lqr_awal');

%% 5. Q dan R dituning (pilihan B di rancang.m, yang diekspor ke firmware)  [B]
K = dlqr(A, B, Dsg.Q, Dsg.R);
fprintf('\n===== 5. dlqr Q, R dari rancang.m [B] =====\nK = %s\n', mat2str(K, 4));
fprintf('|K - K yang diekspor| = %.1e\n', norm(K - Dsg.K));
K = Dsg.K;                                    % selalu pakai K yang sama dengan firmware
Ac = A - B*K;
y = lsim(ss(Ac, B, C, D, Ts), r, t);
plot_dua_sumbu(t, y, 'Digital LQR, tuned Q and R', keluar, 'ctms_5_lqr_tuning');

%% 6. Precompensator Nbar  [B]  (analisis saja; di alat r = 0)
Nbar = 1/(C(1, :)*((eye(4) - Ac)\B));
fprintf('\n===== 6. Nbar [B] =====\nNbar = %.4g (dihitung dari kondisi tunak, CTMS: coba-coba)\n', Nbar);
[y_fs, ~, xs] = lsim(ss(Ac, B*Nbar, C, D, Ts), r, t);
plot_dua_sumbu(t, y_fs, 'Digital LQR with precompensation', keluar, 'ctms_6_nbar');
u_fs = Nbar*r' - xs*K';

%% 7. Observer  [C]
poles = eig(Ac);
L = Dsg.L;                                    % L yang diekspor ke firmware
if ~isfield(Dsg, 'metode_obs') || strcmp(Dsg.metode_obs, 'pole')
    L_place = place(A', C', Dsg.pole_obs)';   % langkah CTMS: place(A', C', P)'
    fprintf('\n===== 7. OBSERVER [C] =====\n|place - L yang diekspor| = %.1e\n', norm(L_place - L));
else
    fprintf('\n===== 7. OBSERVER [C] (%s) =====\n', Dsg.metode_obs);
end
fprintf('Pole controller |z|: %s\n', mat2str(abs(poles).', 4));
fprintf('Pole observer   |z|: %s\n', mat2str(abs(eig(A - L*C)).', 4));
fprintf('Observer %.1fx lebih cepat dari pole controller paling lambat (CTMS: 4-10x, W13: 2-4x)\n', ...
    min(abs(real(log(eig(A - L*C))/Ts)))/min(abs(real(log(poles)/Ts))));

%% 8. Observer-based state feedback (CTMS: Ace, Bce, Cce)  [C]
Ace = [(A - B*K) (B*K);
       zeros(size(A)) (A - L*C)];
Bce = [B*Nbar; zeros(size(B))];
Cce = [C zeros(size(C))];
sys_est_cl = ss(Ace, Bce, Cce, [0; 0], Ts);
y_obs = lsim(sys_est_cl, r, t);
plot_dua_sumbu(t, y_obs, 'Digital observer-based state-feedback control', keluar, 'ctms_8_observer');
fprintf('\n===== 8. SISTEM GABUNGAN [C] =====\n');
fprintf('|z| maks Ace = %.4f; selisih dengan eig(A-BK) U eig(A-LC) = %.1e\n', max(abs(eig(Ace))), ...
    norm(sort(abs(eig(Ace))) - sort(abs([poles; eig(A - L*C)]))));

% Observer mulai salah: batang miring 3 deg, estimasi 0 (tidak ada di CTMS)
x0 = [0; 0; deg2rad(3); 0];
[y_e, ~, x_e] = lsim(sys_est_cl, r, t, [x0; x0]);
g = figure('Visible', 'off', 'Position', [50 50 800 600]);
subplot(2, 1, 1); yyaxis left; plot(t, y_e(:, 1)); ylabel('cart position (m)');
yyaxis right; plot(t, y_e(:, 2)); ylabel('pendulum angle (rad)'); grid on;
title('Observer-based control, \phi(0) = 3 deg, x_{hat}(0) = 0');
subplot(2, 1, 2); stairs(t, 1e3*x_e(:, 5)); hold on; stairs(t, rad2deg(x_e(:, 7)));
grid on; xlim([0 1]); xlabel('Time (s)'); ylabel('estimation error'); legend('e_x (mm)', 'e_\phi (deg)');
pendulum.simpan_gambar(g, keluar, 'ctms_8_error_awal');

%% Cek kriteria
fprintf('\n===== KRITERIA (step %.0f mm) =====\n', 1e3*r_step);
fprintf('%-26s %9s %9s %9s %10s %8s %9s\n', '', 'tr x', 'ts x', 'ts phi', '|phi| mx', 'ess x', '|x| mx');
fprintf('%-26s %7.1f s %7.1f s %7.1f s %6.0f deg %6.0f %% %6.0f mm\n', 'kriteria (<)', spek.tr_x, ...
    spek.ts, spek.ts, spek.phi_mx, 100*spek.ess, 1e3*P.X);
H.full_state = cek('LQR + Nbar (full state)', t, y_fs, r_step, spek, P.X);
H.observer = cek('LQR + Nbar + observer', t, y_obs, r_step, spek, P.X);
fprintf('|u| maks = %.2f (batas u_model %.2f)\n', max(abs(u_fs)), P.um_maks);

%% 9. Dari CTMS ke ESP32: loop firmware = Ace?  [C, Task 10]
% inti.h (balancing jenis 2), setiap Ts:
%   um  = -K * xh                                   (r = 0: tidak ada Nbar di alat)
%   duty = kompensasi_deadzone(um)  -> umEff         (dianggap umEff = um di analisis linear)
%   xh  = AD*xh + BD*umEff + L*([x; phi] - [xh(1); xh(3)])
% Disimulasikan dengan float32 (single) seperti ESP32, lalu dibandingkan dengan Ace (double).
fprintf('\n===== 9. LOOP ESP32 (float32) vs Ace [C] =====\n');
N = numel(t);
Kf = single(K); ADf = single(Dsg.Ad); BDf = single(Dsg.Bd); Lf = single(L);
xp = x0; xh = single(zeros(4, 1)); Xfw = zeros(N, 4);
for k = 1:N
    Xfw(k, :) = xp';
    um = -Kf*xh;
    y_ukur = single(C*xp);
    xh = ADf*xh + BDf*um + Lf*(y_ukur - xh([1 3]));
    xp = A*xp + B*double(um);
end
[~, ~, Xa] = lsim(ss(Ace, zeros(8, 1), eye(8), zeros(8, 1), Ts), zeros(size(t)), t, [x0; x0]);
d = max(abs(Xfw - Xa(:, 1:4)), [], 'all');
fprintf('Selisih maks state firmware vs Ace: %.2e (harus kecil; hanya pembulatan float32)\n', d);
H.selisih_firmware = d;

% Cek angka di parameter.h jika sudah diekspor dari sesi ini
fh = fullfile(fileparts(mfilename('fullpath')), '..', 'firmware', 'kendali', 'parameter.h');
if isfile(fh)
    teks = fileread(fh);
    if contains(teks, 'PARAMETER_TERISI 0')
        fprintf('parameter.h masih KOSONG: jalankan ekspor_parameter(''../data/<sesi>'') dulu.\n');
    else
        id = regexp(teks, 'ID\[\] = "([^"]*)"', 'tokens', 'once');
        fprintf('parameter.h ID = %s\n', id{1});
        bed = [norm(ambil(teks, 'K') - K(:)), norm(ambil(teks, 'AD') - reshape(Dsg.Ad', [], 1)), ...
            norm(ambil(teks, 'BD') - Dsg.Bd(:)), norm(ambil(teks, 'L') - reshape(L', [], 1))];
        fprintf('|parameter.h - rancangan|: K %.1e, AD %.1e, BD %.1e, L %.1e\n', bed);
        if any(bed > 1e-5)
            fprintf(2, 'parameter.h BUKAN dari rancangan ini. Ekspor ulang dari sesi yang benar.\n');
        end
    end
end
if ~isempty(keluar), fprintf('\nGambar tersimpan di %s\n', keluar); end
end

function v = ambil(teks, nama)
% Ambil angka array C++ "constexpr float NAMA[...] = {...};" dari parameter.h (urutan baris).
m = regexp(teks, ['float ' nama '\[[^=]*=\s*(\{[^;]*\});'], 'tokens', 'once');
v = str2double(regexp(m{1}, '[-+0-9.eE]+', 'match'))';
end

function plot_dua_sumbu(t, y, judul, keluar, nama)
% Pengganti plotyy dari CTMS (yyaxis adalah versi barunya).
g = figure('Visible', 'off', 'Position', [50 50 800 420]);
yyaxis left;  plot(t, y(:, 1)); ylabel('cart position (m)');
yyaxis right; plot(t, y(:, 2)); ylabel('pendulum angle (rad)');
grid on; xlabel('Time (s)'); title(judul);
pendulum.simpan_gambar(g, keluar, nama);
end

function h = cek(nama, t, y, r, spek, X)
si = stepinfo(y(:, 1), t, r, 'SettlingTimeThreshold', 0.02);
k = find(abs(y(:, 2)) > 0.02*max(abs(y(:, 2))), 1, 'last');     % settling phi (nilai akhir 0)
h.tr_x = si.RiseTime; h.ts_x = si.SettlingTime; h.ts_phi = t(min(k + 1, numel(t)));
h.phi_mx = rad2deg(max(abs(y(:, 2)))); h.ess = abs(y(end, 1) - r)/r; h.x_mx = max(abs(y(:, 1)));
fprintf('%-26s %7.2f%s %7.2f%s %7.2f%s %8.2f%s %6.2f%s %7.1f%s\n', nama, ...
    h.tr_x, ok(h.tr_x < spek.tr_x), h.ts_x, ok(h.ts_x < spek.ts), h.ts_phi, ok(h.ts_phi < spek.ts), ...
    h.phi_mx, ok(h.phi_mx < spek.phi_mx), 100*h.ess, ok(h.ess < spek.ess), 1e3*h.x_mx, ok(h.x_mx < X));
end

function s = ok(b)
if b, s = ' v'; else, s = ' X'; end
end
