function H = analisis_observer(sumber, opsi_obs)
% ANALISIS_OBSERVER  Task 7 (Anggota C): desain Controller 2 dan bukti kestabilan C1 & C2.
%   analisis_observer('../data/<sesi>/hasil/parameter.json')
%   analisis_observer('contoh')                              % angka KARANGAN
%   analisis_observer('contoh', struct('metode', 'kalman'))  % bandingkan dengan Kalman
%
% Isi (semua untuk laporan III.A bagian C2 dan III.B bukti analitik):
%   1. Rank controllability / observability, termasuk tiap sensor sendiri
%   2. Pole controller, pole observer (bidang z dan s), polinomial karakteristik
%   3. Matriks loop orde 8: C1 (EMA) dan C2 (observer), cek |z| < 1
%   4. Separation principle: eig(A2) = eig(Ad-BdK) U eig(Ad-LC)
%   5. Error estimasi linear e(k+1) = (Ad-LC) e(k) dari xh(0) ~= x(0)
%   6. Error estimasi pada simulasi nonlinear + kuantisasi + noise encoder
%   7. Kompromi kecepatan observer vs noise (W13): 2..15x pole dominan C1
% Gambar disimpan di folder parameter (tidak disimpan pada mode contoh).
if nargin < 2, opsi_obs = struct(); end
[P, folder] = pendulum.muat_parameter(sumber);
D = pendulum.rancang(P, opsi_obs);
H = struct('sumber', sumber, 'metode_obs', D.metode_obs);
T = D.Ts;

%% 1. Controllability dan observability
fprintf('\n===== 1. RANK (model diskrit di posisi tegak, Ts = %g ms) =====\n', 1e3*T);
Co = ctrb(D.Ad, D.Bd);
Ob = obsv(D.Ad, D.C);
Obx = obsv(D.Ad, D.C(1, :));
Obp = obsv(D.Ad, D.C(2, :));
fprintf('rank ctrb(Ad,Bd)        = %d/4\n', rank(Co));
fprintf('rank obsv(Ad,[x;phi])   = %d/4\n', rank(Ob));
fprintf('rank obsv(Ad, x saja)   = %d/4\n', rank(Obx));
fprintf('rank obsv(Ad, phi saja) = %d/4\n', rank(Obp));
fprintf('cond(obsv) = %.3g (makin besar makin peka terhadap noise)\n', cond(Ob));
H.rank = struct('ctrb', rank(Co), 'obsv', rank(Ob), 'obsv_x', rank(Obx), 'obsv_phi', rank(Obp));

%% 2. Pole dan polinomial karakteristik
fprintf('\n===== 2. POLE =====\n');
zc = eig(D.Ad - D.Bd*D.K);
zo = eig(D.Ad - D.L*D.C);
cetak_pole('Open-loop       ', eig(D.Ad), T);
cetak_pole('Controller Ad-BdK', zc, T);
cetak_pole('Observer  Ad-LC  ', zo, T);
fprintf('Rasio kecepatan observer / controller (|Re s| min): %.2f\n', ...
    min(abs(real(log(zo)/T)))/min(abs(real(log(zc)/T))));
fprintf('L = %s\n', mat2str(D.L, 5));
fprintf('Polinomial karakteristik det(zI - (Ad-BdK)) : %s\n', mat2str(real(poly(D.Ad - D.Bd*D.K)), 5));
fprintf('Polinomial karakteristik det(zI - (Ad-LC))  : %s\n', mat2str(real(poly(D.Ad - D.L*D.C)), 5));
H.L = D.L; H.pole_ctrl = zc.'; H.pole_obs = zo.';

%% 3 & 4. Matriks loop orde 8 dan separation principle
fprintf('\n===== 3-4. LOOP TERTUTUP ORDE 8 DAN SEPARATION PRINCIPLE =====\n');
[A1, A2, A2e] = pendulum.matriks_loop(D);
z1 = eig(A1); z2 = eig(A2);
fprintf('C1 (plant + EMA)      : |z| maks %.4f  -> %s\n', max(abs(z1)), stabil(z1));
fprintf('C2 (plant + observer) : |z| maks %.4f  -> %s\n', max(abs(z2)), stabil(z2));
gabung = [zc; zo];
selisih = maks_selisih(z2, gabung);
fprintf('Selisih eig(A2) vs eig(Ad-BdK) U eig(Ad-LC): %.2e\n', selisih);
fprintf('Blok kiri bawah A2 dalam koordinat [x; e]  : %.2e (harus 0)\n', norm(A2e(5:8, 1:4)));
if max(abs(z1)) >= 1 || max(abs(z2)) >= 1
    error('Desain tidak stabil. Ubah Q/R, alpha, atau pole observer.');
end
H.zmaks_C1 = max(abs(z1)); H.zmaks_C2 = max(abs(z2)); H.separation_selisih = selisih;

%% 5. Error estimasi linear
fprintf('\n===== 5. ERROR ESTIMASI LINEAR (xh(0) = 0, x(0) = [0 0 5deg 0]) =====\n');
N = round(1/T);
x = [0; 0; deg2rad(5); 0]; xh = zeros(4, 1);
E = zeros(N, 4); Xs = zeros(N, 4);
for k = 1:N
    E(k, :) = (x - xh)'; Xs(k, :) = x';
    u = -D.K*xh;
    xh = D.Ad*xh + D.Bd*u + D.L*(D.C*x - D.C*xh);
    x = D.Ad*x + D.Bd*u;
end
k2 = find(max(abs(E)./max(abs(E), [], 1), [], 2) > 0.02, 1, 'last');
fprintf('Error semua state < 2%% dari puncaknya setelah %d sampel (%.0f ms)\n', k2, 1e3*k2*T);
H.t_konvergen_linear = k2*T;
t = (0:N-1)'*T;
g1 = figure('Visible', 'off', 'Position', [50 50 900 600]);
nama = {'e_x (mm)', 'e_v (mm/s)', 'e_\phi (deg)', 'e_{d\phi} (deg/s)'};
skala = [1e3 1e3 180/pi 180/pi];
for i = 1:4
    subplot(2, 2, i); stairs(t, skala(i)*E(:, i)); grid on; ylabel(nama{i}); xlabel('Time (s)');
end
sgtitle([judul(sumber) ' - linear estimation error, \^x(0) \neq x(0)']);
pendulum.simpan_gambar(g1, folder, 'observer_error_linear');

%% 6. Error estimasi nonlinear (kuantisasi encoder + noise baca)
fprintf('\n===== 6. SIMULASI NONLINEAR C2: xh(0) = 0, phi(0) = 3 deg, noise 1 count, sentilan 0.5 rad/s =====\n');
kosong = struct('A', 0, 'kp', 0, 'lead', 0, 'tangkap', 0, 'zona', 0);
op = struct('z0', [0 0 deg2rad(3) 0], 'xh0', zeros(4, 1), 'noise', 1, 'rekam', true, ...
    'dorong', 0.5, 't_dorong', 2.5);
r2 = pendulum.simulasi(P, P, D, kosong, 2, op);
r1 = pendulum.simulasi(P, P, D, kosong, 1, rmfield(op, 'xh0'));
fprintf('C2: %s | C1: %s\n', r2.alasan, r1.alasan);
L2 = r2.log; L1 = r1.log;
benar = [L2(:, 2:3), pendulum.wrap(L2(:, 4) - pi), L2(:, 5)];
Eo = benar - L2(:, 11:14);
tt = L2(:, 1);
akhir = tt > 1 & tt < 2.4;                  % jendela tunak sebelum gangguan
fprintf('RMS error tunak observer: x %.3f mm, v %.2f mm/s, phi %.3f deg, dphi %.2f deg/s\n', ...
    1e3*rms(Eo(akhir, 1)), 1e3*rms(Eo(akhir, 2)), rad2deg(rms(Eo(akhir, 3))), rad2deg(rms(Eo(akhir, 4))));
b1 = [L1(:, 2:3), pendulum.wrap(L1(:, 4) - pi), L1(:, 5)];
a1 = L1(:, 1) > 1 & L1(:, 1) < 2.4;
fprintf('RMS error EMA (C1)      :                v %.2f mm/s,                dphi %.2f deg/s\n', ...
    1e3*rms(b1(a1, 2) - L1(a1, 9)), rad2deg(rms(b1(a1, 4) - L1(a1, 10))));
H.rms_obs = [1e3*rms(Eo(akhir, 2)), rad2deg(rms(Eo(akhir, 4)))];
H.rms_ema = [1e3*rms(b1(a1, 2) - L1(a1, 9)), rad2deg(rms(b1(a1, 4) - L1(a1, 10)))];

g2 = figure('Visible', 'off', 'Position', [50 50 1000 650]);
for i = 1:4
    subplot(2, 2, i); plot(tt, skala(i)*Eo(:, i)); grid on; ylabel(nama{i}); xlabel('Time (s)');
    xline(2.5, 'r:', 'disturbance');
end
sgtitle([judul(sumber) ' - C2 estimation error (nonlinear, quantized, \pm1 count noise)']);
pendulum.simpan_gambar(g2, folder, 'observer_error_nonlinear');

g3 = figure('Visible', 'off', 'Position', [50 50 1000 400]);
subplot(1, 2, 1); plot(L1(:, 1), 1e3*L1(:, 9), tt, 1e3*L2(:, 12), tt, 1e3*L2(:, 3), 'k'); grid on;
ylabel('v (mm/s)'); xlabel('Time (s)'); legend('EMA (C1)', 'Observer (C2)', 'True (C2 run)');
subplot(1, 2, 2); plot(L1(:, 1), rad2deg(L1(:, 10)), tt, rad2deg(L2(:, 14)), tt, rad2deg(L2(:, 5)), 'k'); grid on;
ylabel('d\phi/dt (deg/s)'); xlabel('Time (s)'); legend('EMA (C1)', 'Observer (C2)', 'True (C2 run)');
sgtitle([judul(sumber) ' - velocity estimate: EMA vs observer']);
pendulum.simpan_gambar(g3, folder, 'observer_vs_ema');

%% 7. Kompromi kecepatan observer vs noise
fprintf('\n===== 7. KECEPATAN OBSERVER vs NOISE (pole = kali x pole DOMINAN C1, tanpa batas) =====\n');
fprintf('Baris kali = 0 adalah desain yang sedang dipakai (%s).\n', D.metode_obs);
fprintf('%6s %10s %12s %14s %12s %10s\n', 'kali', '|z| maks', 'konv. (ms)', 'RMS e_dphi', 'pulih (rad/s)', 'u RMS');
kali = [0 2 3 4 6 10 15];
tabel = zeros(numel(kali), 6);
for j = 1:numel(kali)
    if kali(j) == 0
        Dj = D;
    else
        Dj = pendulum.rancang(P, struct('metode', 'pole', 'kali', kali(j), 'acuan', 'dominan', 'batas', inf));
    end
    Ae = Dj.Ad - Dj.L*Dj.C;
    e = [0; 0; deg2rad(5); 0]; n0 = norm(e); kk = 0;
    while norm(e) > 0.02*n0 && kk < 1000, e = Ae*e; kk = kk + 1; end
    rj = pendulum.simulasi(P, P, Dj, kosong, 2, struct('noise', 1, 'rekam', true, 'lama', 5));
    Lj = rj.log; a = Lj(:, 1) > 1;
    ed = rad2deg(rms(Lj(a, 5) - Lj(a, 14)));
    pulih = 0;
    for d = 0.2:0.2:3
        ra = pendulum.simulasi(P, P, Dj, kosong, 2, struct('dorong', d, 'noise', 1));
        rb = pendulum.simulasi(P, P, Dj, kosong, 2, struct('dorong', -d, 'noise', 1));
        if ~(ra.berhasil && rb.berhasil), break; end
        pulih = d;
    end
    tabel(j, :) = [kali(j), max(abs(eig(Ae))), 1e3*kk*T, ed, pulih, rj.u_rms];
    fprintf('%6.1f %10.4f %12.0f %11.2f d/s %12.1f %10.3f\n', tabel(j, :));
end
H.kompromi = array2table(tabel, 'VariableNames', ...
    {'kali', 'zmaks_obs', 'konvergen_ms', 'rms_e_dphi_deg_s', 'pulih_rad_s', 'u_rms'});
fprintf('Pilih pengali terkecil yang konvergen cukup cepat dengan noise rendah; catat alasannya.\n');

if ~isempty(folder)
    writetable(H.kompromi, fullfile(folder, 'observer_kompromi.csv'));
    f = fopen(fullfile(folder, 'analisis_observer.json'), 'w');
    fwrite(f, jsonencode(rmfield(H, 'kompromi'), 'PrettyPrint', true));
    fclose(f);
    fprintf('\nTersimpan di %s\n', folder);
end
end

function cetak_pole(nama, z, T)
s = log(z)/T;
fprintf('%s |z| = %s\n', nama, mat2str(sort(abs(z))', 4));
fprintf('%s  s  = %s\n', blanks(numel(nama)), mat2str(sort(s).', 4));
end

function s = stabil(z)
if max(abs(z)) < 1, s = 'STABIL'; else, s = 'TIDAK STABIL'; end
end

function d = maks_selisih(a, b)
% Pasangkan setiap eigenvalue a dengan yang terdekat di b (tanpa dipakai ulang).
d = 0; b = b(:);
for i = 1:numel(a)
    [m, j] = min(abs(b - a(i)));
    d = max(d, m); b(j) = [];
end
end

function s = judul(sumber)
if strcmp(sumber, 'contoh'), s = 'EXAMPLE DATA - NOT MEASURED'; else, s = 'Identified parameters'; end
end
