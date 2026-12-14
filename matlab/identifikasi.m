function P = identifikasi(folder)
% IDENTIFIKASI  Hitung parameter pendulum dari data mentah satu sesi lab_kalibrasi.
%   P = identifikasi('../data/2026-12-02_alat1')
%
% Hasil: <folder>/hasil/parameter.json dan grafik model vs data.
% Besaran tanpa data TIDAK diisi; namanya masuk ke P.belum_diukur.
% Tidak memerlukan toolbox tambahan.
%
% Konvensi: theta = 0 menggantung, +/-pi tegak.
%   d2theta = -w^2 sin(theta) - b dtheta - fp sign(dtheta) - c cos(theta) d2x
%   dv      = (V(|u|) sign(u) - v)/T(|u|)   saat motor menyala, u = duty (-1..1)
% V(d), T(d) = peta tak linear per arah (tabel motor_duty_*, motor_v_*, motor_tau_*), hasil
% fit setiap uji step. ub = duty saat cart mulai bergerak. Duty diambil dari log (duty timer
% sebenarnya).
%
% Model yang dipakai untuk desain adalah model dua arah (Lagrange), lihat pendulum.fisik:
% persamaan batang di atas sama persis dengan model itu (c = ml/Jp = w^2/g). Gaya motor pada
% cart = Mp (V - v)/T (pendulum.peta_motor), sehingga gesekan saat motor menyala sudah
% termasuk di peta.

P = struct('g', 9.81);
belum = {};
hasil = fullfile(folder, 'hasil');
if ~isfolder(hasil), mkdir(hasil); end

fprintf('\n===== IDENTIFIKASI: %s =====\n', folder);
f = fullfile(folder, 'konfig.json');
k = struct();
if isfile(f)
    k = jsondecode(fileread(f));
    if all(isfield(k, {'duty_level', 'pwm_hz'}))
        P.duty_level = k.duty_level;
        P.pwm_hz = k.pwm_hz;
        fprintf('PWM saat kalibrasi: %d Hz, %d tingkat duty\n', P.pwm_hz, P.duty_level);
    end
end
if ~isfield(P, 'duty_level'), belum{end+1} = 'duty_level (menu 1)'; end
[P, belum] = ukuran_fisik(P, belum, k);
[P, belum] = skala(P, belum, folder);
if ~all(isfield(P, {'rad_per_count', 'duty_level'}))
    fprintf(2, 'Skala sudut atau info PWM belum ada. Analisis lain tidak bisa dilanjutkan.\n');
    P = simpan(P, belum, hasil);
    return
end

% Urutan: ayunan (butuh skala sudut saja) -> kopling (memberi skala cart jika tidak ada
% data penggaris) -> semua yang butuh meter.
T = muat_indeks(folder);
S = T(strcmp(T.uji, 'step'), :);
[P, belum] = ayun(P, belum, folder, T(strcmp(T.uji, 'ayun'), :), hasil);
[P, belum] = kopling(P, belum, folder, S, hasil);
if ~isfield(P, 'm_per_count')
    belum{end+1} = 'm_per_count';
    fprintf(2, 'Skala cart belum ada (penggaris menu 3, atau kopling dari ayunan + step).\n');
    P = simpan(P, belum, hasil);
    return
end
[P, belum] = rel(P, belum, folder);
[P, belum] = deadzone(P, belum, folder, T(strcmp(T.uji, 'deadzone'), :), hasil);
[P, belum] = motor(P, belum, folder, S, hasil);
[P, belum] = berhenti(P, belum, folder, S);
model_fisik(P);
P = simpan(P, belum, hasil);
end

%% ======================= UKURAN FISIK (menu 11) =======================
function [P, belum] = ukuran_fisik(P, belum, k)
fprintf('\n--- Ukuran fisik (timbangan dan penggaris, menu 11) ---\n');
nama = {'massa_cart_kg', 'M_cart', 'massa cart M'; 'massa_batang_kg', 'm_batang', 'massa batang m'; ...
    'panjang_batang_m', 'L_batang', 'panjang batang dari poros L'; 'l_pm_m', 'l_pm', 'poros ke pusat massa l'};
for i = 1:size(nama, 1)
    if isfield(k, nama{i, 1})
        P.(nama{i, 2}) = k.(nama{i, 1});
        fprintf('%-30s = %.4f\n', nama{i, 3}, P.(nama{i, 2}));
    elseif ~strcmp(nama{i, 2}, 'L_batang')   % L hanya pembanding, tidak wajib
        belum{end+1} = sprintf('%s (menu 11)', nama{i, 2}); %#ok<AGROW>
        fprintf('%-30s : BELUM DIUKUR (menu 11)\n', nama{i, 3});
    end
end
end

function model_fisik(P)
% Tampilkan parameter model dua arah jika semua masukan sudah ada.
fprintf('\n--- Model dua arah (pendulum.fisik) ---\n');
try
    F = pendulum.fisik(P);
catch e
    fprintf('Belum bisa dihitung: %s\n', e.message);
    return
end
fprintf('Mp = M + m = %.4f kg (inersia rotor/pulley tidak terpisah, diuji lewat variasi)\n', F.Mp);
fprintf('Jp = m g l / w^2 = %.3e kg m^2', F.Jp);
if isfield(P, 'L_batang')
    Jr = F.m*P.L_batang^2/3;
    fprintf(' | batang seragam m L^2/3 = %.3e (selisih %.1f%%, pembanding saja)', Jr, 100*(F.Jp/Jr - 1));
end
fprintf('\nb_th = %.3e N m s, Tk = %.3e N m, b2 = %.3e N m s^2\n', F.b_th, F.Tk, F.b2);
for n = {'plus', 'minus'}
    d = P.(['motor_duty_' n{1}]); v = P.(['motor_v_' n{1}]); tau = P.(['motor_tau_' n{1}]);
    fprintf('Arah %-5s: gaya motor Mp (V - v)/T; percepatan awal V/T = %s m/s^2 pada duty %s\n', ...
        n{1}, mat2str((v(2:end)./tau(2:end))', 3), mat2str(d(2:end)', 3));
end
fprintf('Linear (rancangan, pendulum.muat_parameter): ku = %.3f N/(m/s), beq = %.3f N s/m\n', F.ku, F.beq);
fprintf('Coast: bx = %.3f N s/m, Fk_lepas = %.3f N\n', F.bx, F.Fk_lepas);
if isfield(P, 'c_ukur')
    fprintf('Kopling model ml/Jp = %.3f 1/m vs c ukur = %.3f 1/m (rasio %.3f)\n', F.c, P.c_ukur, P.c_ukur/F.c);
end
fprintf('Catatan: peta motor diukur dengan batang menggantung, jadi reaksi batang ikut di data step.\n');
end

%% ======================= SKALA ENCODER =======================
function [P, belum] = skala(P, belum, folder)
fprintf('\n--- Skala encoder ---\n');
f = fullfile(folder, 'titik_skala_x.csv');
if isfile(f)
    D = readtable(f);
    [k, sisa, pesan] = skala_cart(D.mm, D.cx);   % mm/count
    if isempty(pesan)
        P.m_per_count = k/1000;
        fprintf('Cart : %.4e m/count (%.2f count/mm), N=%d\n', k/1000, 1/k, height(D));
        fprintf('       sisa RMS %.2f mm, maksimum %.2f mm\n', sqrt(mean(sisa.^2)), max(abs(sisa)));
        if max(abs(sisa)) > 1
            fprintf(2, '       PERIKSA: sisa > 1 mm. Cek baca penggaris, selip/backlash sabuk, dan titik nol.\n');
        end
        if numel(unique(D.mm)) < 5
            fprintf(2, '       PERIKSA: baru %d posisi berbeda, minimal 5 yang tersebar.\n', numel(unique(D.mm)));
        end
    else
        fprintf(2, 'Cart : data penggaris TIDAK DIPAKAI, %s\n', pesan);
        fprintf(2, '       Skala cart akan dihitung dari kopling (jika datanya ada).\n');
    end
end
fk = fullfile(folder, 'konfig.json');
if isfile(fk), k = jsondecode(fileread(fk)); else, k = struct(); end
punyaSpek = all(isfield(k, {'spek_cart_ppr', 'spek_pulley_gigi', 'spek_pitch_mm'}));
if punyaSpek
    % Encoder x4 di pulley yang dililit belt: satu putaran = gigi*pitch mm gerak belt = gerak cart.
    mpc = k.spek_pulley_gigi*k.spek_pitch_mm/1000/(4*k.spek_cart_ppr);
    % Aturan tetap (keputusan tim 9 Des 2026): skala spesifikasi selalu dipakai.
    % Data penggaris (jika ada) dan kopling hanya pembanding.
    if isfield(P, 'm_per_count')
        fprintf('       pembanding: penggaris/spesifikasi = %.3f (penggaris TIDAK dipakai)\n', P.m_per_count/mpc);
    end
    P.m_per_count = mpc;
    P.m_per_count_sumber = 'spesifikasi';
    fprintf('Cart : dari spesifikasi, encoder %d P/R x4, pulley %dT x %g mm = %.4e m/count (%.2f count/mm)\n', ...
        k.spek_cart_ppr, k.spek_pulley_gigi, k.spek_pitch_mm, mpc, 1e-3/mpc);
    fprintf('       Kopling (c ukur vs w^2/g) menjadi pemeriksa.\n');
elseif ~isfield(P, 'm_per_count')
    fprintf('Cart : tanpa data penggaris/spesifikasi, skala dihitung dari kopling cart-batang (lihat bawah)\n');
end

f = fullfile(folder, 'titik_skala_sudut.csv');
fa = fullfile(folder, 'titik_putaran.csv');
fk = fullfile(folder, 'konfig.json');
if isfile(fk), kf = jsondecode(fileread(fk)); else, kf = struct(); end
diukur = true;
if isfile(f)
    k = skala_sudut(readtable(f));      % count/putaran
elseif isfile(fa)
    k = skala_sudut_auto(readtable(fa));
elseif isfield(kf, 'spek_pendulum_ppr')
    k = 4*kf.spek_pendulum_ppr;         % tanpa putaran tangan (auto_kalibrasi, C.CEK_SUDUT_TANGAN = false)
    diukur = false;
    fprintf('Sudut: dari spesifikasi, encoder %d P/R x4 = %d count/putaran (tidak diukur ulang)\n', ...
        kf.spek_pendulum_ppr, k);
else
    k = [];
    fprintf('Sudut: BELUM DIUKUR (auto_kalibrasi bagian 1 atau menu 4)\n');
end
if isempty(k)
    belum{end+1} = 'rad_per_count';
else
    P.rad_per_count = 2*pi/k;
    if diukur && isfield(kf, 'spek_pendulum_ppr')
        r = k/(4*kf.spek_pendulum_ppr);
        fprintf('Sudut: ukur %.1f count/putaran vs spesifikasi %d x4 = %d (rasio %.4f)\n', ...
            k, kf.spek_pendulum_ppr, 4*kf.spek_pendulum_ppr, r);
        if abs(r - 1) > 0.01
            fprintf(2, '       PERIKSA: selisih > 1%%. Cek putaran tangan, kabel encoder, dan transisi ilegal.\n');
        end
    end
end
end

function [k, sisa, pesan] = skala_cart(mm, cx)
% Garis mm = k*cx + x0. Pemeriksaan yang sama ada di matlab/lab_kalibrasi.m (cek_skala_x).
k = NaN; sisa = []; pesan = '';
if any(~isfinite([mm; cx]))
    pesan = 'ada nilai yang kosong atau bukan angka';
elseif numel(mm) < 2 || max(mm) == min(mm)
    pesan = 'butuh minimal 2 posisi penggaris yang berbeda';
elseif max(cx) == min(cx)
    pesan = sprintf(['count cart tidak berubah (selalu %d), padahal angka penggaris %g-%g mm. ' ...
        'Cek apakah cart digeser, lalu cek encoder cart dan kabelnya'], cx(1), min(mm), max(mm));
else
    dc = cx - mean(cx); dm = mm - mean(mm);
    k = (dc'*dm) / (dc'*dc);
    sisa = dm - k*dc;
    if k <= 0
        pesan = 'count tidak bertambah saat angka penggaris membesar. Cek salah ketik, arah penggaris (membesar ke B), dan menu 1';
    elseif max(abs(sisa)) > max(1, 0.05*(max(mm) - min(mm)))
        pesan = sprintf(['data tidak membentuk satu garis (sisa maksimum %.1f mm). ' ...
            'Cek angka penggaris, selip, encoder, dan apakah penggaris atau titik nol berubah'], max(abs(sisa)));
    end
end
end

function k = skala_sudut(D)
% Setiap percobaan diperiksa sendiri; yang gagal tidak dihitung. k = [] jika belum ada yang layak.
k = [];
if ~ismember('percobaan', D.Properties.VariableNames)
    % Format lama: lab_kalibrasi selalu menulis 5 baris untuk setiap percobaan.
    D.percobaan = ceil((1:height(D))'/5);
    fprintf('Sudut: format lama, setiap 5 baris dibaca sebagai 1 percobaan\n');
end
kp = []; p = []; ct = [];
for no = unique(D.percobaan)'
    E = D(D.percobaan == no, :);
    [ki, pesan] = cek_putaran(E.putaran, E.ct);
    if ~isempty(pesan)
        fprintf(2, 'Sudut: percobaan %d TIDAK DIPAKAI, %s\n', no, pesan);
        continue
    end
    fprintf('Sudut: percobaan %d layak, %.1f count/putaran\n', no, ki);
    kp(end+1) = ki; p = [p; E.putaran]; ct = [ct; E.ct]; %#ok<AGROW>
end
if isempty(kp)
    fprintf(2, 'Sudut: BELUM ADA PERCOBAAN YANG LAYAK, ulangi menu 4\n');
    return
end
if max(kp) - min(kp) > 0.02*mean(kp)
    fprintf(2, 'Sudut: hasil antar percobaan berbeda > 2%%, jadi TIDAK DIPAKAI.\n');
    fprintf(2, '       Cek jumlah putaran, lalu ulangi menu 4 di sesi baru.\n');
    return
end
k = (p'*ct) / (p'*p);                   % garis lurus melalui nol
fprintf('Sudut: %.4e rad/count = %.1f count/putaran (N=%d percobaan), sisa maks %.1f count\n', ...
    2*pi/k, k, numel(kp), max(abs(ct - k*p)));
if isscalar(kp)
    fprintf(2, '       PERIKSA: baru 1 percobaan layak. Ambil minimal 2 dan cocokkan dengan label encoder.\n');
end
end

function k = skala_sudut_auto(D)
% Satu putaran penuh dari posisi menggantung diam, lalu balik. Pemeriksaan sama dengan auto_kalibrasi.
k = [];
kp = [];
for i = 1:height(D)
    k1 = abs(D.ct_putar(i) - D.ct_awal(i));
    k2 = abs(D.ct_putar(i) - D.ct_balik(i));
    if min(k1, k2) < 40 || abs(k1 - k2) > 0.02*max(k1, k2) || ...
            abs(D.ct_balik(i) - D.ct_awal(i)) > 0.03*k1
        fprintf(2, 'Sudut: percobaan %d TIDAK DIPAKAI (%d, %d, %d count)\n', i, ...
            D.ct_awal(i), D.ct_putar(i), D.ct_balik(i));
        continue
    end
    kp(end+1) = (k1 + k2)/2; %#ok<AGROW>
end
if isempty(kp)
    fprintf(2, 'Sudut: BELUM ADA PERCOBAAN YANG LAYAK\n');
    return
end
k = mean(kp);
fprintf('Sudut: %.4e rad/count = %.1f count/putaran (satu putaran penuh, N=%d)\n', 2*pi/k, k, numel(kp));
end

function [k, pesan] = cek_putaran(p, ct)
% Pemeriksaan yang sama ada di matlab/lab_kalibrasi.m (cek_putaran). Samakan jika diubah.
TOL = 0.05;                             % batas error tiap langkah (putaran)
k = NaN; pesan = '';
if numel(p) ~= 5 || p(2) <= 0 || ~isequal(p(:)', [0 1 0 -1 0]*p(2))
    pesan = 'langkah belum lengkap';
    return
end
k = (ct(2) - ct(4)) / (2*p(2));
if k <= 0
    pesan = 'count tidak bertambah ke arah + (cek arah putar dan menu 1)';
    return
end
if any(abs(ct - k*p) > TOL*k)
    pesan = sprintf('count antar langkah tidak cocok (%s)', strjoin(compose('%d', ct(:)'), ', '));
end
end

%% ======================= REL =======================
function [P, belum] = rel(P, belum, folder)
fprintf('\n--- Rel ---\n');
f = fullfile(folder, 'titik_rel.csv');
if ~isfile(f)
    belum{end+1} = 'rel';
    fprintf('BELUM DIUKUR (menu 2)\n');
    return
end
D = readtable(f, 'TextType', 'char');
ambil = @(n) D.cx(find(strcmp(D.nama, n), 1, 'last')) * P.m_per_count;  % ukuran terbaru
P.x_min = ambil('aman_A');
P.x_max = ambil('aman_B');
P.x_ref = (P.x_min + P.x_max)/2;
f = fullfile(folder, 'titik_cek_nol.csv');
if any(strcmp(D.nama, 'ujung_B'))                 % menu 2 (manual)
    P.panjang_rel = ambil('ujung_B');
    fprintf('Total %.1f mm, daerah aman %.1f..%.1f mm (+/-%.1f mm dari tengah)\n', ...
        1e3*[P.panjang_rel, P.x_min, P.x_max, (P.x_max-P.x_min)/2]);
elseif any(strcmp(D.nama, 'tengah'))              % auto_kalibrasi, REL_MANUAL (sejak 9 Des): tengah +/- X cm
    fprintf('Daerah aman: tengah %.1f mm dari ujung A, batas %.1f..%.1f mm (+/-%.1f mm dari tengah)\n', ...
        1e3*[ambil('tengah'), P.x_min, P.x_max, (P.x_max-P.x_min)/2]);
elseif any(strcmp(D.nama, 'tanda_A'))             % sesi 9 Des pagi: dua tanda +/-X cm (cara lama)
    fprintf('Daerah aman dari tanda: %.1f..%.1f mm (+/-%.1f mm dari tengah)\n', ...
        1e3*[P.x_min, P.x_max, (P.x_max-P.x_min)/2]);
    fprintf('Pengulangan tanda A: %.2f dan %.2f mm\n', 1e3*ambil('tanda_A'), 1e3*ambil('tanda_A_ulang'));
    f2 = fullfile(folder, 'konfig.json');
    if isfile(f2), k = jsondecode(fileread(f2)); else, k = struct(); end
    if isfield(k, 'rel_manual_x_cm')
        n = D.cx(find(strcmp(D.nama, 'aman_B'), 1, 'last')) - D.cx(find(strcmp(D.nama, 'aman_A'), 1, 'last'));
        P.m_per_count_tanda = 2*k.rel_manual_x_cm/100/n;
        r = P.m_per_count/P.m_per_count_tanda;
        fprintf('Skala dari tanda (2X = %.1f cm): %.4e m/count; skala yang dipakai: %.4e m/count (rasio %.3f)\n', ...
            2*k.rel_manual_x_cm, P.m_per_count_tanda, P.m_per_count, r);
        if isfield(P, 'm_per_count_sumber')
            % Spesifikasi: 1 gigi pulley = 5%, jadi batas 5% menangkap jumlah gigi yang salah.
            % Kopling: sebaran c lebih besar, batas 10% (sama dengan pemeriksaan c).
            if strcmp(P.m_per_count_sumber, 'spesifikasi'), tol = 0.05; else, tol = 0.10; end
            if abs(r - 1) > tol
                fprintf(2, ['PERIKSA: skala %s dan skala tanda berbeda > %.0f%%. Cek jarak tanda (diukur dari\n' ...
                    'bagian cart yang sama), jumlah gigi pulley encoder, selip/loncat gigi sabuk sebelum desain.\n'], ...
                    P.m_per_count_sumber, 100*tol);
            else
                fprintf('Skala %s cocok dengan jarak tanda (< %.0f%%).\n', P.m_per_count_sumber, 100*tol);
            end
        end
    end
else                                             % auto_kalibrasi: ujung fisik B tidak disentuh
    bA = ambil('berat_A'); bB = ambil('berat_B');
    fprintf('Ujung rel (cart macet) %.1f..%.1f mm dari titik nol, daerah aman %.1f..%.1f mm (+/-%.1f mm dari tengah)\n', ...
        1e3*[bA, bB, P.x_min, P.x_max, (P.x_max-P.x_min)/2]);
    fprintf('Pengulangan ujung A: %.2f dan %.2f mm\n', 1e3*bA, 1e3*ambil('berat_A_ulang'));
    if isfield(P, 'm_per_count_sumber') && strcmp(P.m_per_count_sumber, 'kopling')
        fprintf(['Skala cart dari kopling. Pemeriksa opsional: geser cart dengan tangan sejauh yang\n' ...
            'terbaca di penggaris dan bandingkan dengan count x %.4e m/count (atau menu 3 lab_kalibrasi).\n'], ...
            P.m_per_count);
    end
end
nol = D.cx(strcmp(D.nama, 'nol_ulang')) * P.m_per_count;
if ~isempty(nol)
    fprintf('Pengulangan nol: %.2f s.d. %.2f mm\n', 1e3*min(nol), 1e3*max(nol));
end
if isfile(f)
    c = readtable(f);
    fprintf('Nol sesudah uji motor: %s mm (bandingkan dengan sebaran di atas)\n', ...
        strjoin(compose('%.2f', 1e3*c.cx*P.m_per_count), ', '));
end
end

%% ======================= AYUNAN BEBAS =======================
function [P, belum] = ayun(P, belum, folder, T, hasil)
fprintf('\n--- Ayunan bebas ---\n');
W = []; gbr = figure('Visible', 'off', 'Position', [50 50 900 600]);
R = struct('t', {}, 'y', {}, 'q', {}, 'A0', {}, 'nama', {});
% Batas gerak cart selama ayunan bebas: 0,5 mm jika skala cart sudah ada (penggaris),
% selain itu 0,5% panjang daerah aman (skala cart dari kopling baru dihitung sesudah ini).
batasGeser = NaN;
if isfield(P, 'm_per_count')
    batasGeser = 0.5e-3/P.m_per_count;
elseif isfile(fullfile(folder, 'titik_rel.csv'))
    R = readtable(fullfile(folder, 'titik_rel.csv'), 'TextType', 'char');
    ambil = @(n) R.cx(find(strcmp(R.nama, n), 1, 'last'));
    batasGeser = 0.005*(ambil('aman_B') - ambil('aman_A'));
end
for i = 1:height(T)
    L = muat_log(folder, T.berkas{i});
    % Data PUMP (auto_kalibrasi): hanya bagian sesudah cart direm yang merupakan ayunan bebas.
    bebas = any(L.fase == 2);
    if bebas
        g = L.fase == 2;
        L = struct('t', L.t(g), 'fase', L.fase(g), 'cx', L.cx(g), 'ct', L.ct(g), 'duty', L.duty(g));
        % Awal fase 2 cart masih mengerem dari kecepatan pompa (9 Des: ~30-60 count dalam 0,5 s).
        % Ayunan bebas dihitung mulai saat cx terakhir berubah di awal rekaman.
        j = find(L.cx ~= L.cx(end), 1, 'last');
        if ~isempty(j) && j < numel(L.t) && L.t(j) - L.t(1) < 2
            fprintf('%s: %.2f s awal dibuang (cart masih mengerem, bergeser %d count)\n', ...
                T.berkas{i}, L.t(j+1) - L.t(1), max(L.cx(1:j+1)) - min(L.cx(1:j+1)));
            k = j+1:numel(L.t);
            L = struct('t', L.t(k), 'fase', L.fase(k), 'cx', L.cx(k), 'ct', L.ct(k), 'duty', L.duty(k));
        end
    end
    geser = max(L.cx) - min(L.cx);
    if geser > batasGeser
        fprintf('%s: DILEWATI, cart bergeser %d count (klem/rem kurang kuat)\n', T.berkas{i}, geser);
        continue
    end
    th = L.ct * P.rad_per_count;
    [t, y, periode, pesan] = potong_ayun(L.t, th, bebas);
    if isempty(t)
        fprintf('%s: DILEWATI, %s\n', T.berkas{i}, pesan);
        continue
    end
    if ~isempty(pesan), fprintf('%s: CATATAN, %s\n', T.berkas{i}, pesan); end

    % Tebakan awal: omega dari periode, redaman dari penurunan puncak
    w0 = 2*pi/mean(periode);
    dt = t(2) - t(1);
    nT = round(mean(periode)/dt);
    A1 = max(abs(y(1:nT)));
    A2 = max(abs(y(end-nT+1:end)));
    b0 = max(2*log(A1/A2)/(t(end) - t(1)), 0.01);
    dy0 = (y(6) - y(1)) / (5*dt);
    sk = [w0, b0, 0.05, A1, w0*A1, 0.01];
    p0 = [1, 1, 0.2, y(1)/sk(4), dy0/sk(5), 0];
    biaya = @(p) mean((sim_ayun(abs_p(p).*sk, t) - y).^2);
    opt = optimset('MaxFunEvals', 4000, 'MaxIter', 4000, 'TolX', 1e-5, 'TolFun', 1e-12);
    q = abs_p(fminsearch(biaya, p0, opt)) .* sk;
    ym = sim_ayun(q, t);
    rmse = rad2deg(sqrt(mean((ym - y).^2)));
    W(end+1, :) = [q(1:3), rmse]; %#ok<AGROW>
    % Kondisi awal untuk model bersama (redaman_amplitudo). Pada ayunan besar, kondisi awal
    % dari model tanpa b2 bias, jadi ayunan > 20 deg difit ulang dengan b2 bebas.
    ic = q(4:6);
    if A1 > deg2rad(20)
        sk7 = [sk(1:3), 0.05, sk(4:6)];
        b7 = @(p) mean((sim_ayun([abs(p(1:4)), p(5:7)].*sk7, t) - y).^2);
        p7 = fminsearch(b7, [q(1:3)./sk(1:3), 0.3, q(4:6)./sk(4:6)], opt);
        q7 = [abs(p7(1:4)), p7(5:7)].*sk7;
        ic = q7(5:7);
    end
    R(end+1) = struct('t', t, 'y', y, 'q', [q(1:3), ic], 'A0', A1, 'nama', T.berkas{i}); %#ok<AGROW>
    fprintf('%s: A0=%.1f deg, w=%.4f rad/s, b=%.4f 1/s, fp=%.4f rad/s^2, RMSE=%.3f deg\n', ...
        T.berkas{i}, rad2deg(A1), q(1:3), rmse);
    fprintf('    periode tiap siklus (s): %s\n', strjoin(compose('%.4f', periode), ' '));
    if std(periode) > 0.02*mean(periode)
        fprintf(2, '    PERIKSA: periode antar siklus tidak konsisten (> 2%%).\n');
    end
    subplot(max(height(T), 1), 1, i);
    plot(t, rad2deg(y), 'b', t, rad2deg(ym), 'r--'); grid on; ylabel('\theta (deg)');
    title(sprintf('Free-swing test %d', T.ulangan(i)));
end
if isempty(W)
    belum = [belum, {'omega', 'b_theta'}];
    fprintf('BELUM ADA DATA YANG LAYAK (menu 5)\n');
    close(gbr);
    return
end
legend('Measured', 'Model'); xlabel('Time (s)');
pendulum.simpan_gambar(gbr, hasil, 'ayun');

P.omega = mean(W(:,1));
P.b_theta = mean(W(:,2));
P.fp_theta = mean(W(:,3));
P.b2_theta = 0;
P = redaman_amplitudo(P, R);
P.c_teori = P.omega^2 / P.g;
fprintf('HASIL: w = %.4f +/- %.4f rad/s (N=%d), periode sudut kecil %.4f s\n', ...
    P.omega, std(W(:,1)), size(W,1), 2*pi/P.omega);
fprintf('       b = %.4f 1/s, fp = %.4f rad/s^2, c = w^2/g = %.4f 1/m\n', P.b_theta, P.fp_theta, P.c_teori);
if isfield(P, 'L_batang')   % panjang dari poros, hasil ukur menu 11
    Lb = P.L_batang;
    fprintf('       Pembanding batang seragam %.3f m: T = %.4f s, selisih %.1f%% (bukan acuan)\n', ...
        Lb, 2*pi*sqrt(2*Lb/(3*P.g)), 100*(sqrt(1.5*P.g/Lb)/P.omega - 1));
end
f = fullfile(folder, 'titik_nol_sudut.csv');
if isfile(f)
    n = rad2deg(readtable(f).ct * P.rad_per_count);
    P.nol_sudut_sebaran_deg = max(n) - min(n);
    fprintf('       Posisi diam setelah ayunan: %.2f s.d. %.2f deg\n', min(n), max(n));
end
end

function P = redaman_amplitudo(P, R)
% Redaman yang bergantung amplitudo (amandemen rev3.0 T6): satu model untuk semua ayunan,
%   th'' = -w^2 sin th - b th' - fp sgn(th') - b2 th'|th'|,
% omega tetap (dari periode) dan kondisi awal tiap ayunan dari fit per ayunan.
% b2 hanya dipakai bila AIC jauh lebih kecil (> 10); jika tidak, b2 = 0.
A0 = [R.A0];
if numel(R) < 3 || max(A0) < deg2rad(20) || max(A0) < 2*min(A0)
    fprintf(['       Redaman vs amplitudo: TIDAK DIUJI (perlu >= 3 ayunan, amplitudo terbesar >= 20 deg\n' ...
        '       dan >= 2x terkecil). b, fp di atas hanya berlaku sekitar %.0f-%.0f deg.\n'], ...
        rad2deg(min(A0)), rad2deg(max(A0)));
    P.amplitudo_uji_deg = rad2deg([min(A0) max(A0)]);
    return
end
opt = optimset('MaxFunEvals', 1500, 'MaxIter', 1500, 'TolX', 1e-5, 'TolFun', 1e-12);
sk = [P.b_theta + 0.01, P.fp_theta + 0.01, 0.05];
N = sum(arrayfun(@(r) numel(r.y), R));
sse = @(b) sum(arrayfun(@(r) sum((sim_ayun([P.omega, b, r.q(4:6)], r.t) - r.y).^2), R));
[q2, e2] = fminsearch(@(p) sse([abs(p(1:2)).*sk(1:2), 0]), [1 1], opt);
e3 = inf;
for awal = [abs(q2) 0.3; 0.3 0.3 3; 0.1 0.1 10]'     % multi-start: b dan b2 saling menukar
    [q, e] = fminsearch(@(p) sse(abs(p).*sk), awal', opt);
    if e < e3, e3 = e; q3 = q; end
end
b2m = [abs(q2).*sk(1:2), 0];
b3m = abs(q3).*sk;
aic2 = N*log(e2/N) + 2*2;
aic3 = N*log(e3/N) + 2*3;
% Sampel berurutan saling berkorelasi, jadi AIC saja terlalu mudah memilih b2.
% Syarat tambahan: b2 harus menurunkan SSE minimal 10%.
pakai = aic2 - aic3 > 10 && e3 < 0.9*e2;
if pakai, m = b3m; else, m = b2m; end
fprintf(['       Model semua amplitudo (%.0f-%.0f deg): b=%.4f, fp=%.4f, b2=%.4f; AIC tanpa b2 %.0f, ' ...
    'dengan b2 %.0f, SSE turun %.0f%%\n'], rad2deg(min(A0)), rad2deg(max(A0)), b3m, aic2, aic3, 100*(1 - e3/e2));
fprintf('       RMSE per ayunan (model bersama): %s deg\n', strjoin(arrayfun(@(r) sprintf('%.0f deg: %.3f', ...
    rad2deg(r.A0), rad2deg(sqrt(mean((sim_ayun([P.omega, m, r.q(4:6)], r.t) - r.y).^2)))), R, ...
    'UniformOutput', false), ', '));
if pakai
    fprintf('       b2 DIPAKAI: redaman bergantung amplitudo.\n');
else
    fprintf('       b2 tidak signifikan (b2 = 0): b=%.4f, fp=%.4f untuk semua amplitudo.\n', m(1:2));
end
% Nilai dari model bersama menggantikan rata-rata per ayunan, karena mencakup semua amplitudo.
P.b_theta = m(1); P.fp_theta = m(2); P.b2_theta = m(3);
P.amplitudo_uji_deg = rad2deg([min(A0) max(A0)]);
end

function p = abs_p(p)
p(1:3) = abs(p(1:3));  % omega, redaman, dan gesekan tidak boleh negatif
end

function [t, y, periode, pesan] = potong_ayun(t0, th0, bebas)
% Buang bagian saat batang masih dipegang, ditambah setengah ayunan pertama.
% bebas = true: data sudah dimulai saat batang bebas (PUMP), tidak ada bagian dipegang.
t = []; y = []; periode = []; pesan = '';
dt = 0.004;
tg = (t0(1):dt:t0(end))';
th = interp1(t0, th0, tg);
n = round(0.4/dt);
rentang = movmax(th, [0 n]) - movmin(th, [0 n]);
pegang = find(rentang < deg2rad(1) & abs(th) > deg2rad(4), 1, 'last');
if bebas
    pegang = 1;
elseif isempty(pegang)
    pegang = 1;
    pesan = 'saat batang ditahan tidak terdeteksi; periksa awal rekaman pada grafik';
else
    pegang = min(pegang + n, numel(th));
end
tengah = 0;  % theta = 0 ditetapkan saat batang diam
s = sign(th - tengah);
s(s == 0) = 1;
nol = find(diff(s) ~= 0);
nol = nol(nol > pegang);
if numel(nol) < 9
    pesan = 'kurang dari 4 siklus setelah batang dilepas';
    return
end
tz = tg(nol) + dt * (tengah - th(nol)) ./ (th(nol+1) - th(nol));
akhir = numel(nol);
for k = 2:numel(nol)-1                       % berhenti saat amplitudo < 1,5 derajat
    if max(abs(th(nol(k):nol(k+1)))) < deg2rad(1.5), akhir = k; break; end
end
akhir = min(akhir, 2 + 2*12);                % maksimum 12 siklus
if akhir < 8
    pesan = 'amplitudo terlalu cepat kecil (kurang dari 3 siklus)';
    return
end
idx = nol(2):nol(akhir);
amp = max(abs(th(idx)));
if amp > deg2rad(70)
    pesan = sprintf('amplitudo awal %.0f deg (di atas rentang uji 10-60 deg)', rad2deg(amp));
end
t = tg(idx) - tg(idx(1));
y = th(idx);
periode = tz(4:2:akhir) - tz(2:2:akhir-2);
end

function y = sim_ayun(p, t)
% p = [omega b fp theta0 dtheta0 offset] atau [omega b fp b2 theta0 dtheta0 offset]
if numel(p) == 6, p = [p(1:3), 0, p(4:6)]; end
h = t(2) - t(1);
w2 = p(1)^2; b = p(2); fp = p(3); b2 = p(4);
a = p(5) - p(7);
d = p(6);
f = @(a, d) -w2*sin(a) - b*d - fp*tanh(d/0.02) - b2*d*abs(d);
y = zeros(size(t));
for k = 1:numel(t)
    y(k) = a;
    a1 = d;            d1 = f(a, d);
    a2 = d + h/2*d1;   d2 = f(a + h/2*a1, a2);
    a3 = d + h/2*d2;   d3 = f(a + h/2*a2, a3);
    a4 = d + h*d3;     d4 = f(a + h*a3, a4);
    a = a + h/6*(a1 + 2*a2 + 2*a3 + a4);
    d = d + h/6*(d1 + 2*d2 + 2*d3 + d4);
end
y = y + p(7);
end

%% ======================= DEADZONE (AMBANG MULAI BERGERAK) =======================
function [P, belum] = deadzone(P, belum, folder, T, hasil)
fprintf('\n--- Deadzone u_b: duty saat cart MULAI bergerak ---\n');
AMBANG = 12;  % count; gerak lebih kecil bisa berasal dari backlash/sabuk
R = [];       % [arah, x, duty]
macet = 0;
for i = 1:height(T)
    L = muat_log(folder, T.berkas{i});
    g = L.fase == 1;
    if ~any(g), continue; end
    cx = L.cx(g); duty = abs(L.duty(g)); arah = T.arah(i);
    k = find(arah*(cx - cx(1)) >= AMBANG, 1);
    if strcmp(T.alasan{i}, 'TIDAK_BERGERAK') || isempty(k)
        macet = macet + 1;
        fprintf('  %s: TIDAK BERGERAK sampai duty %.3f di x = %.1f mm\n', ...
            T.berkas{i}, max(duty), 1e3*cx(1)*P.m_per_count);
        continue
    end
    R(end+1, :) = [arah, cx(1)*P.m_per_count, duty(max(k-1, 1))]; %#ok<AGROW>
end
if macet > 0
    fprintf(2, '  PERIKSA: %d uji tidak bergerak. Nilainya TIDAK masuk rata-rata, jadi hasil bisa terlalu kecil.\n', macet);
    fprintf(2, '  Perbaiki mekanik atau persempit daerah aman, lalu ulangi.\n');
end
if isempty(R)
    belum{end+1} = 'deadzone_mulai';
    fprintf('BELUM DIUKUR (menu 7)\n');
    return
end
gbr = figure('Visible', 'off'); hold on; grid on;
for arah = [1 -1]
    D = R(R(:,1) == arah, :);
    if isempty(D), continue; end
    nama = nama_arah(arah);
    u = D(:,3);
    % Kelompokkan uji per posisi (auto_kalibrasi: tengah + beberapa posisi di daerah aman).
    [x, urut] = sort(D(:,2)); us = u(urut);
    grup = cumsum([1; diff(x) > 0.01]);          % posisi berjarak > 10 mm = kelompok baru
    xg = accumarray(grup, x, [], @mean);
    ug = accumarray(grup, us, [], @mean);
    ng = accumarray(grup, 1);
    % Rata-rata per posisi diberi bobot sama: posisi dengan ulangan lebih banyak tidak mendominasi.
    P.(['ub_' nama]) = mean(ug);
    P.(['ub_maks_' nama]) = max(ug);
    fprintf('Arah %s: u_b = %.3f (rata-rata %d posisi), terbesar %.3f, rentang data %.3f-%.3f (N=%d)\n', ...
        nama, mean(ug), numel(ug), max(ug), min(u), max(u), numel(u));
    for j = 1:numel(xg)
        fprintf('    x = %6.1f mm: u_b = %.3f (N=%d)\n', 1e3*xg(j), ug(j), ng(j));
    end
    h = plot(1e3*D(:,2), D(:,3), 'o', 'DisplayName', label_arah(arah));

    % Apakah bergantung posisi? Bandingkan memakai uji leave-one-out.
    if size(D,1) >= 8 && numel(xg) >= 3 && range_(D(:,2)) > 0.02
        e0 = loo(D(:,2), u, 0);
        e2 = loo(D(:,2), u, 2);
        % Perbedaan yang lebih kecil dari 1 tingkat duty tidak dianggap bermakna.
        if e0 > 1/P.duty_level && e2 < 0.9*e0
            p = polyfit(D(:,2), u, 2);
            P.(['ub_poli_' nama]) = p;           % u_b(x) = p(1) x^2 + p(2) x + p(3), x dalam m dari ujung A
            fprintf('  Bergantung posisi: model kuadrat menurunkan error %.0f%%. Disimpan ub_poli_%s.\n', ...
                100*(1-e2/e0), nama);
            xp = linspace(min(x), max(x), 50);
            plot(1e3*xp, polyval(p, xp), '-', 'Color', h.Color, 'HandleVisibility', 'off');
        else
            fprintf('  Belum ada bukti bergantung posisi (error konstan %.4f, kuadrat %.4f).\n', e0, e2);
        end
    else
        fprintf('  Data belum cukup untuk menguji pengaruh posisi (perlu >= 3 posisi, >= 8 uji).\n');
    end
end
if isfield(P, 'ub_maks_plus') && isfield(P, 'ub_maks_minus')
    fprintf(['  Kompensasi deadzone: ub_plus/ub_minus = rata-rata rel; ub_maks_* = titik terberat di\n' ...
        '  daerah aman (kompensasi sebesar ini bisa membuat cart meloncat di bagian yang ringan).\n']);
end
xlabel('Cart position from end A (mm)'); ylabel('Breakaway duty u_b'); legend('Location', 'best');
pendulum.simpan_gambar(gbr, hasil, 'deadzone');
end

function e = loo(x, y, n)
r = zeros(size(y));
s = (x - mean(x)) / std(x);
for i = 1:numel(y)
    j = true(size(y)); j(i) = false;
    r(i) = y(i) - polyval(polyfit(s(j), y(j), n), s(i));
end
e = sqrt(mean(r.^2));
end

function r = range_(x)
r = max(x) - min(x);
end

%% ======================= MOTOR =======================
% Peta tak linear (keputusan 9 Des 2026). Data alat2_04 menunjukkan kecepatan tunak tidak linear
% terhadap duty dan konstanta waktu naik bersama kecepatan (15 ms di duty 0,65 sampai 65 ms di
% duty 1). Satu set K, uc, tau hanya benar di satu titik kerja, jadi setiap step difit sendiri:
%   x(t) = V [s - T (1 - exp(-s/T))],  s = t - delay
% lalu disimpan sebagai tabel per arah: duty -> V (kecepatan tunak) dan duty -> T.
% Hanya fase percepatan yang dipakai: setelah kecepatan turun > 10% dari puncaknya, cart sedang
% melewati titik berat, dan perlambatan itu tidak bisa diwakili model orde satu.
function [P, belum] = motor(P, belum, folder, T, hasil)
fprintf('\n--- Motor: peta duty -> kecepatan tunak V dan konstanta waktu T (tiap step difit sendiri) ---\n');
fprintf('    x(t) = V [s - T (1 - exp(-s/T))], s = t - delay; hanya fase percepatan\n');
gbr = figure('Visible', 'off', 'Position', [50 50 1100 420]);
for arah = [1 -1]
    nama = nama_arah(arah);
    D = T(T.arah == arah, :);
    C = {};
    for i = 1:height(D)
        L = muat_log(folder, D.berkas{i});
        g = find(L.fase == 1);
        if numel(g) < 5, continue; end
        % sampel pertama fase GERAK direkam 1 periode setelah motor menyala
        awal = max(g(1)-1, 1);
        g = [awal; g]; %#ok<AGROW>
        t = L.t(g) - L.t(awal);
        x = arah*(L.cx(g) - L.cx(awal))*P.m_per_count;
        k = potong_percepatan(t, x);
        c = struct('t', t(1:k), 'x', x(1:k), 't_penuh', t, 'x_penuh', x, 'berkas', D.berkas{i}, ...
            ... % log hanya 4 desimal: kembalikan ke tingkat timer yang tepat
            'u', round(max(abs(L.duty(g)))*P.duty_level)/P.duty_level, 'ulangan', D.ulangan(i), ...
            'henti', D.henti{i}, 'x0', L.cx(awal)*P.m_per_count);
        if c.t(end) < 0.04
            fprintf('  %s: fase percepatan < 40 ms, tidak dipakai\n', c.berkas);
            continue
        end
        [c.p, c.rmse] = fit_step(c);
        C{end+1} = c; %#ok<AGROW>
    end
    if isempty(C)
        belum{end+1} = ['motor_' nama]; %#ok<AGROW>
        fprintf('Arah %s: BELUM ADA step yang bisa dipakai (menu 8)\n', nama);
        continue
    end
    duty = cellfun(@(c) c.u, C);
    lv = unique(duty);
    if numel(lv) < 2
        belum{end+1} = ['motor_' nama]; %#ok<AGROW>
        fprintf('Arah %s: BELUM BISA dihitung, perlu minimal 2 tingkat duty yang bergerak (menu 8)\n', nama);
        continue
    end
    % Ulangan terakhir tiap kelompok uji (duty, cara henti) hanya untuk validasi.
    uji = false(size(C));
    kel = findgroups(duty(:), cellfun(@(c) string(c.henti), C(:)));
    for k = 1:max(kel)
        j = find(kel == k);
        if numel(j) >= 2
            [~, m] = max(cellfun(@(c) c.ulangan, C(j)));
            uji(j(m)) = true;
        end
    end
    fprintf('Arah %s:\n', nama);
    for i = 1:numel(C)
        c = C{i};
        fprintf('  %s u=%.3f x0=%5.1f mm, %3.0f ms: V=%.3f m/s, T=%5.1f ms, delay=%4.1f ms, RMSE %.2f mm%s\n', ...
            c.berkas, c.u, 1e3*c.x0, 1e3*c.t(end), c.p(1), 1e3*c.p(2), 1e3*c.p(3), 1e3*c.rmse, ...
            pilih_teks(uji(i), ' [validasi]', ''));
    end
    % Tabel dari data latih: rata-rata per tingkat duty.
    latih = ~uji;
    lv = unique(duty(latih));
    V = arrayfun(@(d) mean(cellfun(@(c) c.p(1), C(latih & duty == d))), lv);
    Tm = arrayfun(@(d) mean(cellfun(@(c) c.p(2), C(latih & duty == d))), lv);
    dl = arrayfun(@(d) mean(cellfun(@(c) c.p(3), C(latih & duty == d))), lv);
    if numel(lv) < 2 || any(diff(V) <= 0)
        belum{end+1} = ['motor_' nama]; %#ok<AGROW>
        fprintf(2, ['  PERIKSA: V harus naik bersama duty (%s). Cek titik berat di jalur step,\n' ...
            '  lalu ulangi step di bagian rel yang lain.\n'], mat2str(V', 3));
        continue
    end
    % Titik nol peta (duty saat V = 0): ekstrapolasi garis dua tingkat terendah.
    d0 = lv(1) - V(1)*(lv(2) - lv(1))/(V(2) - V(1));
    if d0 < 0
        fprintf(2, '  PERIKSA: ekstrapolasi d0 = %.3f < 0, dipakai 0.\n', d0);
        d0 = 0;
    end
    tabel_d = [d0; lv(:)];
    tabel_v = [0; V(:)];
    tabel_t = [Tm(1); Tm(:)];
    fprintf('  Peta (latih, rata-rata per duty):\n');
    fprintf('    duty %s\n    V    %s m/s\n    T    %s ms\n', mat2str(tabel_d', 3), mat2str(tabel_v', 3), ...
        mat2str(1e3*tabel_t', 3));
    fprintf('  Titik nol peta d0 = %.3f (ekstrapolasi). Bandingkan: u_b rata-rata rel %.3f', d0, ...
        ambil(P, ['ub_' nama]));
    fprintf(' (deadzone bergantung posisi; step arah ini mulai di x0 = %s mm)\n', ...
        mat2str(unique(round(1e3*cellfun(@(c) c.x0, C))), 3));
    % Error model tabel pada setiap step (fase percepatan).
    e = cellfun(@(c) sqrt(mean((c.x - model_peta(c, tabel_d, tabel_v, tabel_t, interp1(lv, dl, ...
        min(max(c.u, lv(1)), lv(end))))).^2)), C);
    r1 = sqrt(mean(e(latih).^2));
    fprintf('  Model tabel: RMSE latih %.2f mm (%d step)', 1e3*r1, nnz(latih));
    if any(uji)
        r2 = sqrt(mean(e(uji).^2));
        fprintf(', validasi %.2f mm (%d step)\n', 1e3*r2, nnz(uji));
        P.(['validasi_rmse_mm_' nama]) = 1e3*r2;
        if r2 > 2*r1 && r2 > 1e-3, fprintf(2, '  PERIKSA: error validasi > 2x latih.\n'); end
    else
        fprintf('\n');
        fprintf(2, '  Belum ada data validasi: ulangi setiap duty minimal 2 kali.\n');
    end
    if max(duty) < 0.9
        fprintf('  Catatan: duty tertinggi yang diuji %.3f; firmware tidak akan melebihinya.\n', max(duty));
    end
    P.(['motor_duty_' nama]) = tabel_d;
    P.(['motor_v_' nama]) = tabel_v;
    P.(['motor_tau_' nama]) = tabel_t;
    P.(['motor_delay_' nama]) = mean(dl);
    % Simulasi dan firmware kendali tidak boleh memakai duty di atas yang teruji.
    P.(['duty_uji_' nama]) = max(duty);

    subplot(1, 3, 1 + (arah < 0)); hold on; grid on;
    for i = 1:numel(C)
        c = C{i};
        gaya = 'b'; if uji(i), gaya = 'g'; end
        plot(1e3*c.t_penuh, 1e3*c.x_penuh, ':', 'Color', [0.6 0.6 0.6]);
        plot(1e3*c.t, 1e3*c.x, gaya);
        plot(1e3*c.t, 1e3*model_peta(c, tabel_d, tabel_v, tabel_t, P.(['motor_delay_' nama])), 'r--');
    end
    title({label_arah(arah), 'Blue: fit, green: validation, red: map model'});
    xlabel('Time (ms)'); ylabel('Distance (mm)');
    subplot(1, 3, 3); hold on; grid on;
    plot(tabel_d, tabel_v, '-o', 'DisplayName', label_arah(arah));
end
subplot(1, 3, 3);
xlabel('Duty |u|'); ylabel('Steady velocity V (m/s)'); title('Duty-to-velocity map');
legend('Location', 'northwest');
pendulum.simpan_gambar(gbr, hasil, 'motor');
end

function k = potong_percepatan(t, x)
% Indeks terakhir fase percepatan: sebelum kecepatan (selisih 20 ms) turun > 10% dari puncaknya.
v = nan(size(x));
if numel(x) > 10
    v(6:end-5) = (x(11:end) - x(1:end-10))./(t(11:end) - t(1:end-10));
end
vp = cummax(v, 'omitnan');
k = find(v < 0.9*vp & t > 0.03, 1);
if isempty(k), k = numel(t); end
end

function [p, rmse] = fit_step(c)
% Fit satu step: p = [V T delay], T 2..300 ms, delay 0..30 ms.
model = @(q) q(1)*(max(c.t - q(3), 0) - q(2)*(1 - exp(-max(c.t - q(3), 0)/q(2))));
biaya = @(q) batas_step(q) + mean((model(q) - c.x).^2);
opt = optimset('MaxFunEvals', 4000, 'MaxIter', 4000, 'TolX', 1e-7, 'TolFun', 1e-14);
vakhir = (c.x(end) - c.x(max(end-10, 1)))/max(c.t(end) - c.t(max(end-10, 1)), 1e-3);
e = inf;
for T0 = [0.01 0.03 0.08]
    [q, ei] = fminsearch(biaya, [max(vakhir, 0.01), T0, 0.005], opt);
    if ei < e, e = ei; p = q; end
end
rmse = sqrt(mean((model(p) - c.x).^2));
end

function e = batas_step(q)
e = 0;
if q(1) <= 0 || q(2) < 0.002 || q(2) > 0.3 || q(3) < 0 || q(3) > 0.03, e = 1e3; end
end

function x = model_peta(c, D, V, T, delay)
% Posisi dari tabel peta pada duty step c (interpolasi linear, sama dengan pendulum.peta_motor).
v = interp1(D, V, min(max(c.u, D(1)), D(end)));
tau = interp1(D, T, min(max(c.u, D(1)), D(end)));
s = max(c.t - delay, 0);
x = v*(s - tau*(1 - exp(-s/tau)));
end

function v = ambil(P, n)
if isfield(P, n), v = P.(n); else, v = NaN; end
end

function s = pilih_teks(k, a, b)
if k, s = a; else, s = b; end
end

%% ======================= JARAK BERHENTI DAN GESEKAN =======================
function [P, belum] = berhenti(P, belum, folder, T)
fprintf('\n--- Jarak berhenti dan gesekan saat motor dilepas ---\n');
rem_ = []; lepas = {};
for i = 1:height(T)
    L = muat_log(folder, T.berkas{i});
    g = find(L.fase == 1);
    s = find(L.fase == 2);
    if numel(g) < 15 || numel(s) < 20, continue; end
    arah = T.arah(i);
    a = g(end-10:end);
    k = polyfit(L.t(a), arah*L.cx(a)*P.m_per_count, 1);
    v = k(1);
    x = arah*(L.cx(s) - L.cx(g(end)))*P.m_per_count;
    if v < 0.02, continue; end
    direm = strcmp(T.henti{i}, 'R') || strcmp(T.alasan{i}, 'BATAS_PREDIKSI');
    if direm
        rem_(end+1, :) = [v, max(x)]; %#ok<AGROW>
    else
        lepas{end+1} = struct('t', L.t(s) - L.t(g(end)), 'x', x, 'v', v); %#ok<AGROW>
    end
end

if isempty(rem_)
    belum{end+1} = 'tstop_ms';
    fprintf('Pengereman: BELUM DIUKUR (menu 8, akhiri dengan direm)\n');
else
    waktu = rem_(:,2) ./ rem_(:,1);
    P.jarak_rem_maks = max(rem_(:,2));
    P.waktu_rem_maks = max(waktu);
    % Faktor aman 1,5 + 20 ms untuk keterlambatan perkiraan kecepatan (jendela 20 ms).
    % Minimum 80 ms sebagai cadangan walaupun hasil ukurnya lebih kecil.
    P.tstop_ms = max(80, ceil(1e3*1.5*max(waktu) + 20));
    fprintf('Direm : jarak maks %.1f mm (v hingga %.2f m/s), jarak/v maks %.0f ms -> saran TSTOP %d ms\n', ...
        1e3*P.jarak_rem_maks, max(rem_(:,1)), 1e3*P.waktu_rem_maks, P.tstop_ms);
end

if numel(lepas) < 3
    belum{end+1} = 'fc_lepas';
    fprintf('Dilepas: BELUM CUKUP (menu 8, minimal 3 uji diakhiri coast)\n');
    return
end
% dv/dt = -fc - fv v sampai cart berhenti; v awal tiap uji ikut dicari.
% Sejak model peta (9 Des 2026) gesekan saat motor menyala sudah termasuk di peta V, jadi
% pembagian uc menjadi bagian gesekan dan driver (rho) tidak dipakai lagi.
opt = optimset('MaxFunEvals', 400, 'TolX', 1e-4, 'TolFun', 1e-10);
q = abs(fminsearch(@(q) biaya_lepas(abs(q), lepas), [2 3], opt));
P.fc_lepas = q(1);
P.fv_lepas = q(2);
lama = cellfun(@(c) c.t(find(diff(c.x) > 0, 1, 'last') + 1), lepas);
fprintf('Dilepas: fc=%.2f m/s^2, fv=%.2f 1/s, RMSE %.2f mm (N=%d, lama coast %.0f-%.0f ms)\n', q, ...
    1e3*sqrt(biaya_lepas(q, lepas)), numel(lepas), 1e3*min(lama), 1e3*max(lama));
end

function e = biaya_lepas(q, C)
e = 0; n = 0;
for i = 1:numel(C)
    c = C{i};
    f = @(v0) sum((model_lepas(v0, q, c.t) - c.x).^2);
    [~, ei] = fminbnd(f, 0.7*c.v, 1.3*c.v, optimset('TolX', 1e-4));
    e = e + ei; n = n + numel(c.t);
end
e = e/n;
end

function x = model_lepas(v0, q, t)
fc = q(1); fv = max(q(2), 1e-3);
th = log(1 + fv*v0/max(fc, 1e-6)) / fv;   % waktu sampai berhenti
s = min(t, th);
x = (v0 + fc/fv)*(1 - exp(-fv*s))/fv - fc/fv*s;
end

%% ======================= KOPLING CART -> BATANG =======================
function [P, belum] = kopling(P, belum, folder, T, hasil)
fprintf('\n--- Pengaruh percepatan cart terhadap batang (c) ---\n');
if ~isfield(P, 'omega') || height(T) == 0
    belum{end+1} = 'c_ukur';
    fprintf('BELUM BISA dihitung (perlu ayunan menu 5 dan step menu 8)\n');
    return
end
% x dalam meter jika skala penggaris ada, selain itu dalam count. Kecepatan cart dinormalkan
% (vn = v/vs) supaya batas pencarian tidak bergantung skala: c*v = (c*vs)*vn, dan c*vs adalah
% kecepatan sudut (rad/s) yang besarnya selalu di sekitar 0,1-10.
punyaSkala = isfield(P, 'm_per_count');
if punyaSkala, skalaX = P.m_per_count; else, skalaX = 1; end
C = []; rm = []; contoh = [];
for i = 1:height(T)
    L = muat_log(folder, T.berkas{i});
    dt = 0.002;
    t = (L.t(1):dt:L.t(end))';
    x = interp1(L.t, L.cx, t) * skalaX;
    th = interp1(L.t, L.ct, t) * P.rad_per_count;
    pra = t < 0.09;
    diam = max(th(pra)) - min(th(pra));
    if diam > deg2rad(0.5), continue; end       % batang belum diam sebelum uji
    th = th - mean(th(pra));
    % Hanya kecepatan cart yang dibutuhkan (tanpa turunan kedua yang penuh noise).
    v = gradient(smoothdata(x, 'sgolay', 15), dt);
    vs = max(abs(v));
    if vs == 0, continue; end
    vn = v/vs;
    f = @(cn) mean((sim_kopling(cn, vn, P, dt) - th).^2);
    [c1, e1] = fminbnd(f, -20, 0);
    [c2, e2] = fminbnd(f, 0, 20);
    if e1 < e2, cn = c1; e = e1; else, cn = c2; e = e2; end
    C(end+1) = cn/vs; rm(end+1) = rad2deg(sqrt(e)); %#ok<AGROW>
    if isempty(contoh), contoh = {t, th, sim_kopling(cn, vn, P, dt), T.berkas{i}}; end
end
if isempty(C)
    belum{end+1} = 'c_ukur';
    fprintf('Tidak ada data layak: batang harus benar-benar diam sebelum tiap step.\n');
    return
end
c = median(C);
if c <= 0
    belum{end+1} = 'c_ukur';
    fprintf(2, ['TANDA SALAH: arah theta tidak cocok dengan arah x (c = %.3g). JANGAN lanjut ke balancing.\n' ...
        'auto_kalibrasi: ulangi di sesi baru (tanda diuji otomatis). Manual: ulangi menu 1.\n'], c);
    return
end
if punyaSkala
    P.c_ukur = c;
    fprintf('c ukur = %.3f +/- %.3f 1/m (N=%d), w^2/g = %.3f, rasio %.3f, RMSE median %.2f deg\n', ...
        P.c_ukur, std(C), numel(C), P.c_teori, P.c_ukur/P.c_teori, median(rm));
    if abs(P.c_ukur/P.c_teori - 1) > 0.1
        fprintf(2, 'PERIKSA: selisih > 10%%. Cek skala x/sudut, klem saat uji ayun, dan selip sabuk.\n');
    else
        fprintf('Tanda theta terhadap x BENAR dan besarnya cocok dengan teori (< 10%%).\n');
    end
else
    % Untuk benda kaku yang berayun pada poros: c = m l/Jp = omega^2/g (persis, lihat pendulum.fisik).
    % Jadi c dalam rad/count dibagi c dalam rad/m memberi m/count.
    P.m_per_count = c/P.c_teori;
    P.m_per_count_sumber = 'kopling';
    P.c_ukur = P.c_teori;
    fprintf('c = %.4e rad/count (N=%d, sebaran %.1f%%), RMSE median %.2f deg\n', c, numel(C), ...
        100*std(C)/c, median(rm));
    fprintf('Skala cart = c / (w^2/g) = %.4e m/count (%.2f count/mm)\n', P.m_per_count, 1e-3/P.m_per_count);
    fprintf('Tanda theta terhadap x BENAR. Besar c tidak bisa diperiksa terpisah karena dipakai untuk skala.\n');
    if std(C) > 0.1*c
        fprintf(2, 'PERIKSA: sebaran c antar uji > 10%%, jadi skala cart kurang pasti. Cek grafik kopling.\n');
    end
end
gbr = figure('Visible', 'off');
plot(contoh{1}, rad2deg(contoh{2}), 'b', contoh{1}, rad2deg(contoh{3}), 'r--'); grid on;
legend('Measured', 'Model'); xlabel('Time (s)'); ylabel('\theta (deg)');
title('Pendulum response to cart motion');
fprintf('Data pada grafik kopling: %s\n', contoh{4});
pendulum.simpan_gambar(gbr, hasil, 'kopling');
end

function y = sim_kopling(c, v, P, h)
% Dengan r = dtheta + c cos(theta) v, percepatan cart tidak perlu dihitung:
%   dtheta = r - c cos(theta) v
%   dr     = -w^2 sin(theta) - b dtheta - fp sign(dtheta) - c sin(theta) dtheta v
w2 = P.omega^2; b = P.b_theta; fp = P.fp_theta;
y = zeros(size(v));
a = 0; r = c*v(1);
for k = 1:numel(v)
    y(k) = a;
    vn = v(min(k+1, numel(v)));
    vm = (v(k) + vn)/2;
    d = r - c*cos(a)*v(k);
    dr = -w2*sin(a) - b*d - fp*tanh(d/0.02) - c*sin(a)*d*v(k);
    am = a + h/2*d;
    rm = r + h/2*dr;
    d = rm - c*cos(am)*vm;
    dr = -w2*sin(am) - b*d - fp*tanh(d/0.02) - c*sin(am)*d*vm;
    a = a + h*d;
    r = r + h*dr;
end
end

%% ======================= ALAT BANTU =======================
function T = muat_indeks(folder)
f = fullfile(folder, 'indeks.csv');
if ~isfile(f)
    fprintf('\nindeks.csv belum ada: belum ada uji yang direkam.\n');
    T = table(cell(0,1), cell(0,1), zeros(0,1), zeros(0,1), cell(0,1), zeros(0,1), cell(0,1), ...
        'VariableNames', {'berkas', 'uji', 'arah', 'duty', 'henti', 'ulangan', 'alasan'});
    return
end
o = detectImportOptions(f, 'Delimiter', ',');
o = setvartype(o, {'berkas', 'uji', 'henti', 'alasan'}, 'char');
T = readtable(f, o);
% Ayunan PUMP yang baris akhirnya (E) tidak terbaca tetapi rekaman ayunan bebasnya utuh
% (9 Des 2026, alat2_04: 20 s fase 2 lengkap, alasan TANPA_AKHIR) tetap dipakai.
for i = find(strcmp(T.uji, 'ayun') & strcmp(T.alasan, 'TANPA_AKHIR') & T.valid ~= 1).'
    L = muat_log(folder, T.berkas{i});
    tb = L.t(L.fase == 2);
    lompat = any(diff(readmatrix(fullfile(folder, T.berkas{i}), 'NumHeaderLines', 1, 'Range', 'A:A')) ~= 1);
    if numel(tb) > 1 && tb(end) - tb(1) >= 5 && ~lompat
        T.valid(i) = 1;
        fprintf('%s: TANPA_AKHIR, tetapi ayunan bebas %.1f s utuh -> DIPAKAI\n', T.berkas{i}, tb(end) - tb(1));
    end
end
fprintf('\nIndeks: %d uji, %d valid (yang tidak valid diabaikan)\n', height(T), nnz(T.valid == 1));
T = T(T.valid == 1, :);
end

function L = muat_log(folder, berkas)
D = readmatrix(fullfile(folder, berkas), 'NumHeaderLines', 1);
L = struct('t', D(:,2)*1e-6, 'fase', D(:,3), 'cx', D(:,4), 'ct', D(:,5), 'duty', D(:,6));
end

function n = nama_arah(arah)
if arah > 0, n = 'plus'; else, n = 'minus'; end
end

function n = label_arah(arah)  % teks untuk grafik (bahasa Inggris)
if arah > 0, n = 'Positive direction'; else, n = 'Negative direction'; end
end

function P = simpan(P, belum, hasil)
P.belum_diukur = belum;
f = fopen(fullfile(hasil, 'parameter.json'), 'w');
fwrite(f, jsonencode(P, 'PrettyPrint', true));
fclose(f);
fprintf('\nTersimpan: %s\n', fullfile(hasil, 'parameter.json'));
if isempty(belum)
    fprintf('Semua parameter sudah diukur. Periksa dulu semua peringatan di atas.\n');
else
    fprintf('BELUM DIUKUR: %s\n', strjoin(belum, ', '));
end
end
