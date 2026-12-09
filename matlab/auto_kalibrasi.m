function auto_kalibrasi(port, sesi)
% AUTO_KALIBRASI  Kalibrasi otomatis: satu perintah, campur tangan manusia minimal.
%
%   auto_kalibrasi('COM5', '2026-12-06_alat2')
%   auto_kalibrasi()                    % pilih port dari daftar, sesi = tanggal hari ini
%
% BAGIAN 1 - DAYA MOTOR MATI (manusia, sekitar 3 menit)
%   a. M, m, L, l   : satu kali timbang/ukur (dilewati jika sudah ada di sesi ini)
%   b. nol sudut    : batang menggantung diam = theta 0. Skala dari spesifikasi (1000 P/R x4).
%                     C.CEK_SUDUT_TANGAN = true: skala diukur dengan satu putaran tangan bolak-balik.
%   c. nol dan rel  : dorong cart ke ujung A (= 0), lalu ke posisi tengah yang diinginkan.
%                     (C.REL_MANUAL = true) batas aman = tengah +/- X cm, dengan skala tetap dari
%                     spesifikasi (24 count/mm). X dari C.REL_SETENGAH_CM, atau ditanyakan jika kosong.
%                     Tanpa tanda di rel; cart tidak ditabrakkan ke ujung rel.
% BAGIAN 2 - DAYA MOTOR MENYALA (otomatis, sekitar 18-25 menit)
%   arah motor -> deadzone -> [cari batas rel jika REL_MANUAL = false] -> deadzone sepanjang daerah aman
%   -> tanda theta -> uji step -> ayunan
%   lalu identifikasi() dijalankan. Skala cart (m/count) dari spesifikasi encoder dan pulley
%   (C.SPEK_*), aturan tetap; kopling cart-batang c vs omega^2/g hanya pemeriksa.
%
% Satu orang TETAP harus memegang pemutus daya motor selama bagian 2.
% Berhenti: tombol STOP / SPASI di jendela grafik, Ctrl+C, atau putus daya motor.
% Menu lama (lab_kalibrasi) tetap bisa dipakai untuk mengulang satu uji saja.

% ---------------- Nilai yang DITETAPKAN tim (bukan hasil ukur) ----------------
C.CAP = 1.0;             % duty maksimum (keputusan tim 9 Des 2026: tanpa batas; bawaan firmware 0,47)
C.CAP_MAKS = 1.0;        % CAP boleh dinaikkan sampai sini, dengan persetujuan, jika cart tidak bergerak
C.TSTOP_MS = 150;        % perkiraan waktu berhenti (bawaan firmware); identifikasi memberi saran
% Spesifikasi alat (label/foto, 6 Des 2026). Firmware membaca encoder x4.
C.SPEK_PENDULUM_PPR = 1000; % encoder batang
C.SPEK_CART_PPR = 600;      % encoder cart Omron E6B2-CWZ6C
C.SPEK_PULLEY_GIGI = 20;    % pulley HTD 5M di poros encoder cart (dihitung tim)
C.SPEK_PITCH_MM = 5;        % HTD 5M
C.CEK_SUDUT_TANGAN = false; % true = skala sudut diukur dengan putaran tangan (alat 3: 4001,5 vs 4000)
C.REL_MANUAL = true;    % true = batas aman = tengah +/- C.REL_SETENGAH_CM (didorong tangan, motor mati).
                         % false = ujung rel dicari motor (cart bisa tersendat di titik berat, 6 Des 2026)
C.REL_SETENGAH_CM = [];  % setengah lebar daerah aman (cm) dari posisi tengah. [] = ditanyakan saat kalibrasi
C.MARGIN = 0.05;         % (REL_MANUAL = false) batas aman = 5% panjang rel ke dalam dari tiap ujung (titik macet di pembatas)
C.BERAT_PERSEN = 0;      % 0 = CARI hanya berhenti saat cart diam (kecepatan 0). 10-90 = juga saat melambat
C.TAMBAH_DUTY = 0.10;    % duty KE (pindah posisi) per arah = u_b arah itu + nilai ini (dekat u_b cart tersendat)
C.KE_DUTY_MAKS = 1.0;    % duty tertinggi saat KE yang macet dicoba ulang (turunkan jika belt/pulley encoder slip)
C.CEK_NOL_TOL = 24;      % count (1 mm): selisih titik nol yang masih dianggap benar saat cek di ujung A
C.DUTY_REL = 1.0;        % duty pencarian ujung rel: penuh, karena ujung rel punya pembatas hardware
C.MAKS_LANGKAH_REL = 3;  % ulangan CARI (masing-masing maks 20 s) jika cart belum macet
C.N_DZ = 3;              % ulangan deadzone per arah
C.DZ_POSISI = 5;         % jumlah posisi uji deadzone di dalam daerah aman (gesekan berubah sepanjang rel)
C.DZ_ULANG_POSISI = 2;   % ulangan per posisi per arah
C.DZ_JARAK_BATAS = 120;  % count: posisi uji terluar sejauh ini (minimal) ke dalam dari batas aman
C.CAP_STEP = 1.0;        % duty tertinggi uji step; CAP dinaikkan sementara HANYA selama uji step.
                         % Swing-up memakai duty sampai 1, dan simulasi membatasi duty kontroler
                         % pada duty tertinggi yang teruji (protokol rev3 F1, amandemen rev3.0 T1).
C.LEVEL_STEP = [0.15 0.4 0.7 1.0]; % duty step = u_b + level*(CAP_STEP - u_b), dari kecil ke besar
C.STEP_MS = 400;         % lama motor menyala saat uji step (dihentikan lebih awal jika dekat batas)
C.HENTI_STEP = {'R', 'R', 'L'};  % per duty per arah: 2x direm, 1x dilepas (untuk gesekan)
C.AMP_DEG = [12 30 50];  % amplitudo ayunan bebas; swing-up bekerja di amplitudo besar,
                         % jadi redaman diperiksa apakah bergantung amplitudo (amandemen rev3.0 T6)
C.N_AYUN = 2;            % ulangan per amplitudo
C.REKAM_AYUN_S = 20;
C.GRAFIK_LANGSUNG = true; % grafik real-time selama uji; false = grafik digambar sesudah tiap uji
C.GAMBAR_MAKS_S = 0.30;  % grafik live hanya jika jeda loop saat menggambar <= ini (diukur sebelum motor menyala)
C.JEDA_HB_TURUN_S = 0.35;% jeda heartbeat > ini di satu uji -> sisa uji pakai grafik sesudah uji (firmware: 500 ms)

if nargin < 1, port = ''; end
if nargin < 2 || isempty(sesi), sesi = [char(datetime('now', 'Format', 'yyyy-MM-dd')) '_auto']; end
S = alat.Sesi(sesi);
if isfile(S.indeks) || isfield(S.konfig, 'rad_per_count_auto')
    fprintf(2, 'Sesi %s sudah berisi data. Untuk kalibrasi ulang, pakai nama sesi BARU.\n', sesi);
    if ~alat.ya('Tetap lanjut di sesi ini'), return; end
end
a = alat.Alat(alat.pilih_port(port), 'kalibrasi');
tutup = onCleanup(@() a.tutup());
fprintf('Data disimpan di: %s\n', S.dir);

% Membuka port me-reset ESP32; jawaban pertama bisa belum ada.
for coba = 1:4
    try
        info = a.tanya('INFO', 'I');
        break
    catch e
        if coba == 4 || ~strcmp(e.identifier, 'alat:TanpaJawaban'), rethrow(e); end
        pause(1);
    end
end
VERSI_FIRMWARE = 5;       % sama dengan VERSI di firmware/kalibrasi/kalibrasi.ino
if numel(info) < 4 || str2double(info{4}) ~= VERSI_FIRMWARE
    if numel(info) < 4, ada = 'lama (tanpa nomor versi)'; else, ada = ['versi ' info{4}]; end
    fprintf(2, ['Firmware kalibrasi di ESP32 %s, program ini butuh versi %d.\n' ...
        'Upload ulang firmware/kalibrasi/kalibrasi.ino dari repo yang sudah di-pull, lalu jalankan lagi.\n'], ...
        ada, VERSI_FIRMWARE);
    return
end
S.simpanKonfig('duty_level', str2double(info{2}), 'pwm_hz', str2double(info{3}), 'sx', 1, ...
    'kalibrasi', 'otomatis', 'spek_pendulum_ppr', C.SPEK_PENDULUM_PPR, 'spek_cart_ppr', C.SPEK_CART_PPR, ...
    'spek_pulley_gigi', C.SPEK_PULLEY_GIGI, 'spek_pitch_mm', C.SPEK_PITCH_MM);
a.tanya('SIGN X 1');      % +x didefinisikan sebagai arah count cart bertambah
a.tanya('SIGN T 1');      % tanda theta ditentukan otomatis dari gerak (bagian tanda_theta)
a.tanya('SIGN M 1');
a.tanya(sprintf('CAP %.4f', C.CAP));
a.tanya(sprintf('TSTOP %d', C.TSTOP_MS));

sesi_aktif(S, C);         % dipakai pantau, intervensi, dan pemulihan setelah ESP32 reset
disp(newline + "================ BAGIAN 1: DAYA MOTOR MATI ================");
ukur_fisik(S);
if C.CEK_SUDUT_TANGAN
    kpr = skala_sudut(a, S);
else
    kpr = nol_sudut(a, S, 4*C.SPEK_PENDULUM_PPR);
end
if C.REL_MANUAL
    lim = rel_manual(a, S, C);
else
    nol_cart(a);
end

disp(newline + "================ BAGIAN 2: OTOMATIS, DAYA MOTOR MENYALA ================");
siapkan_grafik(a, C);
disp('Cart harus di sekitar tengah rel dan batang menggantung diam.');
if ~alat.siap_motor(a), disp('Dibatalkan.'); return; end
try
    if ~arah_motor(a, S, C), return; end
    ub = deadzone(a, S, C);
    if isempty(ub), return; end
    D = duty_gerak(a, C, ub);      % [arah +, arah -]
    if isempty(D), return; end
    if ~C.REL_MANUAL
        [lim, D] = rel_otomatis(a, S, C, D, ub);
        if isempty(lim), return; end
    end
    deadzone_posisi(a, S, C, lim, D, ub);
    capStep = max(C.CAP_STEP, a.status().cap);
    u = round((max(ub) + C.LEVEL_STEP*(capStep - max(ub)))*S.konfig.duty_level)/S.konfig.duty_level;
    u = min(unique(u), capStep);
    if numel(u) < 3 || min(diff(u)) < 0.03
        fprintf(2, ['Duty step %s terlalu rapat (u_b %.2f, CAP_STEP %.2f): minimal 3 level berbeda.\n' ...
            'Ubah C.CAP_STEP atau C.LEVEL_STEP di awal file ini, lalu ulangi di sesi baru.\n'], ...
            mat2str(u, 3), max(ub), capStep);
        return
    end
    if ~tanda_theta(a, S, C, lim, D, u(1)), return; end
    uji_step(a, S, C, lim, D, u);
    ayun(a, S, C, lim, D, kpr);
    ke(a, round(mean(lim)), D);
catch e
    try, a.kirim('STOP'); catch, end
    if any(strcmp(e.identifier, {'alat:Ditolak', 'alat:TanpaJawaban', 'auto:Gagal'}))
        if strcmp(e.identifier, 'alat:Ditolak')
            fprintf(2, '\nBERHENTI: ESP32 menolak perintah (%s).\n', e.message);
        else
            fprintf(2, '\nBERHENTI: %s\n', e.message);
        end
        % Uji yang gagal sudah ditanyakan ke operator (intervensi); sampai di sini hanya jika
        % operator memilih berhenti, atau perintah pengaturan (bukan uji) ditolak ESP32.
        fprintf(2, 'Data yang sudah direkam tetap tersimpan. Perbaiki penyebabnya, lalu ulangi di sesi baru.\n');
        return
    end
    rethrow(e);
end
st = a.status();
S.simpanKonfig('cap', st.cap, 'tstop', st.tstop);
disp(newline + "Pengambilan data selesai. Matikan daya motor.");
clear tutup
identifikasi(S.dir);
end

%% ======================= BAGIAN 1 (manusia, motor mati) =======================
function ukur_fisik(S)
k = S.konfig;
if all(isfield(k, {'massa_cart_kg', 'massa_batang_kg', 'l_pm_m'}))
    fprintf('Ukuran fisik sudah ada: M = %.4f kg, m = %.4f kg, l = %.4f m\n', ...
        k.massa_cart_kg, k.massa_batang_kg, k.l_pm_m);
    return
end
disp(newline + "[a] UKURAN FISIK (sekali ukur, dipakai model dua arah)");
disp('  M = cart + semua yang ikut bergerak lurus, TANPA batang. m = batang + poros/baut yang ikut berputar.');
disp('  l = sumbu poros ke titik seimbang batang (letakkan batang di tepi tajam sampai seimbang).');
disp('  L = panjang batang dari sumbu poros (hanya pembanding; kosongkan jika tidak diukur).');
while true
    M = alat.angka('  M (kg)');
    m = alat.angka('  m (kg)');
    l = alat.angka('  l (m)');
    L = alat.angka('  L (m)', NaN);
    if any([M m l] <= 0)
        disp('  Nilai harus positif. Ulangi.'); continue
    end
    if isfinite(L) && l >= L
        disp('  l harus lebih kecil dari L. Ulangi.'); continue
    end
    break
end
S.simpanKonfig('massa_cart_kg', M, 'massa_batang_kg', m, 'l_pm_m', l);
if isfinite(L), S.simpanKonfig('panjang_batang_m', L); end
end

function kpr = skala_sudut(a, S)
disp(newline + "[b] SKALA SUDUT - satu putaran penuh, tanpa tanda acuan");
disp('  Acuan = posisi menggantung diam. Gravitasi selalu mengembalikan batang ke sana.');
disp('  Tahan cart dengan tangan selama langkah ini.');
while true
    c0 = tunggu_diam(a, 'batang menggantung', 3);
    pantau(a, 'Putar batang SATU putaran penuh (arah bebas), LEPASKAN, biarkan diam sendiri, lalu Enter...');
    c1 = tunggu_diam(a, 'batang menggantung', 3);
    pantau(a, 'Putar batang SATU putaran BALIK ke arah sebaliknya, lepaskan, biarkan diam, lalu Enter...');
    c2 = tunggu_diam(a, 'batang menggantung', 3);
    k1 = abs(c1 - c0); k2 = abs(c1 - c2);
    S.titik('putaran', {'ct_awal', 'ct_putar', 'ct_balik'}, {c0, c1, c2});
    masalah = '';
    if min(k1, k2) < 40
        masalah = sprintf('perubahan count terlalu kecil (%d, %d). Cek encoder sudut', k1, k2);
    elseif abs(k1 - k2) > 0.02*max(k1, k2)
        masalah = sprintf('dua hasil berbeda > 2%% (%d vs %d count). Batang mungkin belum diam atau putarannya kurang/lebih', k1, k2);
    elseif abs(c2 - c0) > 0.03*k1
        masalah = sprintf('tidak kembali ke posisi awal (selisih %d count). Pastikan diputar balik tepat satu putaran', c2 - c0);
    end
    if isempty(masalah), break; end
    fprintf(2, '  TIDAK LAYAK: %s.\n', masalah);
    if ~alat.ya('  Ulangi langkah ini'), error('auto:Gagal', 'skala sudut belum terukur'); end
end
kpr = (k1 + k2)/2;
fprintf('  %.1f count/putaran (= %.1f pulsa/putaran pada mode 4x).\n', kpr, kpr/4);
S.simpanKonfig('rad_per_count_auto', 2*pi/kpr);
a.tanya('ZEROT');            % posisi menggantung diam = theta 0
end

function kpr = nol_sudut(a, S, kpr)
% Skala sudut dari spesifikasi (count/putaran, x4). Hanya posisi nol yang diambil di alat.
disp(newline + "[b] NOL SUDUT - skala dari spesifikasi encoder, tanpa putaran tangan");
fprintf('  Skala sudut: %d count/putaran (spesifikasi). Biarkan batang menggantung diam.\n', kpr);
tunggu_diam(a, 'batang menggantung', 3);
a.tanya('ZEROT');            % posisi menggantung diam = theta 0
S.simpanKonfig('rad_per_count_auto', 2*pi/kpr, 'sudut_dari_spek', true);
end

function nol_cart(a)
disp(newline + "[c] TITIK NOL CART - sama seperti di lab_kendali");
pantau(a, 'Dorong cart pelan ke ujung A sampai mentok, lalu Enter (posisi ini = 0)...');
a.tanya('REFX');
while true
    pantau(a, 'Geser cart ke sekitar TENGAH rel, lepaskan, lalu Enter...');
    cx = a.posisi();
    fprintf('  posisi %d count\n', cx);
    if cx > 100, break; end
    fprintf(2, ['  Count hampir tidak berubah atau negatif. Arah B adalah arah count bertambah:\n' ...
        '  jika cart sudah di tengah, ujung yang dipakai sebagai A salah (tukar label A/B), ulangi REFX.\n']);
    pantau(a, 'Dorong cart ke ujung SEBERANGNYA sampai mentok (ujung A yang benar), lalu Enter...');
    a.tanya('REFX');
end
a.tanya('LIMS');             % batas sementara: 0..jauh. Ujung B dicari otomatis.
disp('  Label ujung tempat titik nol diambil sebagai A. Arah +x = dari A ke B.');
end

function lim = rel_manual(a, S, C)
% Titik nol di ujung A, lalu batas aman = posisi tengah +/- X cm. Skala cart dari spesifikasi
% (24 count/mm untuk 600 P/R x4, pulley 20T HTD 5M) dipakai sebagai aturan tetap: tanpa tanda.
% Motor mati: cart didorong tangan, jadi titik berat di rel tidak bisa dikira ujung rel.
kpmm = 4*C.SPEK_CART_PPR/(C.SPEK_PULLEY_GIGI*C.SPEK_PITCH_MM);   % count/mm
disp(newline + "[c] TITIK NOL DAN BATAS REL - tengah +/- X cm, skala tetap dari spesifikasi");
fprintf('  Skala cart: %.2f count/mm (spesifikasi, tidak diukur).\n', kpmm);
X = C.REL_SETENGAH_CM;
if isempty(X)
    k = S.konfig;
    if isfield(k, 'rel_setengah_cm'), X0 = k.rel_setengah_cm; else, X0 = []; end
    while true
        X = alat.angka('  X (cm): setengah lebar daerah aman, dari posisi tengah ke tiap sisi', X0);
        if X > 0, break; end
        disp('  X harus positif.');
    end
else
    fprintf('  X = %.1f cm dari C.REL_SETENGAH_CM.\n', X);
end
setengah = round(X*10*kpmm);         % count
while true
    pantau(a, 'Dorong cart pelan ke ujung A sampai mentok, lalu Enter (posisi ini = 0)...');
    a.tanya('REFX');
    pantau(a, 'Geser cart ke posisi TENGAH yang diinginkan, lepaskan, lalu Enter...');
    c0 = a.posisi();
    fprintf('  tengah %d count (%.1f mm dari ujung A)\n', c0, c0/kpmm);
    if c0 <= 0
        fprintf(2, ['  Count tidak bertambah dari ujung A ke tengah: ujung yang dipakai sebagai A salah.\n' ...
            '  Tukar label A/B (A = ujung seberangnya), lalu ulangi.\n']);
        continue
    end
    lim = [c0 - setengah, c0 + setengah];
    if lim(1) < 0
        fprintf(2, ['  Batas A (%.1f mm) melewati ujung A: X terlalu besar untuk posisi tengah ini.\n' ...
            '  Geser tengah menjauhi ujung A atau kecilkan X (Ctrl+C, ubah, ulangi).\n'], lim(1)/kpmm);
        continue
    end
    break
end
fprintf(['  Batas aman: %d .. %d count = %.1f .. %.1f mm dari ujung A (lebar %.1f cm).\n' ...
    '  PASTIKAN batas B (%.1f mm dari ujung A) masih di dalam rel dan cart licin di seluruh daerah ini.\n'], ...
    lim, lim/kpmm, 2*X, lim(2)/kpmm);
a.tanya(sprintf('LIM %d %d', lim(1), lim(2)));
S.titik('rel', {'nama', 'cx'}, {'tengah', c0; 'aman_A', lim(1); 'aman_B', lim(2)});
S.simpanKonfig('lim', lim, 'rel_setengah_cm', X);
disp('  Cart sudah di tengah. Label ujung titik nol = A, arah +x = dari A ke B.');
end

%% ======================= BAGIAN 2 (otomatis) =======================
function ok = arah_motor(a, S, C)
disp(newline + "[1] ARAH MOTOR");
ok = false;
% Menaikkan CAP tidak dihitung sebagai percobaan (dibatasi C.CAP_MAKS di naik_cap).
% Setelah tanda motor dibalik, kedua arah selalu diuji ulang (9 Des: dulu percobaan habis).
dibalik = false;
while true
    hasil = cell(1, 2);
    arahList = [1 -1];
    for j = 1:2
        h = uji(a, sprintf('DIR %d', arahList(j)), 20);
        S.simpanUji(h, 'arah', arahList(j));
        hasil{j} = h.alasan;
        if strcmp(h.alasan, 'TIDAK_BERGERAK')
            if ~naik_cap(a, C)
                intervensi(a, 'TIDAK_BERGERAK', 'Uji arah motor', 'ub');
                dibalik = false;
            end
            break
        end
        if h.stop || ~any(strcmp(h.alasan, {'ARAH_BENAR', 'ARAH_SALAH'}))
            intervensi(a, alasan_uji(h), 'Uji arah motor', 'ub');
            dibalik = false;
            break
        end
        pause(0.5);
    end
    if isempty(hasil{2}) || ~any(strcmp(hasil{2}, {'ARAH_BENAR', 'ARAH_SALAH'})), continue; end
    if all(strcmp(hasil, 'ARAH_BENAR'))
        st = a.status();
        S.simpanKonfig('sm', st.sm);
        fprintf('  Arah motor benar di kedua arah (tanda motor %+d).\n', st.sm);
        ok = true;
        return
    end
    if ~all(strcmp(hasil, 'ARAH_SALAH')) || dibalik
        intervensi(a, 'ARAH_TIDAK_KONSISTEN', 'Uji arah motor', 'ub');
        dibalik = false;
        continue
    end
    st = a.status();
    disp('  Motor terbalik di kedua arah. Tanda motor dibalik lewat program, lalu diuji ulang.');
    a.tanya(sprintf('SIGN M %d', -st.sm));
    dibalik = true;
    pause(0.5);
end
end

function ub = deadzone(a, S, C)
disp(newline + "[2] DEADZONE u_b (duty saat cart mulai bergerak), di posisi sekarang");
U = {[], []};
i = 0;
while i < C.N_DZ
    i = i + 1;
    for arah = [1 -1]
        h = uji(a, sprintf('DZ %d', arah), 20);
        S.simpanUji(h, 'deadzone', arah);
        if strcmp(h.alasan, 'TIDAK_BERGERAK')
            if ~naik_cap(a, C)
                intervensi(a, 'TIDAK_BERGERAK', 'Uji deadzone di tengah', 'ub');
            end
            i = i - 1;
            break
        end
        if h.stop || ~strcmp(h.alasan, 'BERGERAK')
            intervensi(a, alasan_uji(h), 'Uji deadzone di tengah', 'ub');
            i = i - 1;
            break
        end
        U{(arah < 0) + 1}(end+1) = ub_uji(h, arah);
        pause(0.8);
    end
end
ub = [max(U{1}), max(U{2})];
fprintf('  u_b arah +: %s | arah -: %s\n', mat2str(U{1}, 3), mat2str(U{2}, 3));
end

function D = duty_gerak(a, C, ub)
% Duty untuk KE (pindah posisi) per arah: [arah +, arah -] = u_b arah itu + C.TAMBAH_DUTY.
% Dekat u_b cart bergerak tersendat, jadi perpindahan butuh sisa duty.
D = ub + C.TAMBAH_DUTY;
while max(D) > a.status().cap + 1e-6
    fprintf(2, '  Duty gerak %s butuh CAP lebih tinggi.\n', mat2str(D, 3));
    if ~naik_cap(a, C), break; end
end
cap = a.status().cap;
if any(min(D, cap) < ub + 0.03)
    fprintf(2, '  CAP %.2f terlalu dekat dengan u_b %s: cart akan tersendat. Dibatalkan.\n', cap, mat2str(ub, 3));
    D = [];
    return
end
D = min(D, cap);
fprintf('  Duty gerak: arah + %.3f, arah - %.3f\n', D);
end

function [lim, D] = rel_otomatis(a, S, C, D, ~)
disp(newline + "[3] BATAS REL - cart berjalan dengan duty penuh ke A, ke B, lalu ke A lagi");
fprintf('  Duty %.2f sampai cart macet di pembatas hardware ujung rel, lalu kembali ke tengah.\n', C.DUTY_REL);
lim = [];
capLama = a.status().cap;
if C.DUTY_REL > capLama + 1e-6, a.tanya(sprintf('CAP %.4f', C.DUTY_REL)); end
kembali = onCleanup(@() cap_kembali(a, capLama));   % CAP dikembalikan, juga jika ada error
urut = [-1 1 -1];
batas = zeros(1, 3);
tengah = a.posisi();                % posisi awal (sekitar tengah) sebelum ujung B diketahui
for i = 1:3
    batas(i) = cari_ujung(a, S, C, urut(i));
    fprintf('  %s: cart macet di %d count\n', nama_ujung(urut(i)), batas(i));
    % Langsung kembali ke tengah: cart tidak dibiarkan menekan ujung.
    if i >= 2, tengah = round((batas(1) + batas(2))/2); end
    pause(0.3);
    ke(a, tengah, D);
    pause(0.3);
end
clear kembali
A = max(batas([1 3])); B = batas(2);
panjang = B - A;
fprintf(['  Ujung A: %d dan %d count (titik nol tangan = 0). Selisih besar = slip/count hilang\n' ...
    '  atau pembatas berhenti di tempat berbeda.\n'], batas(1), batas(3));
lim = round([A + C.MARGIN*panjang, B - C.MARGIN*panjang]);
if lim(2) - lim(1) < 200
    error('auto:Gagal', 'daerah aman terlalu pendek (%d count)', lim(2) - lim(1));
end
a.tanya(sprintf('LIM %d %d', lim(1), lim(2)));
S.titik('rel', {'nama', 'cx'}, {'berat_A', batas(1); 'berat_B', batas(2); 'berat_A_ulang', batas(3); ...
    'aman_A', lim(1); 'aman_B', lim(2)});
S.simpanKonfig('lim', lim);
fprintf('  Batas aman: %d .. %d count (margin %.0f%% panjang rel dari tiap ujung)\n', lim, 100*C.MARGIN);
end

function cap_kembali(a, cap)
try
    a.tanya(sprintf('CAP %.4f', cap));
catch
end
end

function deadzone_posisi(a, S, C, lim, D, ub)
% u_b di beberapa posisi di dalam daerah aman, ke dua arah. Gesekan berubah sepanjang rel
% (lebih berat ke ujung), jadi nilai di tengah saja bisa terlalu kecil untuk swing-up.
% Disimpan sebagai uji 'deadzone' biasa: identifikasi memakai posisi awal tiap uji.
fprintf('\n[3b] DEADZONE SEPANJANG DAERAH AMAN - %d posisi x 2 arah x %d ulangan\n', ...
    C.DZ_POSISI, C.DZ_ULANG_POSISI);
t = max(C.DZ_JARAK_BATAS, round(0.05*diff(lim)));
pos = round(linspace(lim(1) + t, lim(2) - t, C.DZ_POSISI));
hasil = nan(numel(pos), 2);          % [u_b +, u_b -] rata-rata per posisi
macet = 0;
for i = 1:numel(pos)
    U = {[], []};
    for ul = 1:C.DZ_ULANG_POSISI
        for arah = [1 -1]
            konteks = sprintf('Deadzone di %d count arah %+d', pos(i), arah);
            while true
                ke(a, pos(i), D);
                pause(0.5);
                h = uji(a, sprintf('DZ %d', arah), 20);
                S.simpanUji(h, 'deadzone', arah);
                if ~h.stop && any(strcmp(h.alasan, {'BERGERAK', 'TIDAK_BERGERAK', 'BATAS_PREDIKSI'})), break; end
                if intervensi(a, alasan_uji(h), konteks, 'ul') == 'l', h = []; break; end
            end
            if isempty(h), continue; end
            switch h.alasan
                case 'BERGERAK'
                    U{(arah < 0) + 1}(end+1) = ub_uji(h, arah);
                case 'TIDAK_BERGERAK'
                    macet = macet + 1;
                    fprintf(2, '    %d count arah %+d: TIDAK bergerak sampai CAP\n', pos(i), arah);
                case 'BATAS_PREDIKSI'
                    fprintf(2, '    %d count arah %+d: terlalu dekat batas, uji ini tidak dipakai\n', pos(i), arah);
            end
        end
    end
    hasil(i, :) = [mean(U{1}), mean(U{2})];   % mean([]) = NaN
    fprintf('    %5d count: u_b+ %s | u_b- %s\n', pos(i), mat2str(U{1}, 3), mat2str(U{2}, 3));
end
S.titik('deadzone_posisi', {'cx', 'ub_plus', 'ub_minus'}, num2cell([pos(:), hasil]));
fprintf('  u_b di tengah (awal): + %.3f, - %.3f | terbesar di daerah aman: + %.3f, - %.3f\n', ...
    ub, max(hasil(:, 1)), max(hasil(:, 2)));
if macet > 0
    fprintf(2, ['  PERIKSA: %d uji di DALAM daerah aman tidak bergerak sampai CAP.\n' ...
        '  Naikkan C.MARGIN (daerah aman lebih sempit) atau perbaiki mekanik, lalu ulangi di sesi baru.\n'], macet);
end
ke(a, round(mean(lim)), D);
end

function u = ub_uji(h, arah)
% Duty saat cart mulai bergerak (>= 12 count, sama dengan identifikasi.m) pada satu uji DZ.
Dd = h.data(h.data(:, 3) == 1, :);
j = find(arah*(Dd(:, 4) - Dd(1, 4)) >= 12, 1);
u = abs(Dd(max(j - 1, 1), 6));
end

function ujung = cari_ujung(a, S, C, arah)
% Jalan ke satu arah dengan C.DUTY_REL sampai cart macet (kecepatan 0 selama 300 ms).
% Ujung rel punya pembatas hardware yang menghentikan cart, jadi macet = ujung.
for langkah = 1:C.MAKS_LANGKAH_REL
    while true
        h = uji(a, sprintf('CARI %d %.4f 20000 %d', arah, C.DUTY_REL, C.BERAT_PERSEN), 35);
        S.simpanUji(h, 'rel', arah, C.DUTY_REL);
        if ~h.stop && any(strcmp(h.alasan, alat.Sesi.alasanValid('rel'))), break; end
        intervensi(a, alasan_uji(h), sprintf('Pencarian ujung %s', nama_ujung(arah)), 'u');
    end
    [ujung, ~] = a.posisi();
    if ~strcmp(h.alasan, 'WAKTU_HABIS'), return; end
end
fprintf(2, '  Cart belum macet setelah %d x 20 s; posisi sekarang dipakai sebagai ujung.\n', C.MAKS_LANGKAH_REL);
end

function ok = tanda_theta(a, S, ~, lim, D, u)
% Cart dipercepat ke +x: batang yang menggantung harus tertinggal ke -x, jadi theta awalnya negatif.
disp(newline + "[4] TANDA THETA dari gerak cart");
arahList = [1 -1];
while true
    hasil = zeros(1, 2);
    for j = 1:2
        arah = arahList(j);
        while true
            ke(a, round(mean(lim) - arah*0.2*diff(lim)), D);
            tunggu_diam(a, 'batang');
            h = uji(a, sprintf('STEP %.4f 150 R 1500', arah*u), 10);
            S.simpanUji(h, 'tanda', arah, u, 'R');
            gagal = '';
            if h.stop || ~any(strcmp(h.alasan, alat.Sesi.alasanValid('tanda')))
                gagal = alasan_uji(h);
            else
                ct = h.data(:, 5);
                pra = h.data(:, 3) == 0;
                dct = ct(~pra) - mean(ct(pra));
                k = find(abs(dct) >= max(3, 0.2*max(abs(dct))), 1);
                if isempty(k), gagal = 'BATANG_TIDAK_BEREAKSI'; end
            end
            if isempty(gagal), break; end
            intervensi(a, gagal, sprintf('Uji tanda theta arah %+d', arah), 'u');
        end
        hasil(j) = sign(dct(k));
        fprintf('  dorong %+d: theta awalnya %+d\n', arah, hasil(j));
    end
    st = a.status();
    if isequal(hasil, -arahList)
        sT = st.st;
        break
    elseif isequal(hasil, arahList)
        sT = -st.st;
        a.tanya(sprintf('SIGN T %d', sT));
        disp('  Tanda theta dibalik lewat program.');
        break
    end
    intervensi(a, 'TANDA_TIDAK_KONSISTEN', 'Uji tanda theta', 'u');
end
S.simpanKonfig('st', sT);
fprintf('  Tanda theta %+d: mendorong ujung bawah batang ke +x menaikkan theta.\n', sT);
ok = true;
end

function uji_step(a, S, C, lim, D, u)
disp(newline + "[5] UJI STEP MOTOR");
fprintf('  duty %s, %d ms, per duty per arah: %s\n', mat2str(u, 3), C.STEP_MS, strjoin(C.HENTI_STEP, ' '));
% Duty dinaikkan bertahap (kecil -> besar). Firmware tetap mengerem lebih awal jika cart akan
% melewati batas aman (BATAS_PREDIKSI, memakai TSTOP). Uji yang gagal ditanyakan ke operator.
capLama = a.status().cap;
if max(u) > capLama + 1e-6
    fprintf('  CAP dinaikkan sementara %.2f -> %.2f selama uji step.\n', capLama, max(u));
    a.tanya(sprintf('CAP %.4f', max(u)));
end
kembali = onCleanup(@() cap_kembali(a, capLama));   % CAP dikembalikan, juga jika ada error
rentang = diff(lim);
for duty = u
    for henti = C.HENTI_STEP
        for arah = [1 -1]
            if arah > 0, mulai = lim(1) + 0.1*rentang; else, mulai = lim(2) - 0.1*rentang; end
            while true
                ke(a, round(mulai), D);
                tunggu_diam(a, 'batang');
                h = uji(a, sprintf('STEP %.4f %d %s', arah*duty, C.STEP_MS, henti{1}), 10);
                S.simpanUji(h, 'step', arah, duty, henti{1});
                if ~h.stop && ~h.lewat && any(strcmp(h.alasan, alat.Sesi.alasanValid('step'))), break; end
                konteks = sprintf('Step duty %.3f arah %+d henti %s', duty, arah, henti{1});
                if intervensi(a, alasan_uji(h), konteks, 'ul') == 'l', break; end
            end
        end
    end
end
end

function ayun(a, S, C, lim, D, kpr)
disp(newline + "[6] AYUNAN BEBAS - cart memompa ayunan, lalu direm selama perekaman");
d = max(D);                    % PUMP bolak-balik: duty yang cukup untuk kedua arah
cap = a.status().cap;
for ampDeg = C.AMP_DEG
    amp = round(ampDeg/360*kpr);
    fprintf('  Amplitudo target %d derajat, %d ulangan\n', ampDeg, C.N_AYUN);
    for i = 1:C.N_AYUN
        while true
            ke(a, round(mean(lim)), D);
            tunggu_diam(a, 'batang');
            h = uji(a, sprintf('PUMP %.4f %d 15000 %d', d, amp, round(1e3*C.REKAM_AYUN_S)), 25 + C.REKAM_AYUN_S);
            S.simpanUji(h, 'ayun');
            if ~h.stop && any(strcmp(h.alasan, {'AMPLITUDO', 'WAKTU_HABIS', 'BATAS_PREDIKSI'})), break; end
            % 9 Des (alat2_04): baris akhir E tidak terbaca padahal ayunan bebas terekam utuh.
            % identifikasi tetap memakai rekaman seperti ini, jadi tidak perlu intervensi.
            if strcmp(h.alasan, 'TANPA_AKHIR') && ~isempty(h.data)
                tb = h.data(h.data(:, 3) == 2, 2)*1e-6;
                if numel(tb) > 1 && tb(end) - tb(1) >= 0.9*C.REKAM_AYUN_S
                    fprintf(2, '  Baris akhir tidak terbaca, tetapi ayunan bebas %.1f s utuh: dipakai.\n', tb(end) - tb(1));
                    h.alasan = 'AMPLITUDO';
                    break
                end
            end
            konteks = sprintf('Ayunan %d derajat ulangan %d', ampDeg, i);
            if intervensi(a, alasan_uji(h), konteks, 'ul') == 'l', break; end
        end
        switch h.alasan
            case 'WAKTU_HABIS'
                fprintf(2, '  Amplitudo %d derajat tidak tercapai dalam 15 s.\n', ampDeg);
                d = min(cap, d + 0.05);
                fprintf('  Duty pompa dinaikkan ke %.3f untuk ulangan berikutnya.\n', d);
            case 'BATAS_PREDIKSI'
                fprintf(2, '  Cart mencapai batas saat memompa; amplitudo mungkin lebih kecil dari target.\n');
        end
    end
end
end

%% ======================= ALAT BANTU =======================
function h = uji(a, perintah, batasS)
% Satu uji motor. Kegagalan komunikasi tidak menghentikan sesi: dikembalikan sebagai h.alasan
% (ESP32_RESET, TANPA_AKHIR, atau kode penolakan firmware) supaya pemanggil bisa memanggil intervensi.
o = alat.panel_kalibrasi();
g = mode_grafik();
o.langsung = ~isempty(g) && g.live;   % false: grafik digambar sesudah uji agar heartbeat tidak telat
try
    h = a.uji(perintah, batasS, true, o);
catch e
    if ~any(strcmp(e.identifier, {'alat:Ditolak', 'alat:TanpaJawaban'})), rethrow(e); end
    try, a.kirim('STOP'); catch, end
    if strcmp(e.identifier, 'alat:Ditolak'), kode = strtok(e.message, ','); else, kode = 'TANPA_JAWABAN'; end
    fprintf(2, '  ESP32 tidak menjalankan "%s": %s\n', perintah, e.message);
    h = struct('alasan', kode, 'n', 0, 'lewat', 0, 'data', zeros(0, 7), 'rusak', 0, 'stop', false);
    return
end
if o.langsung && a.jedaHbMaks > g.batas
    mode_grafik(false, g.batas);
    fprintf(2, ['  Jeda heartbeat %.0f ms > %.0f ms: grafik live DIMATIKAN untuk sisa kalibrasi\n' ...
        '  (grafik digambar sesudah tiap uji).\n'], 1e3*a.jedaHbMaks, 1e3*g.batas);
end
if strcmp(h.alasan, 'TANPA_AKHIR')
    % Data berhenti di tengah uji: biasanya ESP32 ter-reset saat motor menyala.
    boot = a.boot;
    try
        st = a.status();
        if ~strcmp(st.boot, boot), h.alasan = 'ESP32_RESET'; end
    catch
        h.alasan = 'ESP32_RESET';
    end
    h.stop = false;
end
end

function a2 = alasan_uji(h)
% Nama kegagalan satu uji untuk panduan intervensi.
if h.stop && any(strcmp(h.alasan, {'SAMPAI', 'BERGERAK', 'WAKTU_HABIS', 'AMPLITUDO', 'SELESAI', 'STOP_PENGGUNA'}))
    a2 = 'STOP_PENGGUNA';
elseif h.lewat
    a2 = 'BATAS_TERLEWATI';
else
    a2 = h.alasan;
end
end

function p = intervensi(a, alasan, konteks, pilihan)
% Uji gagal: motor dihentikan, panduan dicetak, lalu operator memilih langkah berikutnya.
% Sesi TIDAK dihentikan otomatis (keputusan tim 9 Des 2026).
% pilihan: 'u' = ulangi, 'l' = lewati uji ini; teks lain = sel {huruf, keterangan; ...}.
% 'b' = berhenti (sesi selesai, data tetap tersimpan) selalu tersedia.
try, a.kirim('STOP'); catch, end
if ischar(pilihan)
    daftar = {'u', 'ulangi'; 'l', 'lewati uji ini (datanya tidak dipakai identifikasi)'};
    pilihan = daftar(ismember(daftar(:, 1), num2cell(pilihan)), :);
end
pilihan(end+1, :) = {'a', 'cek titik nol: dorong cart ke ujung A, count dibandingkan dengan 0 (lalu pilih lagi)'};
pilihan(end+1, :) = {'b', 'berhenti: sesi selesai, data yang sudah direkam tetap tersimpan'};
fprintf(2, '\n  >>> PERLU INTERVENSI - %s: %s\n', konteks, alasan);
try
    [cx, ~] = a.posisi();
    [~, C] = sesi_aktif();
    if ~isempty(C)
        kpmm = 4*C.SPEK_CART_PPR/(C.SPEK_PULLEY_GIGI*C.SPEK_PITCH_MM);
        fprintf(2, '      Posisi cart: %d count = %.1f mm dari ujung A.\n', cx, cx/kpmm);
    end
catch
end
langkah = panduan(alasan);
disp('      Motor sudah dihentikan. Yang perlu dicek/dilakukan:');
for i = 1:numel(langkah), fprintf('       %d. %s\n', i, langkah{i}); end
for i = 1:size(pilihan, 1), fprintf('      [%s] %s\n', pilihan{i, 1}, pilihan{i, 2}); end
while true
    r = lower(strtrim(alat.tunggu(sprintf('Pilih (%s): ', strjoin(pilihan(:, 1)', '/')))));
    if ~any(strcmp(r, pilihan(:, 1))), continue; end
    if r ~= 'a', break; end
    cek_ujung_a(a);
end
p = r;
if p == 'b'
    error('auto:Gagal', '%s: %s (dihentikan operator)', konteks, alasan);
end
% ESP32 bisa ter-reset saat kegagalan apa pun: titik nol dan batas harus dipasang lagi.
boot = a.boot;
try
    st = a.status();
    reset = ~strcmp(st.boot, boot) || strcmp(alasan, 'ESP32_RESET');
catch
    reset = true;
end
if reset, pulihkan_reset(a); end
end

function L = panduan(alasan)
% Langkah untuk operator per jenis kegagalan.
listrik = 'Daya motor menyala? Jumper ENA terpasang? Kabel motor ke driver kencang?';
switch alasan
    case {'TIDAK_BERGERAK', 'ARAH_BELUM_TERBUKTI'}
        L = {listrik, ...
            'Cart terjepit atau rel sangat berat di posisi ini? Dorong cart dengan tangan (daya motor MATI).', ...
            'CAP sudah 1: jika tetap tidak bergerak, masalahnya listrik/mekanik, bukan program.'};
    case {'ARAH_SALAH', 'ARAH_TIDAK_KONSISTEN'}
        L = {'Encoder cart: kabel A/B kencang, pull-up 3,3 V terpasang, encoder tidak slip di porosnya.', ...
            'Belt pulley encoder tidak lepas/slip (cart bergerak tetapi count tidak berubah wajar).', ...
            'Kabel IN1/IN2 driver kencang. Ulangi: kedua arah diuji lagi dan tanda motor boleh dibalik lagi.'};
    case {'MACET', 'MACET_AWAL'}
        L = {'Cart tertahan titik berat di posisi ini (gesekan lebih besar dari duty uji).', ...
            'Daya motor MATI, dorong cart bolak-balik beberapa kali di daerah ini; bersihkan rel dan roda.', ...
            'Cek belt: terlalu tegang atau kendur, gigi pulley meloncat.', ...
            'Jika terjepit di ujung: MATIKAN daya, lepaskan dengan tangan.', ...
            'Saat uji step/ayun di duty rendah: duty itu memang di bawah u_b titik berat; pilih lewati.'};
    case {'BATAS_TERLEWATI', 'DI_LUAR_BATAS', 'TUJUAN_DI_LUAR_BATAS', 'HARUS_DI_TENGAH'}
        L = {'Cart di luar daerah aman atau tidak di tengah. Daya motor MATI, dorong cart ke tengah daerah aman.', ...
            'Jika sering melewati batas: TSTOP terlalu kecil (C.TSTOP_MS) atau duty uji terlalu besar.'};
    case {'HEARTBEAT_PUTUS', 'TANPA_HEARTBEAT'}
        L = {'MATLAB terlambat mengirim heartbeat. Tutup program lain, jangan klik/geser jendela saat uji.', ...
            'Jika berulang: C.GRAFIK_LANGSUNG = false. Kabel USB kencang, jangan lewat hub.'};
    case 'LOOP_TERLAMBAT'
        L = {'Loop ESP32 terlambat: biasanya noise encoder (interrupt berlebihan).', ...
            'Cek ground bersama ESP32-driver-catu daya, kabel encoder jauh dari kabel motor.'};
    case 'ESP32_RESET'
        L = {'Catu daya motor turun saat motor menyala, GND bersama ESP32-driver-catu daya, kabel USB/encoder dekat kabel motor.', ...
            'Jika pilih ulangi: titik nol cart dan sudut dipasang lagi (dorong cart ke ujung A, batang diam).'};
    case {'TANPA_AKHIR', 'TANPA_JAWABAN'}
        L = {'ESP32 berhenti menjawab. Cek kabel USB dan port COM (jangan dicabut).', ...
            'Jika lampu ESP32 mati/berkedip: catu daya. Ulangi setelah dicek.'};
    case 'STOP_PENGGUNA'
        L = {'Uji dihentikan dengan tombol STOP/SPASI. Pastikan sebabnya sudah aman sebelum mengulang.'};
    case 'BATANG_TIDAK_BEREAKSI'
        L = {'Encoder sudut: kabel kencang, pull-up terpasang, batang terkunci kencang di poros encoder.', ...
            'Batang bebas berayun (tidak terganjal kabel).'};
    case 'TANDA_TIDAK_KONSISTEN'
        L = {'Batang longgar di poros, atau masih berayun sebelum uji. Tahan sebentar lalu lepas sampai diam.', ...
            'Encoder sudut: kabel kencang, tidak ada transisi ilegal.'};
    case 'TIDAK_DIAM'
        L = {'Batang/cart terus bergetar: tahan batang sebentar lalu lepas pelan.', ...
            'Jika count terus berubah padahal diam: noise encoder (ground, pull-up, kabel).'};
    otherwise
        L = {sprintf('Alasan "%s" tidak dikenal: lihat README bagian "Jika uji gagal".', alasan), listrik};
end
end

function pulihkan_reset(a)
% Pasang lagi titik nol, tanda, CAP, TSTOP, dan batas setelah ESP32 ter-reset.
[S, C] = sesi_aktif();
k = S.konfig;
fprintf(2, '  ESP32 ter-reset: titik nol, batas, dan tanda hilang. Dipasang lagi sekarang.\n');
pantau(a, 'MATIKAN daya motor. Dorong cart ke UJUNG A sampai mentok, lalu Enter...');
a.tanya('REFX');
a.tanya('SIGN X 1');
if isfield(k, 'sm'), a.tanya(sprintf('SIGN M %d', k.sm)); end
if isfield(k, 'st'), a.tanya(sprintf('SIGN T %d', k.st)); end
a.tanya(sprintf('CAP %.4f', C.CAP));
a.tanya(sprintf('TSTOP %d', C.TSTOP_MS));
if isfield(k, 'lim'), a.tanya(sprintf('LIM %d %d', k.lim(1), k.lim(2))); end
pantau(a, 'Geser cart ke tengah daerah aman, biarkan batang menggantung, Enter...');
tunggu_diam(a, 'batang menggantung', 3);
a.tanya('ZEROT');
a.status();                 % catat ID boot baru
while ~alat.siap_motor(a), disp('  Ketik NYALA jika sudah siap (atau Ctrl+C).'); end
end

function cek_ujung_a(a)
% Cek count yang hilang: ujung A secara fisik = 0 count. Dicatat di titik_cek_nol.csv.
[S, C] = sesi_aktif();
kpmm = 4*C.SPEK_CART_PPR/(C.SPEK_PULLEY_GIGI*C.SPEK_PITCH_MM);
[cx0, ~] = a.posisi();
pantau(a, 'MATIKAN daya motor. Dorong cart ke UJUNG A sampai mentok, lalu Enter...');
[cx, ~] = a.posisi();
fprintf('  Count di ujung A: %d (seharusnya 0), selisih %.1f mm. Sebelum didorong: %d count.\n', ...
    cx, cx/kpmm, cx0);
reset = false;
if abs(cx) <= C.CEK_NOL_TOL
    disp('  Titik nol masih benar: count cart tidak hilang.');
else
    fprintf(2, ['  Count cart BERGESER %d count (%.1f mm). Penyebab yang mungkin: belt/pulley encoder slip\n' ...
        '  atau meloncat gigi, baut pulley/encoder longgar di poros, atau noise encoder (lihat transisi ilegal).\n' ...
        '  Jika slip saat perpindahan cepat: turunkan C.KE_DUTY_MAKS. Perbaiki mekaniknya sebelum lanjut.\n'], ...
        cx, cx/kpmm);
    reset = alat.ya('  Setel ulang titik nol di sini (ujung A = 0) dan pasang lagi batas aman');
    if reset
        a.tanya('REFX');
        a.tanya(sprintf('LIM %d %d', S.konfig.lim(1), S.konfig.lim(2)));
        disp('  Titik nol dan batas aman dipasang lagi.');
    end
end
S.titik('cek_nol', {'cx_ujung_A', 'cx_sebelum', 'disetel_ulang'}, {cx, cx0, double(reset)});
pantau(a, 'Geser cart ke tengah daerah aman dan NYALAKAN lagi daya motor, lalu Enter...');
end

function pantau(a, teks)
% Pengganti "tekan Enter" untuk langkah tangan: jendela real-time cx (count dan mm), sudut batang
% (count dan derajat), transisi ilegal, dan letak terhadap batas aman. Lanjut: Enter/Spasi di
% jendela itu atau tombol LANJUT. Tanpa tampilan (mis. -batch) kembali ke Enter di Command Window.
fprintf('  %s\n', teks);
if ~usejava('desktop') || ~feature('ShowFigureWindows')
    alat.tunggu('(Enter) ');
    return
end
[S, C] = sesi_aktif();
kpmm = 4*C.SPEK_CART_PPR/(C.SPEK_PULLEY_GIGI*C.SPEK_PITCH_MM);
kpr = 4*C.SPEK_PENDULUM_PPR;
if ~isempty(S) && isfield(S.konfig, 'lim'), lim = S.konfig.lim; else, lim = []; end
disp('  (jendela PANTAU: lihat angkanya di sana, lalu Enter/Spasi di jendela itu atau klik LANJUT)');
f = figure('Name', 'PANTAU posisi - motor mati', 'NumberTitle', 'off', 'MenuBar', 'none', ...
    'ToolBar', 'none', 'Color', 'w', 'Position', [200 200 640 330]);
setappdata(f, 'lanjut', false);
lanjut = @(~, ~) setappdata(f, 'lanjut', true);
f.KeyPressFcn = @(~, e) setappdata(f, 'lanjut', any(strcmp(e.Key, {'return', 'space'})));
f.CloseRequestFcn = @(~, ~) delete(f);
uicontrol(f, 'Style', 'text', 'Units', 'normalized', 'Position', [0.03 0.80 0.94 0.17], ...
    'String', teks, 'FontSize', 11, 'BackgroundColor', 'w', 'HorizontalAlignment', 'left');
isi = uicontrol(f, 'Style', 'text', 'Units', 'normalized', 'Position', [0.03 0.17 0.94 0.62], ...
    'FontName', 'Consolas', 'FontSize', 15, 'BackgroundColor', 'w', 'HorizontalAlignment', 'left');
uicontrol(f, 'Style', 'pushbutton', 'Units', 'normalized', 'Position', [0.70 0.03 0.27 0.12], ...
    'String', 'LANJUT (Enter)', 'FontSize', 11, 'Callback', lanjut);
figure(f);
while isvalid(f) && ~getappdata(f, 'lanjut')
    try
        p = a.tanya('GET', 'P');
        cx = str2double(p{2}); ct = str2double(p{3});
        sdt = mod(ct/kpr*360 + 180, 360) - 180;     % -180..180, 0 = menggantung, +/-180 = tegak
        baris = {sprintf('Cart   cx = %6d count = %7.1f mm', cx, cx/kpmm), ...
                 sprintf('Batang ct = %6d count = %7.1f derajat', ct, sdt), ...
                 sprintf('Transisi ilegal: cart %s, batang %s', p{4}, p{5})};
        if ~isempty(lim)
            if cx > lim(1) && cx < lim(2), letak = 'di DALAM'; else, letak = 'di LUAR'; end
            baris{end+1} = sprintf('Batas aman %d..%d count: %s', lim(1), lim(2), letak); %#ok<AGROW>
        end
        isi.String = baris;
    catch e
        isi.String = {'Tidak bisa membaca ESP32:', e.message};
    end
    drawnow;
    pause(0.1);
end
if isvalid(f), delete(f); end
end

function [S, C] = sesi_aktif(S, C)
% Sesi dan konstanta yang sedang dipakai (untuk intervensi dan pemulihan reset).
persistent s c
if nargin == 2, s = S; c = C; end
S = s; C = c;
end

function ke(a, tujuan, D)
% Pindah ke posisi tujuan dengan duty arah gerak itu (D = [arah +, arah -]).
konteks = sprintf('Pindah ke %d count', tujuan);
while true
    [cx, ~] = a.posisi();
    if abs(cx - tujuan) < 15, return; end
    d = D((tujuan < cx) + 1);
    [S, C] = sesi_aktif();
    cap = a.status().cap;
    if ~isempty(C), cap = min(cap, max(C.KE_DUTY_MAKS, d)); end
    % Titik berat (gesekan lebih besar dari u_b di tengah): jika MACET, coba lagi dengan duty
    % +0,1 sampai CAP (9 Des 2026: pindah ke 398 count macet pada duty 0,561).
    while true
        h = uji(a, sprintf('KE %d %.4f 15000', tujuan, d), 30);
        % Perpindahan ikut direkam (tipe 'pindah', diabaikan identifikasi): 9 Des count cart
        % bergeser ribuan count saat KE yang tidak tersimpan, sehingga penyebabnya tidak terlihat.
        if ~isempty(S), S.simpanUji(h, 'pindah', sign(tujuan - cx), d); end
        if h.stop || ~strcmp(h.alasan, 'MACET') || d >= cap - 1e-6, break; end
        d = min(d + 0.10, cap);
        fprintf('  Macet di titik berat; coba lagi dengan duty %.3f.\n', d);
        pause(0.3);
    end
    if ~h.stop && any(strcmp(h.alasan, {'SAMPAI', 'BATAS_PREDIKSI'})), return; end
    p = intervensi(a, alasan_uji(h), konteks, {'u', 'ulangi perpindahan'; ...
        'l', sprintf('lanjut: cart sudah kudorong tangan ke dekat %d count', tujuan)});
    if p == 'l', return; end
end
end

function ct = tunggu_diam(a, apa, kolom)
% Tunggu sampai count tidak berubah lebih dari 1 count selama 1,5 s.
% kolom: [2 3] = cart dan sudut (bawaan), 3 = sudut saja (cart sedang ditahan tangan).
if nargin < 3, kolom = [2 3]; end
t0 = tic; riwayat = []; ditulis = false;
while true
    [cx, ct] = a.posisi();
    riwayat(end+1, :) = [toc(t0), cx, ct]; %#ok<AGROW>
    riwayat = riwayat(riwayat(:, 1) >= riwayat(end, 1) - 1.5, :);
    if riwayat(end, 1) - riwayat(1, 1) >= 1.4 && all(max(riwayat(:, kolom), [], 1) - min(riwayat(:, kolom), [], 1) <= 1)
        return
    end
    if ~ditulis && toc(t0) > 3
        fprintf('  menunggu %s diam...\n', apa); ditulis = true;
    end
    if toc(t0) > 180
        p = intervensi(a, 'TIDAK_DIAM', sprintf('Menunggu %s diam (3 menit)', apa), ...
            {'u', 'tunggu lagi'; 'l', 'lanjut walau belum diam'});
        if p == 'l', return; end
        t0 = tic; riwayat = []; ditulis = false;
    end
    pause(0.1);
end
end

function ok = naik_cap(a, C)
st = a.status();
baru = min(C.CAP_MAKS, st.cap + 0.10);
ok = false;
if baru <= st.cap + 1e-6
    fprintf(2, '  Cart tidak bergerak sampai CAP maksimum %.2f. Cek daya, jumper ENA, kabel, dan mekanik.\n', st.cap);
    return
end
fprintf(2, '  Cart tidak bergerak sampai CAP %.2f.\n', st.cap);
disp('  Cek dulu: daya motor menyala? Cart terlihat bergerak tetapi tidak terbaca? (jika ya, JANGAN lanjut)');
if ~alat.ya(sprintf('  Naikkan CAP ke %.2f', baru)), return; end
a.tanya(sprintf('CAP %.4f', baru));
ok = true;
end

function n = nama_ujung(arah)
if arah < 0, n = 'ke A'; else, n = 'ke B'; end
end

function siapkan_grafik(a, C)
% Grafik live hanya jika laptop cukup cepat menggambar; diukur tanpa motor.
live = C.GRAFIK_LANGSUNG;
if live
    a.ukurGambar(alat.panel_kalibrasi(), 1);      % pemanasan: jendela pertama MATLAB selalu lambat
    w = a.ukurGambar(alat.panel_kalibrasi(), 3);
    if w > C.GAMBAR_MAKS_S
        fprintf(2, ['Grafik live terlalu lambat di laptop ini (jeda %.0f ms saat menggambar, batas %.0f ms).\n' ...
            'Grafik digambar sesudah tiap uji supaya heartbeat tidak telat.\n'], 1e3*w, 1e3*C.GAMBAR_MAKS_S);
        live = false;
    else
        fprintf('Grafik live aktif (jeda terlama %.0f ms saat menggambar, batas %.0f ms).\n', 1e3*w, 1e3*C.GAMBAR_MAKS_S);
    end
else
    disp('Grafik live dimatikan (C.GRAFIK_LANGSUNG = false): grafik digambar sesudah tiap uji.');
end
mode_grafik(live, C.JEDA_HB_TURUN_S);
end

function g = mode_grafik(live, batas)
% Simpan mode grafik selama satu kali auto_kalibrasi (dipakai fungsi uji).
persistent s
if nargin >= 1, s = struct('live', live, 'batas', batas); end
g = s;
end
