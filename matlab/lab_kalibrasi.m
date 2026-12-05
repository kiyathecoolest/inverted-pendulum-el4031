function lab_kalibrasi(port, sesi)
% LAB_KALIBRASI  Menu uji + pencatat data kalibrasi + grafik real-time (pasangan firmware/kalibrasi).
%
%   lab_kalibrasi('COM5', '2026-12-06_alat2')
%   lab_kalibrasi()                     % pilih port dari daftar, sesi = tanggal hari ini
%
% Semua data masuk ke data/<sesi>/. Jalankan SATU sesi sampai selesai: membuka ulang
% port biasanya me-reset ESP32, sehingga titik nol encoder hilang dan harus diulang.
%
% SAAT UJI MOTOR (jendela grafik aktif): tombol STOP / SPASI, atau Ctrl+C, untuk berhenti.
% Ini bukan pengganti pemutus daya motor. Siapkan pemutus fisik di dekat tangan.
if nargin < 1, port = ''; end
if nargin < 2 || isempty(sesi), sesi = [char(datetime('now', 'Format', 'yyyy-MM-dd')) '_alat1']; end

S = alat.Sesi(sesi);
a = alat.Alat(alat.pilih_port(port), 'kalibrasi');
tutup = onCleanup(@() a.tutup());
fprintf('Data disimpan di: %s\n', S.dir);

menu = {'Tanda kedua encoder', @menu_tanda; 'Ujung rel dan batas aman', @menu_rel; ...
        'Skala cart', @menu_skala_x; 'Skala sudut', @menu_skala_sudut; ...
        'Ayunan bebas', @menu_ayun; 'Arah motor', @menu_arah; ...
        'Deadzone', @menu_deadzone; 'Step motor', @menu_step; ...
        'Pengaturan CAP / TSTOP', @menu_atur; 'Cek hitungan hilang', @menu_cek_nol; ...
        'Ukuran fisik (timbangan, penggaris)', @menu_fisik};
while true
    try
        st = a.status();
        fprintf('\n=== boot %s | nol x %s | batas %s | arah motor %s ===\n', st.boot, ...
            ok(st.ref), ok(st.lim), ok(st.arah));
        for i = 1:size(menu, 1), fprintf(' %2d. %s\n', i, menu{i, 1}); end
        pilih = str2double(input('  0. Keluar\nPilih: ', 's'));
        if pilih == 0, break; end
        if isfinite(pilih) && pilih >= 1 && pilih <= size(menu, 1)
            menu{pilih, 2}(a, S);
        end
    catch e
        switch e.identifier
            case 'alat:Ditolak'
                fprintf(2, '  DITOLAK firmware: %s\n', e.message);
            case 'alat:TanpaJawaban'
                fprintf(2, '  %s. Cek port, kabel USB, dan firmware.\n', e.message);
                if ~alat.ya('  Coba lagi?'), break; end
            otherwise
                rethrow(e);
        end
    end
end
disp('Keluar.');
end

% =====================================================================
function t = ok(b)
if b, t = 'OK'; else, t = 'BELUM'; end
end

function h = uji(a, perintah, batas, motor)
o = alat.panel_kalibrasi();
o.langsung = ~motor;   % uji motor: grafik digambar sesudah uji agar heartbeat tidak telat
h = a.uji(perintah, batas, motor, o);
end

function [k, sisa, masalah] = cek_skala_x(titik)
% Cocokkan mm = k*cx + x0. Pemeriksaan yang sama ada di identifikasi.m (skala_cart).
k = []; sisa = []; masalah = '';
mm = titik(:, 1); cx = titik(:, 2);
if numel(mm) < 2 || max(mm) == min(mm)
    masalah = 'butuh minimal 2 posisi penggaris yang berbeda'; return
end
if max(cx) == min(cx)
    masalah = sprintf(['count cart tidak berubah (selalu %d). Cek apakah cart digeser, ' ...
        'lalu cek encoder cart dan kabelnya'], cx(1)); return
end
rm = mean(mm); rc = mean(cx);
k = sum((cx - rc).*(mm - rm))/sum((cx - rc).^2);
sisa = max(abs(mm - rm - k*(cx - rc)));
if k <= 0
    masalah = ['count tidak bertambah saat angka penggaris membesar. ' ...
        'Cek salah ketik, arah penggaris (membesar ke B), dan menu 1'];
elseif sisa > max(1, 0.05*(max(mm) - min(mm)))
    masalah = sprintf(['data tidak membentuk satu garis (sisa maksimum %.1f mm). Cek angka ' ...
        'penggaris, selip, encoder, dan apakah penggaris atau titik nol berubah'], sisa);
end
end

function masalah = cek_putaran(baris, n)
% baris: [target ct]. Pemeriksaan yang sama ada di identifikasi.m (cek_putaran).
TOL_PUTARAN = 0.05;
masalah = '';
if size(baris, 1) ~= 5 || ~isequal(baris(:, 1).', [0 n 0 -n 0])
    masalah = 'langkah belum lengkap'; return
end
k = (baris(2, 2) - baris(4, 2))/(2*n);   % count per putaran
if k <= 0
    masalah = 'count tidak bertambah ke arah + (cek arah putar dan menu 1)'; return
end
if any(abs(baris(:, 2) - k*baris(:, 1)) > TOL_PUTARAN*k)
    % Jangan sebut jumlah putaran: k dari percobaan yang salah juga ikut salah.
    masalah = sprintf(['count antar langkah tidak cocok (%s). Pastikan jumlah putaran benar ' ...
        'dan batang diputar balik di langkah 2 dan 4'], strjoin(compose('%d', baris(:, 2)), ', '));
end
end

% =====================================================================
function menu_tanda(a, S)
disp(newline + "[1] TANDA ENCODER - DAYA MOTOR MATI");
% Deadzone diukur pada resolusi dan frekuensi PWM ini, jadi keduanya ikut disimpan.
info = a.tanya('INFO', 'I');
S.simpanKonfig('duty_level', str2double(info{2}), 'pwm_hz', str2double(info{3}));
disp('Tempel label A dan B di kedua ujung rel. Arah +x selalu dari A ke B.');
uji_tanda = {'X', 'Geser cart beberapa cm ke arah B'; ...
    'T', 'Batang menggantung. Dorong ujung bawahnya ke arah B sekitar 20 derajat, lalu TAHAN'};
for u = 1:2
    kode = uji_tanda{u, 1};
    a.tanya(sprintf('SIGN %s 1', kode));
    beda = zeros(1, 3);
    for i = 1:3
        alat.tunggu(sprintf('(%d/3) Kembalikan ke posisi awal dan diamkan, lalu Enter...', i));
        [x0, t0] = a.posisi();
        alat.tunggu(sprintf('      %s, lalu Enter...', uji_tanda{u, 2}));
        [x1, t1] = a.posisi();
        if kode == 'X', beda(i) = x1 - x0; else, beda(i) = t1 - t0; end
        fprintf('        perubahan: %+d count\n', beda(i));
    end
    if min(abs(beda)) < 20
        fprintf(2, '  GAGAL: perubahan terlalu kecil. Cek encoder/kabel, lalu ulangi menu ini.\n');
        return
    end
    if ~(all(beda > 0) || all(beda < 0))
        fprintf(2, '  GAGAL: tanda berubah-ubah. Cek kabel kanal A/B encoder, lalu ulangi.\n');
        return
    end
    s = sign(beda(1));
    a.tanya(sprintf('SIGN %s %d', kode, s));
    if kode == 'X', S.simpanKonfig('sx', s); else, S.simpanKonfig('st', s); end
    fprintf('  Tanda %s = %+d\n', kode, s);
end
disp('  Lanjut ke menu 2 (titik nol dan batas harus diatur setelah tanda benar).');
end

function menu_rel(a, S)
disp(newline + "[2] UJUNG REL & BATAS AMAN - DAYA MOTOR MATI, geser cart dengan tangan");
disp('Batas aman diambil SEBELUM daerah berat/macet, bukan di ujung fisik.');
alat.tunggu('Dorong pelan ke ujung A sampai mentok, lalu Enter (posisi ini = 0)...');
a.tanya('REFX');
nama = {'ujung_A', 'aman_A', 'aman_B', 'ujung_B'};
teks = {'', 'geser ke arah B sampai cart mulai terasa RINGAN', ...
    'geser ke arah B sampai TEPAT SEBELUM mulai terasa berat', 'dorong pelan sampai mentok di ujung B'};
nilai = zeros(1, 4);
for i = 2:4
    alat.tunggu(sprintf('%s: %s, lalu Enter...', nama{i}, teks{i}));
    nilai(i) = a.posisi();
    fprintf('     %d count\n', nilai(i));
end
ulang = zeros(1, 3);
for i = 1:3
    alat.tunggu(sprintf('Cek titik nol (%d/3): geser ke tengah, dorong lagi ke ujung A, lalu Enter...', i));
    ulang(i) = a.posisi();
    fprintf('     %d count (idealnya mendekati 0)\n', ulang(i));
end
if ~(nilai(1) <= nilai(2) && nilai(2) < nilai(3) && nilai(3) <= nilai(4))
    fprintf(2, '  GAGAL: urutan posisi tidak masuk akal. Cek tanda x (menu 1), lalu ulangi.\n');
    return
end
baris = [nama(:), num2cell(nilai(:)); repmat({'nol_ulang'}, 3, 1), num2cell(ulang(:))];
S.titik('rel', {'nama', 'cx'}, baris);
a.tanya(sprintf('LIM %d %d', nilai(2), nilai(3)));
S.simpanKonfig('lim', [nilai(2), nilai(3)]);
disp('  Batas aman aktif. Kedua batas berlaku untuk semua uji motor.');
end

function menu_skala_x(a, S)
disp(newline + "[3] SKALA CART - DAYA MOTOR MATI");
disp('WAJIB ada penggaris di rel. Angkanya harus membesar ke arah B.');
disp('Pilih satu garis tepi cart sebagai penunjuk. Untuk setiap titik:');
disp('  geser cart -> baca penggaris -> ketik angkanya dalam mm (BUKAN nomor titik) -> Enter');
disp('Ambil minimal 5 posisi yang tersebar, maju lalu mundur, minimal 2 putaran.');
kolom = {'mm', 'cx'};
K = alat.Kotak();
K.isi = zeros(0, 2);
% Berhenti di tengah (Ctrl+C atau ESP32 tidak menjawab): data tetap dicatat terpisah.
simpanGagal = onCleanup(@() simpan_jika_batal(S, K, 'skala_x_gagal', kolom));
while true
    s = strtrim(input('  Angka penggaris (mm), atau kosong untuk selesai: ', 's'));
    if isempty(s), break; end
    mm = str2double(strrep(s, ',', '.'));
    if ~isfinite(mm), disp('  Masukkan angka.'); continue; end
    cx = a.posisi();
    fprintf('     %g mm -> %d count\n', mm, cx);
    b = K.isi;
    % Jarak kecil tidak diperiksa di sini karena bisa tertutup backlash.
    if ~isempty(b) && abs(mm - b(end, 1)) >= 5 && (mm - b(end, 1))*(cx - b(end, 2)) <= 0
        fprintf(2, '  ! PERIKSA: count tidak berubah sesuai arah penggaris. Pastikan cart digeser dan\n');
        fprintf(2, '    angkanya benar. Jika sudah, berhenti dan cek encoder cart sebelum uji motor.\n');
    end
    K.isi = [b; mm, cx];
end
K.selesai = true;
baris = K.isi;
if isempty(baris), return; end

f = fullfile(S.dir, 'titik_skala_x.csv');
lama = zeros(0, 2);
if isfile(f), lama = readmatrix(f); end
[k, sisa, masalah] = cek_skala_x(baris);
saran = 'Perbaiki penyebabnya, lalu ulangi menu 3.';
if isempty(masalah) && ~isempty(lama)   % MATLAB memakai semua titik, jadi gabungannya juga harus layak
    [k, sisa, masalah] = cek_skala_x([lama; baris]);
    if ~isempty(masalah)
        masalah = ['tidak cocok dengan titik yang sudah tersimpan: ' masalah];
        saran = 'Ulangi menu 3 di sesi baru agar data tidak tercampur.';
    end
end
if ~isempty(masalah)
    fprintf(2, '  TIDAK LAYAK: %s.\n', masalah);
    fprintf(2, '  Data dicatat terpisah dan TIDAK dipakai MATLAB. %s\n', saran);
    S.titik('skala_x_gagal', kolom, num2cell(baris));
    return
end
S.titik('skala_x', kolom, num2cell(baris));
fprintf('  Skala: %.2f count/mm, sisa maksimum %.2f mm (%d titik).\n', 1/k, sisa, size(lama, 1) + size(baris, 1));
if sisa > 1
    fprintf(2, '  ! PERIKSA: sisa > 1 mm. Cek baca penggaris, selip/backlash sabuk, dan titik nol.\n');
end
n = numel(unique([lama(:, 1); baris(:, 1)]));
if n < 5
    fprintf(2, '  ! PERIKSA: baru %d posisi berbeda, minimal 5 yang tersebar.\n', n);
end
end

function simpan_jika_batal(S, K, nama, kolom)
if ~K.selesai && ~isempty(K.isi)
    S.titik(nama, kolom, num2cell(K.isi));
end
end

function lengkap = ambil_putaran(a, n, K)
% Isi K.isi dengan [target ct]. Kembalikan false jika pengguna mengulang dari awal.
langkah = {0, 'Posisikan batang tepat di tanda acuan. Posisi ini menjadi 0.'; ...
    n, sprintf('Putar batang %d kali ke arah +.', n); ...
    0, sprintf('Putar BALIK %d kali ke arah -, sampai kembali ke posisi awal.', n); ...
    -n, sprintf('Putar %d kali LAGI ke arah -.', n); ...
    0, sprintf('Putar BALIK %d kali ke arah +, sampai kembali ke posisi awal.', n)};
lengkap = false;
for i = 1:5
    target = langkah{i, 1};
    fprintf('\n  Langkah %d/4: %s\n', i - 1, langkah{i, 2});
    if i > 1
        fprintf('  Posisi akhir = %+d putaran dari posisi awal. Tepatkan di tanda.\n', target);
    end
    jawab = input('  Sudah? Tekan Enter. Salah putar? Ketik u untuk ulang dari awal: ', 's');
    if strcmpi(strtrim(jawab), 'u'), return; end
    if i == 1, a.tanya('ZEROT'); end
    [~, ct] = a.posisi();
    K.isi = [K.isi; target, ct];
    fprintf('     %d count\n', ct);
end
lengkap = true;
end

function menu_skala_sudut(a, S)
disp(newline + "[4] SKALA SUDUT - DAYA MOTOR MATI, tahan cart");
kolom = {'percobaan', 'putaran', 'ct'};
f = fullfile(S.dir, 'titik_skala_sudut.csv');
terakhir = 0;
if isfile(f)
    T = readtable(f);
    if ~isequal(T.Properties.VariableNames, kolom)
        disp('  Sesi ini memakai format data lama. Mulai sesi baru agar data tidak tercampur.');
        return
    end
    if height(T), terakhir = max(T.percobaan); end
end
disp('Gunakan tanda tetap (batang menggantung diam atau garis acuan) sebagai posisi 0.');
disp('Arah + = ujung bawah batang MULAI bergerak ke B. Arah - = sebaliknya.');
disp('Target dihitung dari posisi awal. Kembali ke 0 berarti batang HARUS diputar balik.');
disp('Pertanyaan berikut hanya meminta angka. JANGAN memutar batang dulu.');
n = alat.angka('  Berapa putaran untuk setiap arah', 5, true);
if n < 1 || n > 20
    disp('  Isi 1 sampai 20. Pilih menu 4 lagi.');
    return
end
while true
    no = terakhir + 1;
    fprintf('\n  === Percobaan %d ===\n', no);
    K = alat.Kotak();
    K.isi = zeros(0, 2);
    % Percobaan yang gagal atau berhenti di tengah tetap dicatat.
    simpan = onCleanup(@() simpan_putaran(S, K, no, kolom));
    lengkap = ambil_putaran(a, n, K);
    clear simpan
    if ~isempty(K.isi), terakhir = no; end
    if ~lengkap
        disp('  Dibatalkan dan TIDAK dipakai.');
        if ~alat.ya('  Mulai lagi dari awal?'), return; end
        continue
    end
    masalah = cek_putaran(K.isi, n);
    if ~isempty(masalah)
        fprintf(2, '  Percobaan %d TIDAK LAYAK dan tidak dipakai:\n   - %s\n', no, masalah);
    else
        k = (K.isi(2, 2) - K.isi(4, 2))/(2*n);
        fprintf('  Percobaan %d LAYAK: %.1f count/putaran.\n', no, k);
        disp('  Cocokkan dengan label encoder: salah hitung yang selalu sama tidak terdeteksi.');
    end
    disp('  Ambil minimal 2 percobaan yang layak.');
    if ~alat.ya('  Ambil percobaan lagi?'), return; end
end
end

function simpan_putaran(S, K, no, kolom)
if ~isempty(K.isi)
    S.titik('skala_sudut', kolom, num2cell([repmat(no, size(K.isi, 1), 1), K.isi]));
end
end

function menu_ayun(a, S)
disp(newline + "[5] AYUNAN BEBAS - DAYA MOTOR MATI, cart DIKLEM (jangan jepit sabuk/batang)");
disp('Perekaman dimulai SEBELUM batang dilepas. Analisis membuang bagian awalnya.');
durasi = alat.angka('  Lama rekam (detik)', 30);
ulang = alat.angka('  Jumlah ulangan', 5, true);
alat.tunggu('Diamkan batang menggantung sampai benar-benar diam, lalu Enter (theta = 0)...');
a.tanya('ZEROT');
for i = 1:ulang
    alat.tunggu(sprintf(['(%d/%d) Simpangkan 10-15 derajat dan TAHAN, lalu Enter. ' ...
        'Lepaskan tanpa mendorong setelah muncul ''MEREKAM''...'], i, ulang));
    disp('  MEREKAM - lepaskan sekarang');
    S.simpanUji(uji(a, sprintf('REC %d', round(durasi*1000)), durasi + 5, false), 'ayun');
    alat.tunggu('Tunggu batang berhenti SENDIRI (untuk cek titik nol), lalu Enter...');
    [~, ct] = a.posisi();
    S.titik('nol_sudut', {'ct'}, {ct});
end
end

function menu_arah(a, S)
disp(newline + "[6] ARAH MOTOR - letakkan cart di TENGAH batas aman");
if ~alat.siap_motor(a), return; end
for percobaan = 1:2
    hasil = cell(1, 2);
    arahList = [1 -1];
    for j = 1:2
        arah = arahList(j);
        alat.tunggu(sprintf('Perintah %+d: geser cart ke tengah, jauhkan tangan, lalu Enter...', arah));
        h = uji(a, sprintf('DIR %d', arah), 20, true);
        S.simpanUji(h, 'arah', arah);
        hasil{j} = h.alasan;
        if ~any(strcmp(h.alasan, {'ARAH_BENAR', 'ARAH_SALAH'}))
            fprintf(2, '  Uji berhenti: %s. Cari penyebabnya sebelum mengulang.\n', h.alasan);
            disp('  Jika TIDAK_BERGERAK: cek daya/wiring/encoder dulu, baru naikkan CAP bertahap.');
            return
        end
    end
    if all(strcmp(hasil, 'ARAH_BENAR'))
        st = a.status();
        S.simpanKonfig('sm', st.sm);
        disp('  Arah motor TERBUKTI benar di kedua arah.');
        return
    end
    if ~all(strcmp(hasil, 'ARAH_SALAH'))
        fprintf(2, '  GAGAL: hasil kedua arah tidak konsisten. Cek IN1/IN2, driver, dan encoder.\n');
        return
    end
    if percobaan == 2
        fprintf(2, '  GAGAL: masih salah setelah tanda dibalik. Cek wiring.\n');
        return
    end
    disp('  Motor terbalik di kedua arah. Tanda motor dibalik lewat program, kabel tetap.');
    st = a.status();
    a.tanya(sprintf('SIGN M %d', -st.sm));
end
end

function menu_deadzone(a, S)
disp(newline + "[7] DEADZONE - batang menggantung diam");
disp('Ambil minimal 5 posisi yang tersebar di daerah aman.');
if ~alat.siap_motor(a), return; end
ulang = alat.angka('  Ulangan per arah di tiap posisi', 5, true);
while true
    if ~alat.ya('  Uji satu posisi lagi?'), return; end
    alat.tunggu('Geser cart ke posisi uji, diamkan batang, jauhkan tangan, lalu Enter...');
    for i = 1:ulang
        for arah = [1 -1]   % bolak-balik supaya kembali ke dekat posisi awal
            h = uji(a, sprintf('DZ %d', arah), 20, true);
            S.simpanUji(h, 'deadzone', arah);
            if h.stop || ~any(strcmp(h.alasan, alat.Sesi.alasanValid('deadzone')))
                fprintf(2, '  Dihentikan: %s\n', h.alasan);
                return
            end
            pause(1.0);
        end
    end
end
end

function menu_step(a, S)
disp(newline + "[8] STEP MOTOR - mulai dari duty kecil, naik bertahap");
st = a.status();
rentang = st.maks - st.min;
disp('Duty (0-1) harus di atas deadzone dan tidak melebihi CAP (menu 9).');
s = input('  Daftar duty dari kecil ke besar, pisahkan dengan spasi (contoh format: 0.10 0.20): ', 's');
daftar = str2double(split(strtrim(strrep(s, ',', '.'))));
if isempty(strtrim(s)), return; end
if any(~isfinite(daftar))
    disp('  Daftar duty tidak valid.');
    return
end
daftar = unique(round(abs(daftar), 4)).';
if daftar(1) < 0.04 || daftar(end) > st.cap
    fprintf('  Duty harus antara 0.04 dan CAP %.3f.\n', st.cap);
    return
end
durasi = alat.angka('  Lama motor menyala (ms, 50-1500)', 400, true);
if alat.ya('  Akhiri dengan motor DILEPAS (coast)? t = direm'), henti = 'L'; else, henti = 'R'; end
ulang = alat.angka('  Ulangan per duty per arah', 3, true);
if ~alat.siap_motor(a), return; end
for duty = daftar
    fprintf('\n  === Duty %.3f ===\n', duty);
    for i = 1:ulang
        for arah = [1 -1]
            if arah > 0, sisi = 'A'; else, sisi = 'B'; end
            while true
                alat.tunggu(sprintf(['Arah %+d: geser cart ke dekat batas aman %s, diamkan batang, ' ...
                    'jauhkan tangan, Enter...'], arah, sisi));
                cx = a.posisi();
                if arah > 0, jarak = cx - st.min; else, jarak = st.maks - cx; end
                if jarak > 0 && jarak < 0.35*rentang, break; end
                fprintf('  Posisi %d belum cocok (harus di dalam batas dan dekat sisi awal).\n', cx);
            end
            h = uji(a, sprintf('STEP %.4f %d %s', arah*duty, durasi, henti), 10, true);
            S.simpanUji(h, 'step', arah, duty, henti);
            if h.stop || h.lewat || ~any(strcmp(h.alasan, alat.Sesi.alasanValid('step')))
                fprintf(2, '  Rangkaian uji dihentikan. Periksa penyebabnya sebelum lanjut.\n');
                return
            end
        end
    end
    if duty ~= daftar(end) && ~alat.ya('  Jarak berhenti aman? Lanjut ke duty berikutnya')
        return
    end
end
end

function menu_atur(a, S)
st = a.status();
fprintf('\n[9] PENGATURAN  (CAP duty %.3f, TSTOP %d ms)\n', st.cap, st.tstop);
disp('Naikkan CAP sedikit demi sedikit. TSTOP: pakai saran MATLAB setelah uji step.');
cap = alat.angka('  CAP duty (0.04-1)', st.cap);
tstop = alat.angka('  TSTOP ms (30-500)', st.tstop, true);
if tstop < st.tstop && ~alat.ya('  TSTOP lebih kecil = cart berhenti LEBIH DEKAT ke batas. Yakin?')
    tstop = st.tstop;
end
a.tanya(sprintf('CAP %.4f', cap));
a.tanya(sprintf('TSTOP %d', tstop));
S.simpanKonfig('cap', cap, 'tstop', tstop);
end

function menu_fisik(~, S)
disp(newline + "[11] UKURAN FISIK - tidak memakai ESP32, DAYA MOTOR MATI");
disp('Dipakai model dua arah (pendulum.fisik). Isi dari hasil ukur, BUKAN dari angka lama.');
disp('Setiap besaran diukur 3 kali; rata-ratanya yang disimpan.');
disp('  M = massa cart + semua yang ikut bergerak lurus dengan cart, TANPA batang (lepas batang dulu).');
disp('      Sabuk dan rotor motor tidak ikut ditimbang; pengaruhnya diuji lewat variasi parameter.');
disp('  m = massa batang (beserta poros/baut yang ikut berputar).');
disp('  L = panjang batang dari sumbu poros sampai ujung bawah.');
disp('  l = sumbu poros sampai pusat massa: letakkan batang di atas tepi tajam/jari sampai seimbang,');
disp('      lalu ukur dari titik seimbang ke sumbu poros.');
item = {'massa_cart_kg', 'M (kg)'; 'massa_batang_kg', 'm (kg)'; 'panjang_batang_m', 'L (m)'; 'l_pm_m', 'l (m)'};
baris = cell(0, 4);
nilai = zeros(1, size(item, 1));
for i = 1:size(item, 1)
    u = zeros(1, 3);
    for j = 1:3
        u(j) = alat.angka(sprintf('  %s, ukuran ke-%d', item{i, 2}, j));
    end
    if any(u <= 0)
        fprintf(2, '  GAGAL: nilai harus positif. Ulangi menu 11.\n');
        return
    end
    if (max(u) - min(u)) > 0.05*mean(u)
        fprintf(2, '  ! PERIKSA: sebaran %s lebih dari 5%%. Ukur ulang jika tidak yakin.\n', item{i, 2});
    end
    nilai(i) = mean(u);
    baris = [baris; repmat(item(i, 1), 3, 1), num2cell((1:3).'), num2cell(u(:)), ...
        repmat({nilai(i)}, 3, 1)]; %#ok<AGROW>
end
if nilai(4) >= nilai(3)
    fprintf(2, '  GAGAL: l harus lebih kecil dari L. Cek titik ukur, lalu ulangi menu 11.\n');
    return
end
S.titik('fisik', {'besaran', 'ulangan', 'nilai', 'rata_rata'}, baris);
S.simpanKonfig(item{1, 1}, nilai(1), item{2, 1}, nilai(2), item{3, 1}, nilai(3), item{4, 1}, nilai(4));
fprintf('  Tersimpan: M = %.4f kg, m = %.4f kg, L = %.4f m, l = %.4f m\n', nilai);
fprintf('  Pembanding batang seragam: l = L/2 = %.4f m (bukan acuan; batang dengan poros/baut tidak seragam).\n', ...
    nilai(3)/2);
end

function menu_cek_nol(a, S)
disp(newline + "[10] CEK HITUNGAN HILANG - DAYA MOTOR MATI, setelah uji motor");
alat.tunggu('Dorong cart ke ujung A seperti saat menetapkan titik nol, lalu Enter...');
cx = a.posisi();
fprintf('  Posisi: %d count. Bandingkan dengan sebaran ''nol_ulang'' dari menu 2.\n', cx);
S.titik('cek_nol', {'cx'}, {cx});
end
