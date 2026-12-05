function lab_kendali(port, sesi)
% LAB_KENDALI  Menu uji kendali + pencatat CSV + grafik real-time (pasangan firmware/kendali).
%
%   lab_kendali('COM5', '2026-12-05_alat1')
%   lab_kendali()                       % pilih port dari daftar, sesi = tanggal hari ini
%
% Data masuk ke data/<sesi>/kendali/. SEMUA percobaan dicatat di indeks.csv,
% termasuk yang gagal, supaya tingkat keberhasilannya jujur.
%
% SAAT UJI (jendela grafik aktif): tombol STOP / SPASI = berhenti,
% tombol "Tandai gangguan" / G = tandai waktu gangguan, Ctrl+C = berhenti.
% Siapkan pemutus daya motor fisik di dekat tangan.
if nargin < 1, port = ''; end
if nargin < 2 || isempty(sesi), sesi = [char(datetime('now', 'Format', 'yyyy-MM-dd')) '_alat1']; end

S = alat.Sesi(sesi, 'kendali');
a = alat.Alat(alat.pilih_port(port), 'kendali');
tutup = onCleanup(@() a.tutup());
fprintf('Data disimpan di: %s\n', S.dir);

menu = {'Titik nol dan cek tanda', @menu_siap; 'Arah motor', @menu_arah; ...
        'Open-loop + gangguan', @menu_open; 'Uji kering (motor mati)', @menu_kering; ...
        'Balancing, angkat manual', @menu_balance; 'Swing-up + balancing', @menu_swing; ...
        'Pengaturan CAP / AMP', @menu_atur};
while true
    try
        st = a.status();
        fprintf('\n=== ID parameter: %s ===\n', st.id);
        if ~st.terisi
            fprintf(2, 'PARAMETER KOSONG: jalankan ekspor_parameter di MATLAB, lalu upload ulang.\n');
        end
        fprintf('nol x %s | nol theta %s | tanda theta %s | arah motor %s | CAP duty %.3f | AMP %d%%\n', ...
            ok(st.ref), ok(st.nol_t), ok(st.cek_t), ok(st.arah), st.cap, st.amp);
        fprintf('izin: C1 %s, C2 %s, swing-up %s\n', ok(st.bal(1)), ok(st.bal(2)), ok(st.swing));
        for i = 1:size(menu, 1), fprintf(' %d. %s\n', i, menu{i, 1}); end
        pilih = str2double(input(' 0. Keluar\nPilih: ', 's'));
        if pilih == 0, break; end
        if isfinite(pilih) && pilih >= 1 && pilih <= size(menu, 1)
            menu{pilih, 2}(a, S);
        end
    catch e
        switch e.identifier
            case 'alat:Ditolak'
                fprintf(2, '  DITOLAK firmware: %s\n', e.message);
            case 'alat:TanpaJawaban'
                fprintf(2, '  %s. Cek port dan pastikan firmware KENDALI yang terpasang.\n', e.message);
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

function h = jalankan(a, S, nama, perintah, ctrl, durasi, batas, motor)
% Jalankan satu uji, simpan log-nya, dan catat hasilnya apa pun hasilnya.
st = a.status();
o = alat.panel_kendali();
pesan = containers.Map({3, 8, 4, 5}, {'Angkat batang sampai tegak, lalu tahan diam...', ...
    '>>> LEPASKAN SEKARANG, lalu jauhkan tangan <<<', 'Swing-up...', 'BALANCING'});
modeLalu = alat.Kotak();
modeLalu.isi = NaN;
o.saatData = @(blok) tampilkan(blok, modeLalu, pesan);
disp('  Jendela grafik: STOP / SPASI = berhenti, G = tandai gangguan.');

h = a.uji(perintah, batas, motor, o);
data = h.data;
berkas = sprintf('%s_C%d_%s.csv', nama, ctrl, char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
alat.tulis_csv(fullfile(S.dir, berkas), o.kolom, data);

MODE_BALANCE = 5;
nB = 0; diAkhir = false; dtMaks = 0; tanda = 0; ilegal = 0;
if ~isempty(data)
    nB = sum(data(:, 3) == MODE_BALANCE);
    % Mode setelah pengereman (7) diabaikan: yang dinilai adalah mode sebelum uji berakhir.
    aktif = data(data(:, 3) ~= 7, 3);
    diAkhir = ~isempty(aktif) && aktif(end) == MODE_BALANCE;
    if size(data, 1) > 1, dtMaks = max(data(2:end, 19)); end
    tanda = data(end, 21);
    ilegal = data(end, 20);
end
lama = nB*0.01;
fprintf('  Hasil: %s | balancing %.2f s | sampel %d/%d | dt maks %.2f ms\n', h.alasan, lama, ...
    size(data, 1), h.n, dtMaks/1000);
if ilegal > 0
    fprintf(2, '  ! Ada transisi encoder ilegal: posisi/sudut mungkin salah. Ulangi menu 1.\n');
end
if h.lewat
    fprintf(2, '  ! Cart melewati batas aman. Jangan ulangi sebelum penyebabnya jelas.\n');
end
catatan = strtrim(input('  Catatan (kondisi awal, jenis gangguan, dll): ', 's'));

kolomIndeks = {'berkas', 'uji', 'ctrl', 'cap', 'amp', 'id_parameter', 'alasan', 'durasi_s', ...
    'n_harap', 'n_terima', 'rusak', 'lewat_batas', 'lama_balance_s', 'balance_di_akhir', ...
    'dt_maks_us', 'jumlah_tanda', 'catatan'};
alat.tambah_csv(fullfile(S.dir, 'indeks.csv'), kolomIndeks, {berkas, nama, ctrl, st.cap, st.amp, ...
    st.id, h.alasan, durasi, h.n, size(data, 1), h.rusak, h.lewat, sprintf('%.2f', lama), ...
    double(diAkhir), round(dtMaks), tanda, catatan});
fprintf('  tersimpan: %s\n', berkas);
end

function tampilkan(blok, modeLalu, pesan)
for i = 1:size(blok, 1)
    m = blok(i, 3);
    if ~isequal(m, modeLalu.isi)
        modeLalu.isi = m;
        if isKey(pesan, m)
            fprintf('  %6.2f s  %s\n', blok(i, 2)/1e6, pesan(m));
        end
    end
end
end

function c = pilih_ctrl()
while true
    c = alat.angka('  Controller (1 = EMA, 2 = observer)', 1, true);
    if any(c == [1 2]), return; end
end
end

function d = durasi_ms(s)
d = round(s*1000);
end

% =====================================================================
function menu_siap(a, ~)
disp(newline + "[1] TITIK NOL DAN CEK TANDA - DAYA MOTOR MATI");
alat.tunggu('Dorong cart pelan ke ujung A sampai mentok, lalu Enter...');
a.tanya('REFX');
alat.tunggu('Geser cart ke dalam daerah aman. Diamkan batang menggantung, lalu Enter...');
cx = a.posisi();
st = a.status();
if ~(st.min < cx && cx < st.maks)
    fprintf(2, '  GAGAL: posisi %d di luar batas %d..%d.\n', cx, st.min, st.maks);
    disp('  Ulangi menu ini. Jika tetap gagal, cek encoder cart dan parameter.');
    return
end
a.tanya('ZEROT');
alat.tunggu('Dorong ujung bawah batang ke arah B sekitar 20-30 derajat dan TAHAN, lalu Enter...');
try
    a.tanya('CEKT');
    disp('  Tanda theta BENAR.');
catch e
    if ~strcmp(e.identifier, 'alat:Ditolak'), rethrow(e); end
    fprintf(2, '  GAGAL: %s. Cek kabel encoder sudut dan parameter. Motor tetap terkunci.\n', e.message);
end
end

function menu_arah(a, S)
disp(newline + "[2] ARAH MOTOR - cart di TENGAH daerah aman");
if ~alat.siap_motor(a), return; end
for arah = [1 -1]
    alat.tunggu(sprintf('Perintah %+d: cart di tengah, tangan menjauh, lalu Enter...', arah));
    h = jalankan(a, S, 'arah', sprintf('DIR %d', arah), 0, 0, 20, true);
    if ~strcmp(h.alasan, 'ARAH_BENAR')
        fprintf(2, '  Arah BELUM terbukti. Jangan membalik kabel; cek penyebab dan parameter dulu.\n');
        return
    end
end
disp('  Arah motor benar untuk kedua arah.');
end

function menu_open(a, S)
disp(newline + "[3] OPEN-LOOP + GANGGUAN - motor tidak pernah menyala, DAYA MOTOR MATI");
disp('Contoh: tahan batang tegak, mulai rekam, lepaskan; atau sentil batang yang menggantung.');
durasi = alat.angka('  Lama rekam (s, 1-60)', 10);
alat.tunggu('Siapkan posisi awal, lalu Enter...');
jalankan(a, S, 'openloop', sprintf('OPEN %d', durasi_ms(durasi)), 0, durasi, durasi + 5, false);
end

function menu_kering(a, S)
disp(newline + "[4] UJI KERING - controller dihitung, motor tidak pernah menyala, DAYA MOTOR MATI");
disp('Gerakkan cart dan batang dengan tangan. Di log, ''duty'' adalah duty yang AKAN dikirim.');
disp('Saat batang dekat tegak: miring ke +x (phi negatif) harus menghasilkan duty positif.');
c = pilih_ctrl();
durasi = alat.angka('  Lama rekam (s, 1-60)', 15);
alat.tunggu('Enter untuk mulai...');
jalankan(a, S, 'kering', sprintf('KERING %d %d', c, durasi_ms(durasi)), c, durasi, durasi + 5, false);
end

function menu_balance(a, S)
disp(newline + "[5] BALANCING DENGAN ANGKAT MANUAL");
c = pilih_ctrl();
durasi = alat.angka('  Lama balancing (s, 1-120)', 10);
disp('Satu orang mengangkat batang dari UJUNGNYA, satu orang memegang pemutus daya.');
disp('1. Angkat batang sampai tegak (+/-3 deg) dan tahan diam.');
disp('2. Setelah muncul LEPASKAN SEKARANG, lepaskan tanpa mendorong dan jauhkan tangan.');
disp('3. Motor aktif setelah batang mulai miring sendiri. Gerakan tangan yang cepat juga');
disp('   bisa terbaca sebagai lepas, jadi tangan harus selalu jauh dari jalur cart.');
if ~alat.siap_motor(a), return; end
alat.tunggu('Cart di tengah, tangan jauh dari jalur cart. Enter, lalu angkat batang...');
jalankan(a, S, 'balance', sprintf('BAL %d %d', c, durasi_ms(durasi)), c, durasi, durasi + 40, true);
end

function menu_swing(a, S)
st = a.status();
disp(newline + "[6] SWING-UP + BALANCING");
if ~st.swing
    disp('  Swing-up masih DIKUNCI. Simulasi C1 dan C2 harus lulus semua variasi, lalu ekspor ulang.');
    return
end
fprintf('  AMP sekarang %d%%. Naikkan bertahap lewat menu 7.\n', st.amp);
disp('  AMP kecil belum tentu bisa mencapai posisi tegak. Nilai itu untuk mengecek gerak dulu.');
if ~alat.ya('  Balancing dengan angkat manual sudah berhasil untuk controller ini?')
    disp('  Selesaikan menu 5 dulu.');
    return
end
c = pilih_ctrl();
durasi = alat.angka('  Lama uji total (s, 1-120)', 30);
disp('  Area putaran batang (360 derajat) harus kosong.');
if ~alat.siap_motor(a), return; end
alat.tunggu('Cart di tengah, batang diam menggantung, semua orang menjauh. Enter...');
jalankan(a, S, 'swingup', sprintf('SWING %d %d', c, durasi_ms(durasi)), c, durasi, durasi + 5, true);
end

function menu_atur(a, ~)
st = a.status();
fprintf('\n[7] PENGATURAN (CAP duty %.3f, AMP %d%%)\n', st.cap, st.amp);
disp('CAP tidak bisa melebihi duty tertinggi yang diuji di kedua arah saat kalibrasi.');
a.tanya(sprintf('CAP %.4f', alat.angka('  CAP duty (0-1)', st.cap)));
a.tanya(sprintf('AMP %d', alat.angka('  AMP swing-up (10-100%)', st.amp, true)));
end
