function uji_nonlinear(port, sesi)
% UJI_NONLINEAR  Pengukuran cepat parameter NONLINEAR, tanpa kalibrasi.
%   uji_nonlinear('COM5', '2026-12-10_alat2_nl')
%
% Firmware: firmware/uji_nonlinear (BUKAN firmware kalibrasi). Tidak ada uji tanda encoder,
% cari ujung rel, skala, atau titik nol di ujung A. Data disimpan MENTAH (count, duty) ke
% data/<sesi>/; tanda dan skala ditentukan saat analisis. Tidak mengubah identifikasi.m
% atau parameter.json yang sudah ada.
%
% Urutan (sekitar 10 menit):
%   0. Cart digeser ke tengah daerah aman, batang menggantung diam -> NOL.
%   1. Ayunan bebas amplitudo besar (lepas dari sekitar 90 deg), cart ditahan rem motor:
%      redaman viskos b_theta, Coulomb T_k, kuadratik b_2.
%   2. Deadzone naik-turun di beberapa posisi, kedua arah: u_b (mulai bergerak) dan
%      u_c (berhenti saat duty diturunkan), termasuk perubahannya sepanjang rel.
%      Uji pertama juga menentukan arah duty -> +x secara otomatis.
%   3. Step beberapa duty, kedua arah, diakhiri motor DILEPAS (coast): peta motor V(u), T(u)
%      dan gesekan coast (fc_lepas, fv_lepas).
%
% Berhenti: Ctrl+C (motor dihentikan). Ini BUKAN pengganti pemutus daya motor fisik.

% ===================== Nilai yang bisa diubah =====================
C.VERSI_FIRMWARE = 1;
C.COUNT_PER_MM = 24;      % spek: 600 PPR x 4 / (20 gigi x 5 mm), hanya untuk batas aman & tampilan
C.COUNT_PER_PUTARAN = 4000; % spek encoder batang 1000 PPR x 4, hanya untuk tampilan
C.N_AYUN = 2;             % ayunan bebas (sisi kiri lalu kanan)
C.AYUN_S = 25;            % lama rekam per ayunan
C.DZ_LAJU = 0.13;         % duty per detik (sama dengan firmware kalibrasi)
C.DZ_POSISI = [0 -0.6 -0.3 0.3 0.6];  % posisi uji deadzone, pecahan setengah lebar daerah aman
C.DZ_ULANG = 1;           % ulangan per posisi per arah
C.STEP_DUTY = [0.5 0.6 0.7 0.85 1.0]; % duty step (mentah, besar)
C.STEP_ULANG = 2;         % ulangan per duty per arah
C.STEP_MULAI = 0.8;       % step mulai dari -0.8 x setengah lebar (sisi belakang)
C.STEP_UJUNG = 0.1;       % motor dilepas saat cart melewati +0.1 x setengah lebar; sisanya coast
C.STEP_MS = 2000;         % batas waktu motor menyala
C.KICK_MS = 40;           % duty 1 selama ini jika duty step di bawah u_b (gesekan statik)
C.KE_MS = 8000;           % batas waktu pindah posisi
% ==================================================================

if nargin < 2 || isempty(sesi)
    error('Pakai: uji_nonlinear(''COM5'', ''2026-12-10_alat2_nl'')');
end
akar = fileparts(mfilename('fullpath'));
folder = fullfile(akar, '..', 'data', sesi);
if ~exist(folder, 'dir'), mkdir(folder); end
fprintf('Data disimpan di %s\n', folder);

s = serialport(port, 921600, 'Timeout', 1);
buf = '';
tutupNanti = onCleanup(@() tutup());
pause(1.5);
flush(s);

% ---------- Cek firmware ----------
L = tanya('INFO', 'I,', 3);
f = strsplit(L, ',');
if numel(f) < 5 || ~strcmp(f{5}, 'NONLINEAR') || str2double(f{4}) ~= C.VERSI_FIRMWARE
    error('Firmware di ESP32 bukan uji_nonlinear versi %d (jawaban: %s). Upload firmware/uji_nonlinear.', ...
        C.VERSI_FIRMWARE, L);
end
info.duty_level = str2double(f{2});
info.pwm_hz = str2double(f{3});

% ---------- Batas aman ----------
setengah_mm = [];
while isempty(setengah_mm) || ~isscalar(setengah_mm) || setengah_mm < 20 || setengah_mm > 400
    setengah_mm = input(['Setengah lebar daerah aman dari TENGAH (mm), diukur dengan penggaris,\n' ...
        'jauh dari ujung rel yang macet (mis. 100): ']);
end
lim = round(setengah_mm*C.COUNT_PER_MM);

K = struct('tanggal', datestr(now, 'yyyy-mm-dd HH:MM:SS'), 'firmware', 'uji_nonlinear', ...
    'versi_firmware', C.VERSI_FIRMWARE, 'duty_level', info.duty_level, 'pwm_hz', info.pwm_hz, ...
    'setengah_mm', setengah_mm, 'lim_count', lim, 'arah_duty_plus_x', 0, 'C', C, ...
    'catatan', 'cx, ct mentah relatif titik NOL (tengah, batang diam). Tanda encoder belum dikoreksi.');
simpanKonfig();

% ---------- 0. Titik nol ----------
disp(' ');
disp('=== 0. TITIK NOL ===');
disp('Daya motor boleh MATI. Geser cart ke TENGAH daerah aman, batang menggantung DIAM.');
input('Tekan Enter jika sudah... ', 's');
cek(tanya('NOL', 'O,', 2), 'NOL');
cek(tanya(sprintf('LIM %d', lim), 'O,', 2), 'LIM');
fprintf('Batas aman: |x| < %d count (%.0f mm dari tengah).\n', lim, setengah_mm);

% ---------- 1. Ayunan bebas ----------
disp(' ');
disp('=== 1. AYUNAN BEBAS (redaman nonlinear) ===');
disp('NYALAKAN daya motor: motor hanya DIREM untuk menahan cart, tidak digerakkan.');
sisi = {'KIRI', 'KANAN'};
for ia = 1:C.N_AYUN
    fprintf('\nAyunan %d/%d: angkat batang ke sekitar HORIZONTAL (90 deg) ke sisi %s, tahan diam.\n', ...
        ia, C.N_AYUN, sisi{mod(ia-1, 2) + 1});
    input('Tekan Enter, lalu LEPAS batang dalam 2 detik (jangan didorong)... ', 's');
    [D, E] = uji(sprintf('REC %d R', C.AYUN_S*1000), C.AYUN_S + 5);
    simpan(D, E, 'ayun', 0, 0, 0);
    if ~isempty(D)
        amp = max(abs(D(:, 5)))*360/C.COUNT_PER_PUTARAN;
        gx = (max(D(:, 4)) - min(D(:, 4)))/C.COUNT_PER_MM;
        fprintf('  Sudut terbesar %.0f deg (dari titik nol), cart bergeser %.1f mm.\n', amp, gx);
        if amp < 45, disp('  PERHATIAN: amplitudo kecil; ulangi dari sudut lebih besar jika sempat.'); end
        if gx > 3, disp('  PERHATIAN: cart ikut bergerak; rem kurang kuat (data tetap disimpan).'); end
    end
end

% ---------- 2. Deadzone ----------
disp(' ');
disp('=== 2. DEADZONE naik-turun (u_b, u_c) ===');
disp('Daya motor NYALA, tangan jauh dari cart. Kembalikan batang ke posisi menggantung.');
input('Tekan Enter untuk mulai... ', 's');
P = tanya('GET', 'P,', 2);
p = sscanf(P(3:end), '%f,');
if abs(p(1)) > 0.3*lim
    fprintf('Cart di %.0f mm dari tengah. Geser ke dekat tengah (daya motor mati), lalu Enter.\n', ...
        p(1)/C.COUNT_PER_MM);
    input('', 's');
end

% Uji pertama (duty mentah +) menentukan arah duty -> +x.
arahX = 0;
while arahX == 0
    [D, E] = uji(sprintf('DZ 1 %.3f', C.DZ_LAJU), 1/C.DZ_LAJU + 6);
    simpan(D, E, 'deadzone', 1, 0, 0);
    if ~isempty(D) && abs(D(end, 4) - D(1, 4)) >= 40
        arahX = sign(D(end, 4) - D(1, 4));
    else
        fprintf('Cart tidak bergerak (%s). Cek daya motor, kabel, dan apakah cart terjepit.\n', E.alasan);
        if ~pilih('u = ulangi, b = berhenti', 'ub'), return; end
    end
end
cek(tanya(sprintf('ARAH %d', arahX), 'O,', 2), 'ARAH');
K.arah_duty_plus_x = arahX;
simpanKonfig();
fprintf('Duty mentah positif menggerakkan cx ke arah %+d.\n', arahX);

ub = struct('plus', [], 'minus', []);   % per tanda duty mentah
for pos = C.DZ_POSISI
    tujuan = round(pos*lim);
    for ul = 1:C.DZ_ULANG
        for sd = [1 -1]
            if ~keTujuan(tujuan), continue; end
            [D, E] = uji(sprintf('DZ %d %.3f', sd, C.DZ_LAJU), 1/C.DZ_LAJU + 6);
            simpan(D, E, 'deadzone', sd, 0, tujuan);
            if E.ub > 0
                if sd > 0, ub.plus(end+1) = E.ub; else, ub.minus(end+1) = E.ub; end
                fprintf('  posisi %+5.0f mm, duty %+d: u_b = %.3f, u_c = %.3f (%s)\n', ...
                    tujuan/C.COUNT_PER_MM, sd, E.ub, E.uc, E.alasan);
            else
                fprintf('  posisi %+5.0f mm, duty %+d: %s\n', tujuan/C.COUNT_PER_MM, sd, E.alasan);
            end
        end
    end
end

% ---------- 3. Step + coast ----------
disp(' ');
disp('=== 3. STEP + COAST (peta motor, gesekan coast) ===');
ubMaks = [maxAtau(ub.plus, 1) maxAtau(ub.minus, 1)];
for d = C.STEP_DUTY
    for ul = 1:C.STEP_ULANG
        for sd = [1 -1]
            dirX = sd*arahX;
            if ~keTujuan(-dirX*round(C.STEP_MULAI*lim)), continue; end
            kick = 0;
            if d < ubMaks((sd < 0) + 1) + 0.05, kick = C.KICK_MS; end
            ujung = dirX*round(C.STEP_UJUNG*lim);
            [D, E] = uji(sprintf('STEP %.4f %d %d %d', sd*d, C.STEP_MS, ujung, kick), C.STEP_MS/1000 + 5);
            simpan(D, E, 'step', sd, d, kick);
            vAkhir = kecepatanAkhir(D);
            fprintf('  duty %+.2f (kick %d ms): %s, kecepatan akhir %.0f mm/s%s\n', sd*d, kick, ...
                E.alasan, vAkhir, ternary(E.rem, ', coast DIREM dekat batas', ''));
        end
    end
end

keTujuan(0);
disp(' ');
fprintf('SELESAI. Semua data ada di %s\n', folder);
disp('Kirim nama folder sesi ini ke Claude untuk dianalisis.');

% =====================================================================
    function ok = keTujuan(tujuan)
        % Pindah ke posisi tujuan (count). Gagal -> operator memilih.
        while true
            [D, E] = uji(sprintf('KE %d %d', tujuan, C.KE_MS), C.KE_MS/1000 + 3);
            simpan(D, E, 'pindah', 0, 0, tujuan);
            if strcmp(E.alasan, 'SAMPAI'), ok = true; return; end
            fprintf('>>> Pindah ke %+.0f mm gagal: %s (cart di %+.0f mm).\n', ...
                tujuan/C.COUNT_PER_MM, E.alasan, posisiSekarang()/C.COUNT_PER_MM);
            if strcmp(E.alasan, 'PERINTAH_DITOLAK') && contains(E.pesan, 'DI_LUAR_BATAS')
                disp('Cart di luar batas aman: matikan daya motor, geser cart ke tengah.');
            end
            jawab = pilih(['u = ulangi, l = lewati uji ini (atau dorong cart ke dekat tujuan ' ...
                'dengan daya motor mati, lalu l), b = berhenti'], 'ulb');
            if jawab == 'l', ok = false; return; end
            if jawab == 'b', error('uji_nonlinear:berhenti', 'Dihentikan operator. Data tersimpan.'); end
        end
    end

    function x = posisiSekarang()
        Q = tanya('GET', 'P,', 2);
        q = sscanf(Q(3:end), '%f,');
        x = q(1);
    end

    function v = kecepatanAkhir(D)
        % Kecepatan rata-rata pada 30% akhir fase motor menyala (mm/s).
        v = NaN;
        if isempty(D), return; end
        g = find(D(:, 3) == 1);
        if numel(g) < 20, return; end
        g = g(round(0.7*numel(g)):end);
        v = abs(D(g(end), 4) - D(g(1), 4))/C.COUNT_PER_MM/max(D(g(end), 2) - D(g(1), 2), 1e-3);
    end

    function [D, E] = uji(cmd, batas_s)
        % Kirim perintah uji, kumpulkan baris D sampai E. D = [seq t_s fase cx ct duty ilegal].
        E = struct('alasan', '', 'n', 0, 'lewat', 0, 'drop', 0, 'ub', 0, 'uc', 0, 'rem', 0, ...
            'pesan', '', 'cmd', cmd, 'rusak', 0);
        D = [];
        kirim('H');
        kirim(cmd);
        baris = cell(1, 20000);
        nb = 0;
        diterima = false;
        t0 = tic;
        tH = tic;
        while true
            if toc(tH) > 0.08, kirim('H'); tH = tic; end
            if toc(t0) > batas_s
                kirim('STOP');
                E.alasan = 'TIMEOUT_LAPTOP';
                break;
            end
            [Ls, rusak] = ambilBaris();
            E.rusak = E.rusak + rusak;
            selesaiUji = false;
            for i = 1:numel(Ls)
                Lb = Ls{i};
                if startsWith(Lb, 'D,')
                    nb = nb + 1;
                    if nb > numel(baris), baris{2*nb} = ''; end
                    baris{nb} = Lb(3:end);
                elseif startsWith(Lb, 'O,')
                    diterima = true;
                elseif startsWith(Lb, 'R,') && ~diterima
                    E.alasan = 'PERINTAH_DITOLAK';
                    E.pesan = Lb(3:end);
                    selesaiUji = true;
                    break;
                elseif startsWith(Lb, 'E,')
                    q = strsplit(Lb, ',');
                    E.alasan = q{2};
                    v = str2double(q(3:end));
                    E.n = v(1); E.lewat = v(2); E.drop = v(3); E.ub = v(4); E.uc = v(5); E.rem = v(6);
                    selesaiUji = true;
                    break;
                end
            end
            if selesaiUji, break; end
            pause(0.005);
        end
        if strcmp(E.alasan, 'PERINTAH_DITOLAK')
            fprintf('  Ditolak firmware: %s\n', E.pesan);
        end
        if nb > 0
            angka = sscanf(strjoin(baris(1:nb), ','), '%f,');
            if numel(angka) == 7*nb
                D = reshape(angka, 7, nb)';
                D(:, 2) = D(:, 2)*1e-6;       % t_us -> s
            else
                warning('Ada baris data yang tidak lengkap; uji %s disimpan tanpa data.', cmd);
            end
        end
        if E.drop > 0 || E.rusak > 0
            fprintf('  (sampel hilang di ESP32: %d, baris rusak: %d)\n', E.drop, E.rusak);
        end
    end

    function simpan(D, E, jenis, tanda, duty, ekstra)
        % CSV mentah + satu baris di indeks.csv + grafik singkat.
        nama = sprintf('%s_%s_%+d_d%.3f.csv', jenis, datestr(now, 'HHMMSSFFF'), tanda, duty);
        fid = fopen(fullfile(folder, nama), 'w');
        fprintf(fid, 'seq,t_s,fase,cx,ct,duty,ilegal\n');
        if ~isempty(D)
            fprintf(fid, '%d,%.6f,%d,%d,%d,%.4f,%d\n', D');
        end
        fclose(fid);
        fi = fullfile(folder, 'indeks.csv');
        baru = ~exist(fi, 'file');
        fid = fopen(fi, 'a');
        if baru
            fprintf(fid, 'berkas,uji,tanda_duty,duty,ekstra,perintah,alasan,n_sampel,drop,rusak,lewat,ub,uc,rem_batas\n');
        end
        fprintf(fid, '%s,%s,%d,%.4f,%d,%s,%s,%d,%d,%d,%d,%.4f,%.4f,%d\n', nama, jenis, tanda, duty, ...
            ekstra, E.cmd, E.alasan, size(D, 1), E.drop, E.rusak, E.lewat, E.ub, E.uc, E.rem);
        fclose(fid);
        if ~isempty(D) && ~strcmp(jenis, 'pindah'), gambar(D, nama); end
    end

    function gambar(D, judul)
        fg = findobj('Type', 'figure', 'Tag', 'uji_nonlinear');
        if isempty(fg), fg = figure('Tag', 'uji_nonlinear', 'Name', 'uji_nonlinear'); end
        clf(fg);
        a1 = subplot(3, 1, 1, 'Parent', fg);
        plot(a1, D(:, 2), D(:, 4)/C.COUNT_PER_MM); ylabel(a1, 'cx (mm)'); grid(a1, 'on');
        title(a1, judul, 'Interpreter', 'none');
        a2 = subplot(3, 1, 2, 'Parent', fg);
        plot(a2, D(:, 2), D(:, 5)*360/C.COUNT_PER_PUTARAN); ylabel(a2, 'ct (deg)'); grid(a2, 'on');
        a3 = subplot(3, 1, 3, 'Parent', fg);
        plot(a3, D(:, 2), D(:, 6)); ylabel(a3, 'duty'); xlabel(a3, 't (s)'); grid(a3, 'on');
        drawnow limitrate;
    end

    function simpanKonfig()
        fid = fopen(fullfile(folder, 'konfig.json'), 'w');
        fprintf(fid, '%s', jsonencode(K));
        fclose(fid);
    end

    function L = tanya(cmd, awalan, batas_s)
        % Perintah singkat; kembalikan baris jawaban pertama yang diawali awalan atau 'R,'.
        kirim(cmd);
        t0 = tic;
        while toc(t0) < batas_s
            Ls = ambilBaris();
            for i = 1:numel(Ls)
                if startsWith(Ls{i}, awalan) || startsWith(Ls{i}, 'R,')
                    L = Ls{i};
                    return;
                end
            end
            pause(0.01);
        end
        error('ESP32 tidak menjawab "%s". Cek port, baud, dan firmware.', cmd);
    end

    function cek(L, apa)
        if ~startsWith(L, 'O,')
            error('Perintah %s ditolak firmware: %s', apa, L);
        end
    end

    function kirim(cmd)
        write(s, uint8([cmd newline]), 'uint8');
    end

    function [Ls, rusak] = ambilBaris()
        % Baris lengkap dengan checksum benar (tanpa "*HH").
        Ls = {};
        rusak = 0;
        n = s.NumBytesAvailable;
        if n > 0
            buf = [buf char(read(s, n, 'uint8'))];
        end
        k = find(buf == newline, 1, 'last');
        if isempty(k), return; end
        mentah = strsplit(buf(1:k-1), newline);
        buf = buf(k+1:end);
        Ls = cell(1, numel(mentah));
        m = 0;
        for i = 1:numel(mentah)
            Lb = strtrim(mentah{i});
            j = find(Lb == '*', 1, 'last');
            if isempty(j) || j + 2 ~= numel(Lb), rusak = rusak + 1; continue; end
            isi = uint8(Lb(1:j-1));
            c = uint8(0);
            for b = isi, c = bitxor(c, b); end
            if c ~= hex2dec(Lb(j+1:j+2)), rusak = rusak + 1; continue; end
            m = m + 1;
            Ls{m} = Lb(1:j-1);
        end
        Ls = Ls(1:m);
    end

    function jawab = pilih(teks, boleh)
        jawab = '';
        while isempty(jawab) || ~any(jawab == boleh)
            jawab = lower(strtrim(input([teks ': '], 's')));
            if ~isempty(jawab), jawab = jawab(1); end
        end
        if strcmp(boleh, 'ub'), jawab = jawab == 'u'; end   % ya/tidak: true = ulangi
    end

    function tutup()
        try
            if isvalid(s), kirim('STOP'); pause(0.05); end
        catch
        end
        try, delete(s); catch, end
    end
end

function m = maxAtau(v, cadangan)
if isempty(v), m = cadangan; else, m = max(v); end
end

function t = ternary(c, a, b)
if c, t = a; else, t = b; end
end
