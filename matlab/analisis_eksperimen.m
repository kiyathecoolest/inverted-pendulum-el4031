function H = analisis_eksperimen(sesi, opsi)
% ANALISIS_EKSPERIMEN  Task 12/12A (Anggota C): metrik eksperimen C1 vs C2 dan simulasi vs eksperimen.
%   analisis_eksperimen('../data/2026-12-09_alat1')
%   analisis_eksperimen(sesi, struct('gambar', false))      % hanya tabel
%
% Membaca data/<sesi>/kendali/indeks.csv (SEMUA percobaan, termasuk yang gagal) dan
% setiap log balance_*.csv / swingup_*.csv dari matlab/lab_kendali.m.
% Hasil di data/<sesi>/hasil/eksperimen/:
%   tingkat_keberhasilan.csv  percobaan, berhasil, alasan berhenti per uji dan controller
%   metrik.csv                metrik per file (lihat di bawah)
%   gangguan.csv              respons setiap gangguan (dideteksi otomatis dari data)
%   <file>.png/pdf            phi, x, duty, dan estimasi observer
%   sim_<file>.png/pdf        simulasi dari keadaan awal yang sama vs eksperimen
%
% Metrik balancing (hanya saat mode = BALANCE, 1 s pertama dibuang):
%   phi_rms, x_maks, duty_rms, residu observer (x - xh_x, phi - xh_phi), dt maks
% Metrik gangguan: puncak |phi|, puncak |x|, waktu pulih (|phi| < 2 deg selama 0.5 s).
%
% Deteksi gangguan OTOMATIS (tombol G tidak perlu ditekan):
%   Dipakai INOVASI observer: r(k) = phi(k) - xh_phi(k). Observer sudah memprediksi phi dari
%   model DAN input motor, jadi gerak yang dibuat motor sendiri tidak muncul di r; yang tersisa
%   noise encoder, salah model, dan dorongan dari luar (sentilan). Observer selalu diperbarui
%   saat BALANCE (juga untuk C1), jadi cara ini berlaku untuk C1 dan C2.
%     s(k) = r(k) + r(k-1) + r(k-2)        jumlah inovasi 3 sampel (rad)
%   Gangguan terdeteksi jika |s| > max(deteksi_k * sigma, deteksi_min), dengan
%   sigma = 1.4826 * MAD(s) (taksiran simpangan baku yang tidak terpengaruh lonjakan).
%   Setelah satu gangguan, deteksi berikutnya ditunda deteksi_jeda detik. 0.5 s pertama setiap
%   kali masuk BALANCE diabaikan (transien penangkapan). Ketepatan waktu sekitar +/- 20 ms.
%   Batas: sentilan kecil yang tenggelam dalam noise tidak terdeteksi (pada data simulasi
%   contoh dengan noise +/-1 count: 0.6 rad/s terdeteksi, 0.3 rad/s tidak).
%   Tombol G tidak wajib. Jika ditekan dan deteksi tidak menemukan gangguan dalam 1 s di
%   sekitarnya, penanda G tetap dipakai (kolom sumber = "G"); jika cocok, selisihnya dilaporkan.
%   Ambang ini pilihan desain: periksa garis merah di gambar setiap file, lalu ubah
%   deteksi_k / deteksi_min jika ada gangguan yang terlewat atau deteksi palsu.
% Rancangan untuk simulasi diambil dari hasil/ekspor/<id_parameter>/rancangan.json
% (ID dari indeks.csv), jadi simulasi selalu memakai K dan L yang sama dengan firmware.
bawaan = struct('gambar', true, 'pulih_deg', 2, 'pulih_tahan', 0.5, ...
    'deteksi_k', 4, 'deteksi_min', 0, 'deteksi_jeda', 1.0);
if nargin < 2, opsi = struct(); end
for n = fieldnames(opsi)'
    if ~isfield(bawaan, n{1}), error('Opsi tidak dikenal: %s', n{1}); end
    bawaan.(n{1}) = opsi.(n{1});
end
opsi = bawaan;
MODE_BALANCE = 5;

fk = fullfile(sesi, 'kendali');
fi = fullfile(fk, 'indeks.csv');
if ~isfile(fi), error('Tidak ditemukan: %s', fi); end
I = readtable(fi, 'TextType', 'string', 'Delimiter', ',');
I = I(ismember(I.uji, ["balance", "swingup"]), :);
if isempty(I), error('Belum ada uji balance atau swingup di %s', fi); end
keluar = fullfile(sesi, 'hasil', 'eksperimen');
if ~isfolder(keluar), mkdir(keluar); end

%% Tingkat keberhasilan (semua percobaan)
I.berhasil = I.alasan == "SELESAI" & I.balance_di_akhir == 1;
fprintf('\n===== TINGKAT KEBERHASILAN (semua percobaan di indeks.csv) =====\n');
K = {};
for u = unique(I.uji)'
    for c = 1:2
        h = I(I.uji == u & I.ctrl == c, :);
        if isempty(h), continue; end
        [al, ~, j] = unique(h.alasan);
        alasan = strjoin(compose('%s x%d', al, accumarray(j, 1)), ', ');
        fprintf('%-8s C%d: %d/%d berhasil (%.0f%%) | rata-rata balancing %.1f s | %s\n', u, c, ...
            sum(h.berhasil), height(h), 100*mean(h.berhasil), mean(h.lama_balance_s), alasan);
        K(end+1, :) = {u, c, height(h), sum(h.berhasil), mean(h.lama_balance_s), alasan}; %#ok<AGROW>
    end
end
H.keberhasilan = cell2table(K, 'VariableNames', {'uji', 'controller', 'percobaan', 'berhasil', ...
    'lama_balance_rata_s', 'alasan'});
writetable(H.keberhasilan, fullfile(keluar, 'tingkat_keberhasilan.csv'));

%% Metrik per file
M = {}; G = {}; selisihG = [];
cache = containers.Map();
for i = 1:height(I)
    f = fullfile(fk, I.berkas(i));
    if ~isfile(f), fprintf(2, 'Hilang: %s\n', f); continue; end
    d = readtable(f);
    if height(d) < 2, continue; end
    t = (d.t_us - d.t_us(1))*1e-6;
    phi = pendulum.wrap(d.theta - pi);
    bal = d.mode == MODE_BALANCE;
    t_bal = t(find(bal, 1));
    if isempty(t_bal), t_bal = NaN; end
    a = bal & t > t_bal + 1;                         % buang transien awal 1 s
    r = struct('berkas', I.berkas(i), 'uji', I.uji(i), 'controller', I.ctrl(i), ...
        'alasan', I.alasan(i), 't_mulai_balance_s', t_bal, 'lama_balance_s', sum(bal)*0.01, ...
        'phi_rms_deg', rad2deg(rms(phi(a))), 'x_maks_mm', 1e3*max(abs(d.x(bal)), [], 'omitnan'), ...
        'duty_rms', rms(d.duty(a)), 'res_x_mm', 1e3*rms(d.x(a) - d.xh_x(a)), ...
        'res_phi_deg', rad2deg(rms(phi(a) - d.xh_phi(a))), 'dt_maks_ms', max(d.dt_us(2:end))*1e-3, ...
        'ilegal', d.ilegal(end));
    if ~any(a)
        [r.phi_rms_deg, r.duty_rms, r.res_x_mm, r.res_phi_deg] = deal(NaN);
    end
    M(end+1, :) = struct2cell(r)'; %#ok<AGROW>

    % Gangguan dideteksi otomatis dari inovasi observer
    kg = deteksi_gangguan(t, phi - d.xh_phi, bal, opsi);
    sumber = repmat("otomatis", numel(kg), 1);
    kG = find(diff(d.tanda) > 0) + 1;                % tombol G (jika ditekan), cadangan
    for j = kG(bal(kG))'
        [m, jj] = min(abs(t(kg) - t(j)));
        if ~isempty(m) && m < 1
            selisihG(end+1) = t(j) - t(kg(jj)); %#ok<AGROW>
        else
            kg(end+1, 1) = j; sumber(end+1, 1) = "G"; %#ok<AGROW>
        end
    end
    [kg, urut] = sort(kg); sumber = sumber(urut);
    for n = 1:numel(kg)
        k = kg(n);
        w = t >= t(k) & t <= t(k) + 3;
        pulih = waktu_pulih(t(w) - t(k), phi(w), bal(w), deg2rad(opsi.pulih_deg), opsi.pulih_tahan);
        G(end+1, :) = {I.berkas(i), I.ctrl(i), t(k), sumber(n), rad2deg(max(abs(phi(w)))), ...
            1e3*max(abs(d.x(w))), pulih}; %#ok<AGROW>
    end

    if opsi.gambar
        gambar_log(d, t, phi, bal, t(kg), keluar, I.berkas(i), I.ctrl(i));
        sim_vs_eks(sesi, I.id_parameter(i), d, t, phi, bal, kg, keluar, I.berkas(i), I.ctrl(i), cache);
    end
end
if isempty(M), error('Tidak ada log yang bisa dibaca.'); end
H.metrik = cell2table(M, 'VariableNames', fieldnames(r)');
writetable(H.metrik, fullfile(keluar, 'metrik.csv'));
nama_g = {'berkas', 'controller', 't_s', 'sumber', 'phi_puncak_deg', 'x_puncak_mm', 'waktu_pulih_s'};
if isempty(G)
    H.gangguan = table('Size', [0 7], 'VariableTypes', {'string', 'double', 'double', 'string', ...
        'double', 'double', 'double'}, 'VariableNames', nama_g);
else
    H.gangguan = cell2table(G, 'VariableNames', nama_g);
end
writetable(H.gangguan, fullfile(keluar, 'gangguan.csv'));
fprintf('\n===== DETEKSI GANGGUAN OTOMATIS =====\n');
fprintf('%d gangguan di %d file (otomatis %d, dari tombol G %d); ambang %g x sigma inovasi\n', ...
    height(H.gangguan), numel(unique(H.gangguan.berkas)), sum(H.gangguan.sumber == "otomatis"), ...
    sum(H.gangguan.sumber == "G"), opsi.deteksi_k);
if ~isempty(selisihG)
    fprintf('Tombol G vs deteksi: %d cocok, G terlambat %.0f ms rata-rata (reaksi orang)\n', ...
        numel(selisihG), 1e3*mean(selisihG));
end

%% Ringkasan C1 vs C2 (rata-rata +/- simpangan baku antarpercobaan yang berhasil)
fprintf('\n===== C1 vs C2 (hanya percobaan yang berhasil) =====\n');
fprintf('%-8s %3s %3s %14s %14s %12s %14s %14s\n', 'uji', 'C', 'n', 'phi RMS (deg)', ...
    '|x| maks (mm)', 'duty RMS', 'res. phi (deg)', 'pulih (s)');
for u = unique(H.metrik.uji)'
    for c = 1:2
        h = H.metrik(H.metrik.uji == u & H.metrik.controller == c & H.metrik.alasan == "SELESAI", :);
        if isempty(h), continue; end
        g = H.gangguan(H.gangguan.controller == c & ismember(H.gangguan.berkas, h.berkas), :);
        fprintf('%-8s %3d %3d %14s %14s %12s %14s %14s\n', u, c, height(h), pm(h.phi_rms_deg), ...
            pm(h.x_maks_mm), pm(h.duty_rms), pm(h.res_phi_deg), pm(g.waktu_pulih_s));
    end
end
fprintf('\nTersimpan di %s\n', keluar);
end

function tp = waktu_pulih(t, phi, bal, batas, tahan)
% Waktu pertama |phi| < batas dan tetap begitu selama 'tahan' detik. NaN jika tidak pulih.
tp = NaN;
ok = abs(phi) < batas & bal;
for k = 1:numel(t)
    j = t >= t(k) & t <= t(k) + tahan;
    if t(end) - t(k) >= tahan && all(ok(j)), tp = t(k); return; end
end
end

function s = pm(v)
v = v(~isnan(v));
if isempty(v), s = '-'; elseif numel(v) == 1, s = sprintf('%.3g', v);
else, s = sprintf('%.3g +/- %.2g', mean(v), std(v)); end
end

function kg = deteksi_gangguan(t, r, bal, opsi)
% Indeks sampel awal setiap gangguan dari inovasi observer r (lihat penjelasan di atas).
kg = zeros(0, 1);
n = numel(t);
if n < 4, return; end
r(~bal) = 0;
s = movsum(r, [2 0]);
masuk = find(bal & ~[false; bal(1:end-1)]);       % sampel saat masuk BALANCE
aktif = bal;
for k = masuk'
    aktif(t >= t(k) & t < t(k) + 0.5) = false;
end
aktif(1:2) = false;
aktif = aktif & [false; false; bal(1:end-2)];       % kedua sampel s(k) harus saat BALANCE
if nnz(aktif) < 20, return; end
v = s(aktif);
sigma = 1.4826*median(abs(v - median(v)));
ambang = max(opsi.deteksi_k*sigma, opsi.deteksi_min);
t_akhir = -inf;
for k = find(aktif & abs(s) > ambang)'
    if t(k) - t_akhir < opsi.deteksi_jeda, continue; end
    k0 = max(k - 2, 1);                              % awal jendela 3 sampel
    kg(end+1, 1) = k0; %#ok<AGROW>
    t_akhir = t(k);
end
end

function gambar_log(d, t, phi, bal, ganggu, keluar, berkas, c)
g = figure('Visible', 'off', 'Position', [50 50 900 700]);
subplot(3, 1, 1); plot(t, rad2deg(phi), t, rad2deg(d.xh_phi), '--'); grid on;
ylabel('\phi (deg)'); legend('measured', 'observer \^\phi'); ylim([-30 30]);
tandai(t, bal, ganggu);
subplot(3, 1, 2); plot(t, 1e3*d.x, t, 1e3*d.xh_x, '--'); grid on; ylabel('x - x_{ref} (mm)');
tandai(t, bal, ganggu);
subplot(3, 1, 3); stairs(t, d.duty); grid on; ylabel('Duty cycle u'); xlabel('Time (s)');
tandai(t, bal, ganggu);
sgtitle(sprintf('Experiment C%d: %s', c, strrep(berkas, '_', '\_')));
[~, n] = fileparts(char(berkas));
pendulum.simpan_gambar(g, keluar, n);
end

function tandai(t, bal, ganggu)
k = find(bal, 1);
if ~isempty(k), xline(t(k), 'g', 'balance', 'HandleVisibility', 'off'); end
for x = ganggu(:)', xline(x, 'r:', 'HandleVisibility', 'off'); end
end

function sim_vs_eks(sesi, id, d, t, phi, bal, kg, keluar, berkas, c, cache)
% Simulasi dari keadaan terukur saat balancing dimulai, sampai gangguan pertama (maks 5 s).
k0 = find(bal, 1);
if isempty(k0), return; end
id = char(id);
if ~isKey(cache, id)
    f = fullfile(sesi, 'hasil', 'ekspor', id, 'rancangan.json');
    if ~isfile(f)
        fprintf(2, 'Rancangan ID %s tidak ada di hasil/ekspor; simulasi %s dilewati.\n', id, berkas);
        cache(id) = [];
        return
    end
    [P, D] = pendulum.muat_rancangan(f);
    cache(id) = struct('P', P, 'D', D);
end
R = cache(id);
if isempty(R), return; end
kg = kg(kg >= k0);
t_akhir = min(t(k0) + 5, t(end));
if ~isempty(kg), t_akhir = min(t_akhir, t(kg(1))); end
lama = t_akhir - t(k0);
if lama < 0.5, return; end
kosong = struct('A', 0, 'kp', 0, 'lead', 0, 'tangkap', 0, 'zona', 0);
z0 = [d.x(k0), d.vf(k0), phi(k0), d.wf(k0)];
r = pendulum.simulasi(R.P, R.P, R.D, kosong, c, struct('z0', z0, 'lama', lama, 'rekam', true));
L = r.log; ts = L(:, 1) + t(k0);
w = t >= t(k0) & t <= t_akhir;
g = figure('Visible', 'off', 'Position', [50 50 900 700]);
subplot(3, 1, 1); plot(t(w), rad2deg(phi(w)), ts, rad2deg(pendulum.wrap(L(:, 4) - pi)), '--'); grid on;
ylabel('\phi (deg)'); legend('experiment', 'simulation');
subplot(3, 1, 2); plot(t(w), 1e3*d.x(w), ts, 1e3*L(:, 2), '--'); grid on; ylabel('x - x_{ref} (mm)');
subplot(3, 1, 3); stairs(t(w), d.duty(w)); hold on; stairs(ts, L(:, 6), '--'); grid on;
ylabel('Duty cycle u'); xlabel('Time (s)');
sgtitle(sprintf('C%d simulation vs experiment (same initial state)', c));
[~, n] = fileparts(char(berkas));
pendulum.simpan_gambar(g, keluar, ['sim_' n]);
end
