function H = uji_ketahanan(sumber, S, opsi_obs)
% UJI_KETAHANAN  Fase 3 (Anggota C): C1, C2, dan swing-up pada semua variasi parameter.
%   uji_ketahanan('../data/<sesi>')             % pakai hasil/rancangan.json (K, L, swing-up) yang diekspor
%   uji_ketahanan('../data/<sesi>/hasil/parameter.json')   % rancang ulang, tanpa swing-up
%   uji_ketahanan('contoh')                     % angka KARANGAN, tanpa swing-up
%   H = simulasi_swingup('contoh'); uji_ketahanan('contoh', H.swingup)
%
% Pengendali selalu memakai parameter NOMINAL (P); "alat" yang disimulasikan
% memakai parameter yang diubah (pendulum.variasi). Untuk setiap alat dan controller:
%   pulih   sentilan dphi terbesar (rad/s) yang pulih di kedua arah
%   miring  sudut awal terbesar (deg, dari diam) yang pulih di kedua arah
%   x_maks  simpangan cart terbesar (mm) untuk sentilan 0.5 rad/s
%   noise2  berhasil dengan noise baca +/-2 count dan sentilan 0.5 rad/s
%   swing   swing-up + balancing berhasil (jika S tersedia)
% Hasil dikirim ke B: apakah C1 / swing-up perlu diubah.
if nargin < 2, S = []; end
if nargin < 3, opsi_obs = struct(); end
if strcmp(sumber, 'contoh') || endsWith(sumber, '.json') && ~endsWith(sumber, 'rancangan.json')
    [P, folder] = pendulum.muat_parameter(sumber);
    D = pendulum.rancang(P, opsi_obs);
else
    [P, D, S2, folder] = pendulum.muat_rancangan(sumber);
    if isempty(S), S = S2; end
end
kosong = struct('A', 0, 'kp', 0, 'lead', 0, 'tangkap', 0, 'zona', 0);

V = [{P}, pendulum.variasi(P)];
nama = [{'nominal'}, cellfun(@(Q) label(P, Q), V(2:end), 'UniformOutput', false)];
baris = {};
fprintf('\n===== UJI KETAHANAN (pengendali nominal, alat divariasikan) =====\n');
if isempty(S), fprintf('Swing-up tidak diuji: S kosong. Jalankan simulasi_swingup dulu.\n'); end
fprintf('%-16s %3s %9s %10s %10s %7s %7s\n', 'alat', 'C', 'pulih', 'miring', 'x_maks', 'noise2', 'swing');
for i = 1:numel(V)
    G = V{i};
    for c = 1:2
        pulih = 0;
        for d = 0.1:0.1:3
            if ~(coba(P, G, D, kosong, c, struct('dorong', d)) && ...
                    coba(P, G, D, kosong, c, struct('dorong', -d))), break; end
            pulih = d;
        end
        miring = 0;
        for a = 1:30
            z = [0 0 deg2rad(a) 0];
            if ~(coba(P, G, D, kosong, c, struct('z0', z)) && ...
                    coba(P, G, D, kosong, c, struct('z0', -z))), break; end
            miring = a;
        end
        r = pendulum.simulasi(P, G, D, kosong, c, struct('dorong', 0.5));
        xm = 1e3*r.x_maks; if ~r.berhasil, xm = NaN; end
        n2 = coba(P, G, D, kosong, c, struct('dorong', 0.5, 'noise', 2));
        sw = NaN;
        if ~isempty(S), sw = coba(P, G, D, S, c, struct('mulai', 'gantung')); end
        fprintf('%-16s %3d %6.1f r/s %6d deg %7.1f mm %7s %7s\n', nama{i}, c, pulih, miring, xm, ...
            yn(n2), yn(sw));
        baris(end+1, :) = {nama{i}, c, pulih, miring, xm, n2, sw}; %#ok<AGROW>
    end
end
H = cell2table(baris, 'VariableNames', {'alat', 'controller', 'pulih_rad_s', 'miring_deg', ...
    'x_maks_mm', 'noise2_berhasil', 'swingup_berhasil'});

fprintf('\n===== RINGKASAN =====\n');
for c = 1:2
    h = H(H.controller == c, :);
    [m, j] = min(h.pulih_rad_s);
    fprintf('C%d: sentilan terkecil yang masih pulih %.1f rad/s (alat %s); sudut awal min %d deg', ...
        c, m, h.alat{j}, min(h.miring_deg));
    if ~isempty(S), fprintf('; swing-up %d/%d berhasil', sum(h.swingup_berhasil == 1), height(h)); end
    fprintf('\n');
    gagal = h.alat(h.pulih_rad_s == 0 | h.noise2_berhasil == 0);
    if ~isempty(gagal)
        fprintf(2, '   C%d GAGAL pada: %s\n', c, strjoin(gagal', ', '));
    end
end
if ~isempty(folder)
    writetable(H, fullfile(folder, 'uji_ketahanan.csv'));
    fprintf('\nTersimpan: uji_ketahanan.csv di %s\n', folder);
end
end

function b = coba(P, G, D, S, c, opsi)
r = pendulum.simulasi(P, G, D, S, c, opsi);
b = r.berhasil;
end

function s = yn(b)
if isnan(b), s = '-'; elseif b, s = 'ya'; else, s = 'TIDAK'; end
end

function s = label(P, Q)
% Nama variasi dari field yang berbeda dengan nominal (variasi.m tidak memberi nama).
f = fieldnames(P); s = '';
for i = 1:numel(f)
    a = P.(f{i}); b = Q.(f{i});
    if isnumeric(a) && isscalar(a) && a ~= 0 && b ~= a
        n = regexprep(f{i}, '_(plus|minus)$', '');
        if ~contains(s, n), s = sprintf('%s%s x%.3g ', s, n, b/a); end
    end
end
s = strtrim(s);
end
