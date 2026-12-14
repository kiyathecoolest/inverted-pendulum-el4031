function H = simulasi_swingup(sumber, setengah_rel)
% SIMULASI_SWINGUP  Swing-up + balancing dengan Controller 1 dan Controller 2.
%   simulasi_swingup('../data/2026-12-02_alat1/hasil/parameter.json')
%   simulasi_swingup('contoh')          % angka karangan, hanya untuk belajar
%   simulasi_swingup('contoh', 0.058)   % coba setengah rel 58 mm
%
% C1: DLQR + turunan encoder terfilter (EMA).   C2: DLQR + prediction observer.
% Keduanya memakai swing-up yang sama supaya perbandingannya adil.
% theta = 0 menggantung, +/-pi tegak; saat balancing phi = wrap(theta - pi).
% Memerlukan Control System Toolbox (dlqr, place).

[P, folder] = pendulum.muat_parameter(sumber);
if nargin > 1, P.X = setengah_rel; end
D = pendulum.rancang(P);
cek_stabil(P, D);

H = struct('sumber', sumber, 'parameter', P, 'rancangan', D);

fprintf('\n===== BALANCING DARI DEKAT TEGAK + GANGGUAN (dphi diberi lonjakan sesaat) =====\n');
fprintf('Mulai dari phi = 0, cart di tengah. "Pulih" = lonjakan terbesar yang pulih di kedua arah.\n');
kosong = struct('A', 0, 'kp', 0, 'lead', 0, 'tangkap', 0, 'zona', 0);   % tidak dipakai saat balancing
for c = 1:2
    pulih = 0;
    for d = 0.1:0.1:3
        r1 = pendulum.simulasi(P, P, D, kosong, c, struct('dorong', d));
        r2 = pendulum.simulasi(P, P, D, kosong, c, struct('dorong', -d));
        if ~(r1.berhasil && r2.berhasil), break; end
        pulih = d;
    end
    fprintf('C%d: pulih sampai %.1f rad/s\n', c, pulih);
    H.(sprintf('C%d', c)).gangguan_maks = pulih;
end

fprintf('\n===== PENCARIAN PARAMETER SWING-UP (setengah rel aman %.0f mm, duty maks %.3f) =====\n', ...
    1e3*P.X, P.duty_batas);
% Setiap kandidat diuji pada model nominal dan semua variasi (pendulum.variasi), untuk C1 dan C2.
V = pendulum.variasi(P);
terbaik = struct('skor', -1, 'waktu', inf);
% Kisi dipilih dari pencarian 5 Des 2026 (model dua arah, angka contoh); kandidat yang gagal
% pada model nominal langsung dilewati.
for A = [0.5 0.65]*P.X
    for kp = [11 14 17]
        for lead = [0.08 0.12 0.16]
            for tangkap = deg2rad([15 18])
                for zona = deg2rad([0 25 35])
                    S = struct('A', A, 'kp', kp, 'lead', lead, 'tangkap', tangkap, 'zona', zona);
                    r1 = pendulum.simulasi(P, P, D, S, 1, struct('mulai', 'gantung'));
                    if ~r1.berhasil, continue; end
                    r2 = pendulum.simulasi(P, P, D, S, 2, struct('mulai', 'gantung'));
                    if ~r2.berhasil, continue; end
                    skor = 0;
                    for i = 1:numel(V)
                        for c = 1:2
                            r = pendulum.simulasi(P, V{i}, D, S, c, struct('mulai', 'gantung'));
                            skor = skor + r.berhasil;
                        end
                    end
                    w = r1.t_tangkap + r2.t_tangkap;
                    if skor > terbaik.skor || (skor == terbaik.skor && w < terbaik.waktu)
                        terbaik = struct('skor', skor, 'waktu', w, 'S', S);
                    end
                end
            end
        end
    end
end
H.jumlah_variasi = 2*numel(V);
if ~isfield(terbaik, 'S')
    fprintf(2, 'TIDAK ADA kandidat yang berhasil untuk C1 dan C2 pada model nominal.\n');
    fprintf(2, 'Ini belum membuktikan alat tidak mampu, tetapi swing-up tidak akan diizinkan di firmware.\n');
    simpan_rancangan(H, folder);
    return
end
S = terbaik.S;
H.swingup = S;
H.skor_variasi = terbaik.skor;
fprintf('Terpilih: A=%.0f mm, kp=%g 1/s, lead=%.0f ms, sudut tangkap=%.0f deg, zona luncur=%.0f deg\n', ...
    1e3*S.A, S.kp, 1e3*S.lead, rad2deg(S.tangkap), rad2deg(S.zona));
fprintf('Berhasil pada %d dari %d uji variasi parameter (C1 + C2)\n', terbaik.skor, 2*numel(V));
if terbaik.skor < 2*numel(V)
    fprintf(2, 'Belum tahan terhadap semua variasi: perlu perbaikan sebelum dicoba di alat.\n');
end

fprintf('\n===== HASIL MODEL NOMINAL =====\n');
gbr = figure('Visible', 'off', 'Position', [50 50 1100 750]);
for c = 1:2
    r = pendulum.simulasi(P, P, D, S, c, struct('mulai', 'gantung', 'rekam', true));
    n = sprintf('C%d', c);
    H.(n).swingup_berhasil = r.berhasil;
    H.(n).t_tangkap = r.t_tangkap;
    H.(n).x_maks = r.x_maks;
    H.(n).phi_rms = r.phi_rms;
    H.(n).u_rms = r.u_rms;
    fprintf('C%d: %s | tangkap t=%.2f s | |x-xref| maks %.1f mm dari %.1f | phi RMS akhir %.2f deg | duty RMS akhir %.3f\n', ...
        c, pilih(r.berhasil, 'BERHASIL', ['GAGAL: ' r.alasan]), r.t_tangkap, 1e3*r.x_maks, ...
        1e3*P.X, rad2deg(r.phi_rms), r.u_rms);
    L = r.log;
    subplot(3, 2, c); plot(L(:,1), rad2deg(L(:,4))); grid on; ylabel('\theta (deg)');
    yline([-180 180], 'r--'); xline(r.t_tangkap, 'g'); title(sprintf('Controller %d', c));
    subplot(3, 2, 2+c); plot(L(:,1), 1e3*L(:,2)); grid on; ylabel('x - x_{ref} (mm)');
    yline(1e3*[-P.X P.X], 'r--');
    subplot(3, 2, 4+c); stairs(L(:,1), L(:,6)); grid on; ylabel('Duty cycle u'); xlabel('Time (s)');
end
sgtitle(judul(sumber));

pendulum.simpan_gambar(gbr, folder, 'simulasi_swingup');
simpan_rancangan(H, folder);
end

function simpan_rancangan(H, folder)
if isempty(folder), return; end       % mode contoh tidak pernah disimpan
f = fopen(fullfile(folder, 'rancangan.json'), 'w');
fwrite(f, jsonencode(H, 'PrettyPrint', true));
fclose(f);
fprintf('\nTersimpan: rancangan.json di %s\n', folder);
end

function cek_stabil(P, D)
fprintf('\n===== PEMERIKSAAN ANALITIK (model linear di posisi tegak) =====\n');
Co = [D.Bd, D.Ad*D.Bd, D.Ad^2*D.Bd, D.Ad^3*D.Bd];
Ob = [D.C; D.C*D.Ad; D.C*D.Ad^2; D.C*D.Ad^3];
fprintf('Rank controllability %d/4, observability %d/4\n', rank(Co), rank(Ob));
fprintf('Pole open-loop |z|      : %s\n', mat2str(sort(abs(eig(D.Ad)))', 4));
fprintf('K = %s\n', mat2str(D.K, 5));
[A1, A2] = pendulum.matriks_loop(D);
fprintf('Full-state ideal        : |z| maks %.4f\n', max(abs(eig(D.Ad - D.Bd*D.K))));
fprintf('C1 lengkap (dengan EMA) : |z| maks %.4f\n', max(abs(eig(A1))));
fprintf('C2 gabungan orde 8      : |z| maks %.4f\n', max(abs(eig(A2))));
fprintf('Pole observer           : %s\n', mat2str(D.pole_obs, 4));
if max(abs(eig(A1))) >= 1 || max(abs(eig(A2))) >= 1
    error('Desain tidak stabil. Ubah bobot Q/R, alpha, atau pole observer.');
end
phi = P.c*P.v_maks/(P.omega*(1 + P.omega*P.tau_sw));
fprintf('Batas teoretis sudut awal dari diam (tanpa batas rel): %.1f deg\n', rad2deg(phi));
end

function s = pilih(k, a, b)
if k, s = a; else, s = b; end
end

function s = judul(sumber)
if strcmp(sumber, 'contoh'), s = 'EXAMPLE DATA - NOT MEASURED'; else, s = 'Simulation with identified parameters'; end
end
