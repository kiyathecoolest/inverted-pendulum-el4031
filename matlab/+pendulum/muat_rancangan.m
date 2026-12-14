function [P, D, S, folder, H] = muat_rancangan(sumber)
% MUAT_RANCANGAN  Baca rancangan yang sama persis dengan yang diekspor ke firmware.
% sumber: 'contoh', folder sesi (berisi hasil/rancangan.json), atau file rancangan.json
% S kosong jika belum ada parameter swing-up yang berhasil.
S = []; folder = ''; H = struct();
if strcmp(sumber, 'contoh')
    P = pendulum.muat_parameter('contoh');
    D = pendulum.rancang(P);
    return
end
if isfile(sumber), f = sumber; else, f = fullfile(sumber, 'hasil', 'rancangan.json'); end
if ~isfile(f), error('Tidak ditemukan: %s. Jalankan simulasi_swingup dulu.', f); end
folder = fileparts(f);
H = jsondecode(fileread(f));
P = H.parameter;
if ~isfield(P, 'motor_v_plus') || ~isfield(P, 'tau_sw')
    error(['%s dibuat dengan model motor lama (K, uc, tau; sebelum 9 Des 2026). ' ...
        'Jalankan ulang identifikasi lalu simulasi_swingup.'], f);
end
D = H.rancangan;
D.K = reshape(D.K, 1, []);              % jsondecode mengubah vektor baris menjadi kolom
D.Bd = D.Bd(:);
D.pole_obs = reshape(D.pole_obs, 1, []);
if isfield(H, 'swingup'), S = H.swingup; end
if ~isempty(S) && ~isfield(S, 'zona')
    error(['%s dibuat dengan hukum swing-up lama (model satu arah, sebelum 5 Des 2026). ' ...
        'Jalankan ulang simulasi_swingup.'], f);
end
end
