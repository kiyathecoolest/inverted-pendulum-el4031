classdef Sesi < handle
% SESI  Folder data satu sesi: data/<nama>/ (kalibrasi) atau data/<nama>/kendali/.
% Format file sama dengan versi Python lama, jadi identifikasi.m dan
% analisis_eksperimen.m tetap bisa membacanya.

    properties (Constant)
        KOLOM_LOG = {'seq', 't_us', 'fase', 'cx', 'ct', 'duty', 'ilegal'}
        KOLOM_INDEKS = {'berkas', 'uji', 'arah', 'duty', 'henti', 'ulangan', 'alasan', ...
            'n_harap', 'n_terima', 'rusak', 'lewat_batas', 'valid'}
        MAKS_HILANG = 0.01   % data tidak valid jika lebih dari 1% sampel hilang
    end

    properties
        dir
        indeks
        f_konfig
        konfig = struct()
    end

    methods
        function obj = Sesi(nama, sub)
            obj.dir = fullfile(alat.akar(), 'data', nama);
            if nargin > 1 && ~isempty(sub), obj.dir = fullfile(obj.dir, sub); end
            if ~isfolder(obj.dir), mkdir(obj.dir); end
            obj.indeks = fullfile(obj.dir, 'indeks.csv');
            obj.f_konfig = fullfile(obj.dir, 'konfig.json');
            if isfile(obj.f_konfig)
                obj.konfig = jsondecode(fileread(obj.f_konfig));
            end
        end

        function simpanKonfig(obj, varargin)
            for i = 1:2:numel(varargin)
                obj.konfig.(varargin{i}) = varargin{i + 1};
            end
            alat.tulis_teks(obj.f_konfig, jsonencode(obj.konfig, 'PrettyPrint', true));
        end

        function titik(obj, nama, kolom, baris)
            % Tambahkan titik ukur manual ke titik_<nama>.csv. baris: cell {baris x kolom}.
            f = fullfile(obj.dir, ['titik_' nama '.csv']);
            alat.tambah_csv(f, kolom, baris);
            fprintf('  tersimpan: %s\n', alat.relatif(f));
        end

        function n = ulangan(obj, uji, arah, duty, henti)
            n = 1;
            if ~isfile(obj.indeks), return; end
            kunci = {uji, sprintf('%d', arah), sprintf('%.4f', duty), henti};
            L = splitlines(strtrim(fileread(obj.indeks)));
            for i = 2:numel(L)
                f = strsplit(L{i}, ',');
                if numel(f) >= 5 && isequal(f(2:5), kunci), n = n + 1; end
            end
        end

        function valid = simpanUji(obj, h, uji, arah, duty, henti)
            % duty = besar duty yang diperintahkan; duty sebenarnya ada di log.
            if nargin < 4, arah = 0; end
            if nargin < 5, duty = 0; end
            if nargin < 6, henti = '-'; end
            ul = obj.ulangan(uji, arah, duty, henti);
            nama = sprintf('%s_%s_%+d_d%.3f_%d.csv', uji, char(datetime('now', 'Format', 'HHmmss')), ...
                arah, duty, ul);
            alat.tulis_csv(fullfile(obj.dir, nama), alat.Sesi.KOLOM_LOG, h.data);
            n = h.n;
            terima = size(h.data, 1);
            if n > 0, hilang = 1 - terima/n; else, hilang = 1; end
            valid = any(strcmp(h.alasan, alat.Sesi.alasanValid(uji))) && hilang <= alat.Sesi.MAKS_HILANG;
            alat.tambah_csv(obj.indeks, alat.Sesi.KOLOM_INDEKS, {nama, uji, arah, sprintf('%.4f', duty), ...
                henti, ul, h.alasan, n, terima, h.rusak, h.lewat, double(valid)});
            if terima > 0, ilegal = h.data(end, 7); else, ilegal = 0; end
            if valid, ket = 'VALID'; else, ket = 'TIDAK VALID'; end
            fprintf('  %s: %s, %d/%d sampel, transisi encoder ilegal %d, %s\n', nama, h.alasan, ...
                terima, n, ilegal, ket);
            if ilegal
                fprintf(2, '  ! Encoder kehilangan hitungan. Cek kabel, pull-up, ground, dan noise motor.\n');
            end
            if h.lewat
                fprintf(2, '  ! Cart melewati batas. Naikkan TSTOP (menu 9) atau turunkan duty.\n');
            end
        end
    end

    methods (Static)
        function a = alasanValid(uji)
            % Alasan berhenti yang datanya masih layak dianalisis.
            switch uji
                % ayun: SELESAI = rekam manual (menu 5); sisanya = PUMP otomatis,
                % ayunan bebas tetap direkam sesudah cart direm.
                case 'ayun', a = {'SELESAI', 'AMPLITUDO', 'WAKTU_HABIS', 'BATAS_PREDIKSI'};
                case 'arah', a = {'ARAH_BENAR'};
                case {'deadzone', 'dz_rel'}, a = {'BERGERAK', 'TIDAK_BERGERAK'};
                case {'step', 'tanda'}, a = {'WAKTU_HABIS', 'BATAS_PREDIKSI'};
                case 'rel', a = {'BERAT', 'MACET', 'MACET_AWAL', 'BATAS_PREDIKSI', 'WAKTU_HABIS'};
                otherwise, a = {};
            end
        end
    end
end
