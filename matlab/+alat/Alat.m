classdef Alat < handle
% ALAT  Hubungan serial MATLAB <-> ESP32 (firmware kalibrasi atau kendali).
%
%   a = alat.Alat('COM5', 'kalibrasi');   % atau 'kendali'
%   st = a.status();  p = a.posisi();  a.tanya('REFX');
%   h = a.uji('REC 30000', 35, false, alat.panel_kalibrasi());
%
% Protokol sama dengan firmware: baris teks "isi*CC\n", CC = XOR semua byte isi (hex).
% Selama uji motor, MATLAB mengirim heartbeat "H" tiap 80 ms. Jika MATLAB macet
% lebih dari 500 ms (kalibrasi) atau 300 ms (kendali), firmware menghentikan motor sendiri.
%
% Saat uji: tombol STOP / SPASI = berhenti, G = tandai gangguan (firmware kendali),
% menutup jendela grafik = berhenti, Ctrl+C di Command Window = berhenti.
% Ini BUKAN pengganti pemutus daya motor fisik.

    properties (Constant)
        BAUD = 921600
        JENDELA_S = 10        % lebar jendela grafik (detik)
        GAMBAR_S = 0.10       % grafik digambar ulang paling cepat tiap 100 ms (lebih jarang jika laptop lambat)
        HEARTBEAT_S = 0.08
    end

    properties
        jenis                 % 'kalibrasi' atau 'kendali'
        boot = ''             % ID boot ESP32 terakhir (berubah = ESP32 reset)
        rusak = 0             % jumlah baris yang checksum-nya salah
    end

    properties (Access = protected)
        s = []                % objek serialport
        buf = uint8([])
        antre = {}            % baris yang datang bersama jawaban tanya(), belum dipakai
        mintaStop = false
        mintaTanda = 0
        ujiAktif = false
        bolehTanda = false
        detakAktif = false    % uji motor: heartbeat wajib dikirim
        tHb = []              % waktu heartbeat terakhir (tic)
    end

    properties (SetAccess = protected)
        jedaHbMaks = 0        % jeda heartbeat terpanjang di uji terakhir (s)
    end

    methods
        function obj = Alat(port, jenis)
            if ~any(strcmp(jenis, {'kalibrasi', 'kendali'}))
                error('jenis harus ''kalibrasi'' atau ''kendali''.');
            end
            obj.jenis = jenis;
            if isempty(port), return; end           % tanpa port: hanya untuk uji offline
            obj.s = serialport(port, alat.Alat.BAUD, 'Timeout', 1);
            pause(1.5);                             % tunggu ESP32 selesai reset
            flush(obj.s);
        end

        function tutup(obj)
            if ~isempty(obj.s) && isvalid(obj.s)
                try
                    obj.kirim('STOP');
                    pause(0.05);
                catch
                end
                delete(obj.s);
            end
            obj.s = [];
        end

        function delete(obj)
            obj.tutup();
        end

        % ------------------------------------------------------------ dasar
        function kirim(obj, perintah)
            obj.tulisMentah(uint8([char(perintah) 10]));
        end

        function baris = bacaBaris(obj)
            % Semua baris yang sudah lengkap dan lolos checksum (tanpa "*CC").
            % Baris sisa dari tanya() dikembalikan lebih dulu, sesuai urutan datang.
            baris = obj.antre;
            obj.antre = {};
            b = obj.bacaMentah();
            if ~isempty(b), obj.buf = [obj.buf, b]; end
            k = find(obj.buf == 10, 1, 'last');
            if isempty(k), return; end
            lama = baris;
            teks = char(obj.buf(1:k-1));
            obj.buf = obj.buf(k+1:end);
            semua = strsplit(teks, char(10));
            baris = cell(1, numel(semua));
            m = 0;
            for i = 1:numel(semua)
                t = strtrim(semua{i});
                if isempty(t), continue; end
                isi = alat.Alat.periksa(t);
                if isempty(isi)
                    obj.rusak = obj.rusak + 1;
                else
                    m = m + 1;
                    baris{m} = isi;
                end
            end
            baris = [lama, baris(1:m)];
        end

        function f = tanya(obj, perintah, awalan, batas)
            % Kirim perintah, tunggu jawaban berawalan 'awalan' (bawaan 'O').
            if nargin < 3, awalan = 'O'; end
            if nargin < 4, batas = 1.5; end
            obj.kirim(perintah);
            nama = strtok(perintah);
            t0 = tic;
            while toc(t0) < batas
                L = obj.bacaBaris();
                for i = 1:numel(L)
                    f = strsplit(L{i}, ',', 'CollapseDelimiters', false);
                    if strcmp(f{1}, 'R')
                        error('alat:Ditolak', '%s', strjoin(f(2:end), ','));
                    end
                    % Jawaban "O" harus menyebut perintah yang sama.
                    if strcmp(f{1}, awalan) && (~strcmp(awalan, 'O') || ...
                            (numel(f) > 1 && strcmp(f{2}, nama)))
                        % Baris sesudah jawaban (mis. sampel "D" pertama uji yang
                        % baru dimulai) disimpan untuk bacaBaris() berikutnya.
                        % Dulu dibuang: tiap uji kehilangan ~30 sampel awal.
                        obj.antre = L(i+1:end);
                        return
                    end
                end
                pause(0.002);
            end
            error('alat:TanpaJawaban', '%s: tidak ada jawaban dari ESP32', perintah);
        end

        function [cx, ct] = posisi(obj)
            p = obj.tanya('GET', 'P');
            cx = str2double(p{2});
            ct = str2double(p{3});
        end

        function st = status(obj)
            f = obj.tanya('STAT', 'S');
            % i = indeks field dari 0 (f{1} = 'S'), sama dengan versi Python dan urutan snprintf firmware.
            n = @(i) str2double(f{i + 1});
            b = @(i) strcmp(f{i + 1}, '1');
            st.boot = f{2};
            st.ref = b(2);
            st.arah = b(4);
            st.min = n(5);
            st.maks = n(6);
            st.cap = n(7);
            st.tstop = n(8);
            if strcmp(obj.jenis, 'kalibrasi')
                st.lim = b(3);
                st.sx = n(9); st.st = n(10); st.sm = n(11);
                pesan = {'ESP32 RESET di tengah sesi. Titik nol, batas, tanda, dan arah HILANG.', ...
                         'Cek catu daya/kabel, lalu ulangi dari menu 1.'};
            else
                st.nol_t = b(12);
                st.cek_t = b(13);
                st.terisi = b(14);
                st.bal = [b(15), b(16)];
                st.swing = b(17);
                st.amp = n(18);
                st.id = f{20};
                if numel(f) > 20, st.rel = n(20); else, st.rel = NaN; end   % setengah rel aman (m)
                pesan = {'ESP32 RESET. Titik nol dan cek arah HILANG: ulangi menu 1 dan 2.', ...
                         'Cari penyebabnya (catu daya, noise motor, kabel USB) sebelum lanjut.'};
            end
            if ~isempty(obj.boot) && ~strcmp(st.boot, obj.boot)
                fprintf(2, '\n!!! %s\n!!! %s\n', pesan{:});
            end
            obj.boot = st.boot;
        end

        % ------------------------------------------------------------ uji + grafik
        function h = uji(obj, perintah, batasS, motor, o)
            % Jalankan satu uji, tampilkan sinyal secara real-time, kumpulkan datanya.
            %   o = alat.panel_kalibrasi() atau alat.panel_kendali() (bisa diubah):
            %     nKolom, laju (Hz), panel (struct array), tanda (bool),
            %     saatData (fungsi untuk blok baris baru, opsional), teks (fungsi status)
            if ~isfield(o, 'saatData'), o.saatData = []; end
            if ~isfield(o, 'teks'), o.teks = []; end
            % langsung = false: garis grafik tidak digambar selama uji (hanya teks status dan
            % tombol STOP), lalu digambar sekali di akhir. Menggambar bisa menahan MATLAB
            % ratusan ms dan membuat heartbeat telat; mode ini dipakai auto_kalibrasi.
            if ~isfield(o, 'langsung'), o.langsung = true; end
            rusak0 = obj.rusak;
            obj.mintaStop = false;
            obj.mintaTanda = 0;
            obj.bolehTanda = o.tanda;
            G = obj.bukaGrafik(o, perintah);

            % Heartbeat HARUS dikirim tepat sebelum perintah: membuka grafik bisa
            % makan > 300 ms, dan firmware menolak perintah motor (TANPA_HEARTBEAT)
            % jika H terakhir lebih tua dari 300 ms.
            if motor, obj.kirim('H'); end
            obj.tanya(perintah);
            obj.ujiAktif = true;
            obj.detakAktif = motor;
            obj.tHb = tic;
            obj.jedaHbMaks = 0;
            bersih = onCleanup(@() obj.akhiriPaksa(G));  % Ctrl+C / error -> STOP

            nMaks = ceil(batasS*o.laju*1.2) + 1000;
            data = zeros(nMaks, o.nKolom);
            nData = 0;
            nGambar = 0;
            akhir = {};
            stopDikirim = false;
            jedaGambar = alat.Alat.GAMBAR_S;
            tGambar = tic; t0 = tic;
            while isempty(akhir) && toc(t0) < batasS
                % Heartbeat dicek di beberapa titik dalam satu putaran: menggambar dan
                % membaca serial bisa lambat, dan firmware berhenti jika H telat > 300 ms.
                obj.detak();
                if obj.mintaStop && ~stopDikirim
                    obj.kirim('STOP');
                    stopDikirim = true;
                end
                while obj.mintaTanda > 0
                    obj.kirim('TANDA');
                    obj.mintaTanda = obj.mintaTanda - 1;
                end

                L = obj.bacaBaris();
                obj.detak();
                if ~isempty(L)
                    adaE = find(startsWith(L, 'E,'), 1);
                    if ~isempty(adaE)
                        akhir = strsplit(L{adaE}, ',', 'CollapseDelimiters', false);
                    end
                    blok = alat.Alat.uraiData(L, o.nKolom);
                    if ~isempty(blok)
                        nb = size(blok, 1);
                        if nData + nb > size(data, 1)
                            data = [data; zeros(max(nb, size(data, 1)), o.nKolom)]; %#ok<AGROW>
                        end
                        data(nData+1:nData+nb, :) = blok;
                        nData = nData + nb;
                        if ~isempty(o.saatData), o.saatData(blok); end
                    end
                end

                if toc(tGambar) > jedaGambar
                    obj.detak();
                    tg = tic;
                    if o.langsung
                        nGambar = obj.gambar(G, o, data, nGambar, nData);
                    else
                        obj.teksSaja(G, o, data, nData);   % grafik digambar sesudah uji
                    end
                    % Laptop lambat: gambar lebih jarang supaya heartbeat tetap lancar.
                    jedaGambar = max(alat.Alat.GAMBAR_S, 4*toc(tg));
                    obj.detak();
                    tGambar = tic;
                else
                    alat.Alat.tidur();
                end
            end
            obj.detakAktif = false;
            if strcmp(obj.jenis, 'kalibrasi'), batasHb = 0.5; else, batasHb = 0.3; end  % batas firmware
            if motor && obj.jedaHbMaks > 0.7*batasHb
                fprintf(2, '  ! Jeda heartbeat terpanjang %.0f ms (firmware berhenti di %.0f ms). Tutup program lain.\n', ...
                    1e3*obj.jedaHbMaks, 1e3*batasHb);
            end
            data = data(1:nData, :);
            obj.gambar(G, o, data, nGambar, nData);

            if isempty(akhir)
                obj.kirim('STOP');
                h = struct('alasan', 'TANPA_AKHIR', 'n', 0, 'lewat', 0, 'data', data, ...
                    'rusak', obj.rusak - rusak0, 'stop', true);
            else
                h = struct('alasan', akhir{2}, 'n', str2double(akhir{3}), ...
                    'lewat', str2double(akhir{4}), 'data', data, ...
                    'rusak', obj.rusak - rusak0, 'stop', stopDikirim);
            end
            obj.ujiAktif = false;
            clear bersih
            obj.tutupGrafik(G, sprintf('%s  ->  %s  (%d/%d sampel)', perintah, h.alasan, nData, h.n));
        end

        % ------------------------------------------------------------ callback grafik
        function stop(obj)
            obj.mintaStop = true;
        end

        function tandai(obj)
            if obj.bolehTanda, obj.mintaTanda = obj.mintaTanda + 1; end
        end

        function detak(obj)
            % Kirim heartbeat jika sudah waktunya (hanya saat uji motor berjalan).
            if ~obj.detakAktif, return; end
            j = toc(obj.tHb);
            if j > alat.Alat.HEARTBEAT_S
                obj.kirim('H');
                obj.tHb = tic;
                obj.jedaHbMaks = max(obj.jedaHbMaks, j);
            end
        end

        function w = ukurGambar(obj, o, detik)
            % Jeda terlama (s) dalam loop yang sama dengan uji(), dengan grafik live dan data
            % buatan, tanpa motor. Jeda ini sama dengan keterlambatan heartbeat saat uji motor.
            % (Waktu satu panggilan gambar saja terlalu kecil: render terjadi di drawnow/pause berikutnya.)
            if nargin < 3, detik = 4; end
            G = obj.bukaGrafik(o, 'uji kecepatan grafik (motor tidak menyala)');
            n = round(detik*o.laju);
            tt = (0:n-1)'/o.laju;
            data = zeros(n, o.nKolom);
            data(:, 2) = 1e6*tt;
            data(:, 3:end) = round(1000*sin(2*pi*tt*(1:o.nKolom-2)/3));
            nGambar = 0;
            jedaGambar = alat.Alat.GAMBAR_S;
            w = 0;
            mulai = false;
            tGambar = tic; t0 = tic; tLalu = tic;
            while toc(t0) < detik
                nData = min(n, round(toc(t0)*o.laju));
                if mulai, w = max(w, toc(tLalu)); end   % putaran pertama termasuk menyiapkan jendela
                tLalu = tic;
                if toc(tGambar) > jedaGambar && nData > nGambar
                    tg = tic;
                    nGambar = obj.gambar(G, o, data, nGambar, nData);
                    jedaGambar = max(alat.Alat.GAMBAR_S, 4*toc(tg));
                    tGambar = tic;
                    mulai = true;
                else
                    alat.Alat.tidur();
                end
            end
            obj.tutupGrafik(G, sprintf('Uji kecepatan grafik: jeda terlama %.0f ms', 1e3*w));
        end
    end

    methods (Access = protected)
        % Dua fungsi ini bisa diganti subclass untuk uji tanpa alat.
        function b = bacaMentah(obj)
            b = uint8([]);
            n = obj.s.NumBytesAvailable;
            if n > 0
                b = reshape(uint8(read(obj.s, n, 'uint8')), 1, []);
            end
        end

        function tulisMentah(obj, b)
            write(obj.s, b, 'uint8');
        end

        function akhiriPaksa(obj, G)
            if obj.ujiAktif
                obj.ujiAktif = false;
                try, obj.kirim('STOP'); catch, end
                fprintf(2, '  Uji dihentikan (STOP dikirim).\n');
                obj.tutupGrafik(G, 'DIHENTIKAN');
            end
        end

        function G = bukaGrafik(obj, o, perintah)
            f = findobj(groot, 'Type', 'figure', 'Tag', 'pendulum_live');
            if isempty(f)
                f = figure('Tag', 'pendulum_live', 'Name', 'Pendulum - sinyal real-time', ...
                    'NumberTitle', 'off', 'Color', 'w', 'Position', [80 80 1100 700]);
            else
                f = f(1);
                clf(f);
                figure(f);
            end
            f.WindowKeyPressFcn = @(~, e) obj.tombol(e.Key);
            f.CloseRequestFcn = @(src, ~) obj.tutupSaatUji(src);
            G.fig = f;
            uicontrol(f, 'Style', 'pushbutton', 'String', 'STOP  (spasi)', 'Units', 'normalized', ...
                'Position', [0.01 0.935 0.14 0.055], 'FontSize', 11, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.80 0.15 0.15], 'ForegroundColor', 'w', ...
                'Callback', @(~, ~) obj.stop());
            if o.tanda
                uicontrol(f, 'Style', 'pushbutton', 'String', 'Tandai gangguan (G)', ...
                    'Units', 'normalized', 'Position', [0.16 0.935 0.14 0.055], 'FontSize', 10, ...
                    'Callback', @(~, ~) obj.tandai());
                x0 = 0.31;
            else
                x0 = 0.16;
            end
            G.info = uicontrol(f, 'Style', 'text', 'Units', 'normalized', ...
                'Position', [x0 0.935 0.98-x0 0.05], 'FontSize', 11, 'HorizontalAlignment', 'left', ...
                'BackgroundColor', 'w', 'String', sprintf('%s  |  menunggu data...', perintah));

            np = numel(o.panel);
            tl = tiledlayout(f, ceil(np/2), min(np, 2), 'TileSpacing', 'compact', 'Padding', 'compact');
            tl.OuterPosition = [0 0 1 0.92];
            maksTitik = ceil(alat.Alat.JENDELA_S*o.laju*1.5);
            G.ax = gobjects(1, np);
            G.garis = cell(1, np);
            for i = 1:np
                P = o.panel(i);
                ax = nexttile(tl);
                % Interaksi bawaan (zoom/pan/toolbar) dihitung ulang setiap XLim berubah dan
                % membuat tiap gambar ulang lambat, sehingga heartbeat bisa telat.
                try
                    disableDefaultInteractivity(ax);
                    ax.Toolbar.Visible = 'off';
                catch
                end
                hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
                title(ax, P.judul);
                ylabel(ax, P.satuan);
                xlabel(ax, 't (s)');
                xlim(ax, [0 alat.Alat.JENDELA_S]);
                if isfield(P, 'acuan')
                    for y = P.acuan, yline(ax, y, ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off'); end
                end
                G.garis{i} = gobjects(1, numel(P.garis));
                for j = 1:numel(P.garis)
                    g = P.garis(j);
                    G.garis{i}(j) = animatedline(ax, 'Color', g.warna, 'LineStyle', g.gaya, ...
                        'LineWidth', 1.2, 'MaximumNumPoints', maksTitik, 'DisplayName', g.nama);
                end
                if numel(P.garis) > 1
                    legend(ax, 'Location', 'northwest', 'AutoUpdate', 'off');
                end
                G.ax(i) = ax;
            end
            G.perintah = perintah;
            drawnow;
        end

        function n = gambar(obj, G, o, data, nGambar, nData)
            n = nGambar;
            if ~isvalid(G.fig) || nData <= nGambar, drawnow limitrate; return; end
            baru = data(nGambar+1:nData, :);
            t = baru(:, 2)/1e6;
            for i = 1:numel(o.panel)
                P = o.panel(i);
                for j = 1:numel(P.garis)
                    g = P.garis(j);
                    addpoints(G.garis{i}(j), t, baru(:, g.kolom)*g.skala);
                end
            end
            tAkhir = t(end);
            W = alat.Alat.JENDELA_S;
            set(G.ax, 'XLim', [max(0, tAkhir - W), max(W, tAkhir)]);
            teks = sprintf('%s  |  t = %.1f s  |  %d sampel', G.perintah, tAkhir, nData);
            if ~isempty(o.teks), teks = [teks '  |  ' o.teks(data(nData, :))]; end
            G.info.String = teks;
            drawnow limitrate;
            n = nData;
        end

        function teksSaja(~, G, o, data, nData)
            if ~isvalid(G.fig) || nData == 0, drawnow limitrate; return; end
            teks = sprintf('%s  |  t = %.1f s  |  %d sampel (grafik digambar sesudah uji)', G.perintah, ...
                data(nData, 2)/1e6, nData);
            if ~isempty(o.teks), teks = [teks '  |  ' o.teks(data(nData, :))]; end
            G.info.String = teks;
            drawnow limitrate;
        end

        function tombol(obj, kunci)
            switch lower(kunci)
                case 'space', obj.stop();
                case 'g', obj.tandai();
            end
        end

        function tutupSaatUji(obj, src)
            if obj.ujiAktif, obj.stop(); end
            delete(src);
        end

        function tutupGrafik(~, G, teks)
            if isvalid(G.fig)
                G.fig.CloseRequestFcn = 'closereq';
                G.fig.WindowKeyPressFcn = '';
                set(findobj(G.fig, 'Style', 'pushbutton'), 'Enable', 'off');
                G.info.String = teks;
                drawnow;
            end
            try, commandwindow; catch, end   % fokus kembali ke Command Window untuk input()
        end
    end

    methods (Static)
        function tidur()
            % Jeda 1 ms TANPA memproses antrean grafik. pause() ikut menunggu gambar ulang
            % yang tertunda, sehingga satu putaran bisa > 300 ms dan heartbeat telat.
            % Tombol STOP tetap diproses saat drawnow di gambar().
            try
                java.lang.Thread.sleep(1);
            catch
                pause(0.001);
            end
        end

        function isi = periksa(t)
            % Kembalikan isi baris jika checksum cocok, selain itu ''.
            isi = '';
            k = find(t == '*', 1, 'last');
            if isempty(k) || numel(t) - k ~= 2 || k == 1, return; end
            b = uint8(t(1:k-1));
            bit = double(bitget(repmat(b(:), 1, 8), repmat(1:8, numel(b), 1)));
            c = sum(mod(sum(bit, 1), 2).*2.^(0:7));
            cek = sscanf(t(k+1:end), '%2x');
            if isscalar(cek) && cek == c, isi = t(1:k-1); end
        end

        function blok = uraiData(L, nKolom)
            % Baris "D,..." dengan tepat nKolom angka -> matriks.
            D = L(startsWith(L, 'D,'));
            if isempty(D), blok = zeros(0, nKolom); return; end
            D = D(count(D, ',') == nKolom);
            if isempty(D), blok = zeros(0, nKolom); return; end
            v = sscanf(strjoin(cellfun(@(s) s(3:end), D, 'UniformOutput', false), ','), '%f,');
            if numel(v) == nKolom*numel(D)
                blok = reshape(v, nKolom, []).';
            else                                     % ada angka rusak: urai satu per satu
                blok = zeros(numel(D), nKolom);
                m = 0;
                for i = 1:numel(D)
                    w = sscanf(D{i}(3:end), '%f,');
                    if numel(w) == nKolom, m = m + 1; blok(m, :) = w.'; end
                end
                blok = blok(1:m, :);
            end
        end
    end
end
