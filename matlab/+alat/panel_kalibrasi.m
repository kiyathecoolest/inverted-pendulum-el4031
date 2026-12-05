function o = panel_kalibrasi()
% PANEL_KALIBRASI  Kolom log firmware kalibrasi dan isi grafik real-time-nya.
% Log: seq t_us fase cx ct duty ilegal  (500 Hz)
o.kolom = {'seq', 't_us', 'fase', 'cx', 'ct', 'duty', 'ilegal'};
o.nKolom = numel(o.kolom);
o.laju = 500;
o.tanda = false;
biru = [0 0.447 0.741]; merah = [0.85 0.325 0.098]; hijau = [0.466 0.674 0.188];
o.panel = [ ...
    panel('Posisi cart (cx)', 'count', garis(4, 1, 'cx', biru, '-')), ...
    panel('Sudut batang (ct)', 'count', garis(5, 1, 'ct', merah, '-')), ...
    panel('Duty motor', 'duty (-1..1)', garis(6, 1, 'duty', hijau, '-')), ...
    panel('Fase uji (0 pra, 1 gerak, 2 pasca)', '-', garis(3, 1, 'fase', [0.3 0.3 0.3], '-'))];
fase = {'pra', 'gerak', 'pasca'};
o.teks = @(d) sprintf('fase %s | cx %d | ct %d | duty %+.3f', fase{min(max(d(3), 0), 2) + 1}, ...
    d(4), d(5), d(6));
end

function p = panel(judul, satuan, g)
p = struct('judul', judul, 'satuan', satuan, 'garis', g);
end

function g = garis(kolom, skala, nama, warna, gaya)
g = struct('kolom', kolom, 'skala', skala, 'nama', nama, 'warna', warna, 'gaya', gaya);
end
