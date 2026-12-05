function o = panel_kendali()
% PANEL_KENDALI  Kolom log firmware kendali dan isi grafik real-time-nya.
% Log (100 Hz): seq t_us mode ctrl cx ct x theta vf wf xh_x xh_v xh_phi xh_dphi
%               energi um um_eff duty dt_us ilegal tanda
% Garis putus-putus = estimasi observer (bermakna untuk C2).
o.kolom = {'seq', 't_us', 'mode', 'ctrl', 'cx', 'ct', 'x', 'theta', 'vf', 'wf', ...
    'xh_x', 'xh_v', 'xh_phi', 'xh_dphi', 'energi', 'um', 'um_eff', 'duty', ...
    'dt_us', 'ilegal', 'tanda'};
o.nKolom = numel(o.kolom);
o.laju = 100;
o.tanda = true;
o.nama_mode = {'IDLE', 'OPEN', 'KERING', 'ANGKAT', 'SWING', 'BALANCE', 'DIR', 'PASCA', 'LEPAS', 'TUNGGU', 'HOME'};
biru = [0 0.447 0.741]; merah = [0.85 0.325 0.098]; hijau = [0.466 0.674 0.188];
ungu = [0.494 0.184 0.556];
d = 180/pi;
o.panel = [ ...
    panel('Posisi cart x', 'cm', [garis(7, 100, 'x', biru, '-'), garis(11, 100, 'estimasi', biru, '--')]), ...
    panel('Sudut \theta (0 = gantung, \pm180 = tegak)', 'deg', garis(8, d, '\theta', merah, '-'), [-180 180]), ...
    panel('Kecepatan cart', 'm/s', [garis(9, 1, 'v (filter)', biru, '-'), garis(12, 1, 'estimasi', biru, '--')]), ...
    panel('Kecepatan sudut', 'rad/s', [garis(10, 1, '\omega (filter)', merah, '-'), garis(14, 1, 'estimasi', merah, '--')]), ...
    panel('Duty motor', 'duty (-1..1)', garis(18, 1, 'duty', hijau, '-')), ...
    panel('Energi (swing-up)', '-', garis(15, 1, 'energi', ungu, '-'))];
nm = o.nama_mode;
o.teks = @(r) sprintf('mode %s | C%d | x %+.1f cm | theta %+.1f deg | duty %+.3f | gangguan %d', ...
    nm{min(max(r(3), 0), numel(nm) - 1) + 1}, r(4), 100*r(7), d*r(8), r(18), r(21));
end

function p = panel(judul, satuan, g, acuan)
p = struct('judul', judul, 'satuan', satuan, 'garis', g);
if nargin > 3, p.acuan = acuan; else, p.acuan = []; end
end

function g = garis(kolom, skala, nama, warna, gaya)
g = struct('kolom', kolom, 'skala', skala, 'nama', nama, 'warna', warna, 'gaya', gaya);
end
