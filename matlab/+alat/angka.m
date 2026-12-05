function v = angka(teks, bawaan, bulat)
% ANGKA  Minta angka dari Command Window. Koma desimal diterima. Kosong = bawaan.
if nargin < 2, bawaan = []; end
if nargin < 3, bulat = false; end
if isempty(bawaan), p = sprintf('%s: ', teks); else, p = sprintf('%s [%s]: ', teks, num2str(bawaan)); end
while true
    s = strtrim(input(p, 's'));
    if isempty(s) && ~isempty(bawaan), v = bawaan; return; end
    v = str2double(strrep(s, ',', '.'));
    if isfinite(v) && (~bulat || v == round(v)), return; end
    if bulat, disp('  Masukkan bilangan bulat.'); else, disp('  Masukkan angka.'); end
end
end
