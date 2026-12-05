function tulis_csv(f, kolom, M)
% TULIS_CSV  Tulis header + matriks angka ke CSV (bilangan bulat tetap tanpa desimal).
fid = fopen(f, 'w');
if fid < 0, error('Tidak bisa menulis %s', f); end
c = onCleanup(@() fclose(fid));
fprintf(fid, '%s\n', strjoin(kolom, ','));
if ~isempty(M)
    fmt = [strjoin(repmat({'%.10g'}, 1, size(M, 2)), ',') '\n'];
    fprintf(fid, fmt, M.');
end
end
