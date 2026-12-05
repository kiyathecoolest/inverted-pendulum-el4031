function tulis_teks(f, teks)
% TULIS_TEKS  Tulis teks UTF-8 ke file (menimpa).
fid = fopen(f, 'w', 'n', 'UTF-8');
if fid < 0, error('Tidak bisa menulis %s', f); end
c = onCleanup(@() fclose(fid));
fwrite(fid, teks, 'char');
end
