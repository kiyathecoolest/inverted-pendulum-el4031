function tambah_csv(f, kolom, baris)
% TAMBAH_CSV  Tambahkan baris (cell: satu baris per cell-row) ke CSV; header jika file baru.
% Teks yang mengandung koma/kutip diberi tanda kutip seperti modul csv Python.
baru = ~isfile(f);
fid = fopen(f, 'a', 'n', 'UTF-8');
if fid < 0, error('Tidak bisa menulis %s', f); end
c = onCleanup(@() fclose(fid));
if baru, fprintf(fid, '%s\n', strjoin(kolom, ',')); end
for i = 1:size(baris, 1)
    sel = cell(1, size(baris, 2));
    for j = 1:size(baris, 2)
        v = baris{i, j};
        if ischar(v) || isstring(v)
            v = char(v);
            if any(v == ',' | v == '"' | v == 10 | v == 13)
                v = ['"' strrep(v, '"', '""') '"'];
            end
            sel{j} = v;
        elseif islogical(v)
            sel{j} = sprintf('%d', v);
        else
            sel{j} = sprintf('%.10g', v);
        end
    end
    fprintf(fid, '%s\n', strjoin(sel, ','));
end
end
