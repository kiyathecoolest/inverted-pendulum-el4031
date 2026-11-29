function simpan_gambar(gbr, folder, nama)
% SIMPAN_GAMBAR  Simpan PNG (pratinjau) dan PDF vektor (laporan).
% folder kosong = mode contoh: gambar hanya ditampilkan, tidak disimpan.
if isempty(folder)
    set(gbr, 'Visible', 'on');
    return
end
exportgraphics(gbr, fullfile(folder, [nama '.png']), 'Resolution', 300);
exportgraphics(gbr, fullfile(folder, [nama '.pdf']), 'ContentType', 'vector');
close(gbr);
end
