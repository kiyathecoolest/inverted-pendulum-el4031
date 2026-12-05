function port = pilih_port(port)
% PILIH_PORT  Pakai port yang diberikan, atau tampilkan daftar port dan minta pilihan.
if nargin > 0 && ~isempty(port), port = char(port); return; end
ada = serialportlist("available");
if isempty(ada), error('Tidak ada port serial. Cek kabel USB dan driver ESP32.'); end
for i = 1:numel(ada), fprintf(' %d. %s\n', i, ada(i)); end
i = alat.angka('Pilih port', 1, true);
port = char(ada(i));
end
