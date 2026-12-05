function s = tunggu(teks)
% TUNGGU  Tampilkan instruksi dan tunggu Enter. Kembalikan teks yang diketik.
s = input(sprintf('  %s', teks), 's');
end
