function ok = siap_motor(a)
% SIAP_MOTOR  Tampilkan batas dan minta konfirmasi sebelum uji yang menyalakan motor.
st = a.status();
fprintf('\nCAP duty %.3f, TSTOP %d ms, batas %d..%d count\n', st.cap, st.tstop, st.min, st.maks);
disp('CEK: tangan & kabel jauh dari jalur, pemutus daya siap, satu orang memegang pemutus.');
disp('Berhenti: tombol STOP / SPASI di jendela grafik, Ctrl+C, atau putus daya motor.');
ok = strcmp(strtrim(input('Ketik NYALA jika daya motor sudah menyala dan semua aman: ', 's')), 'NYALA');
end
