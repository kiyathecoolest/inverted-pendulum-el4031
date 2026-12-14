# Panduan Uji Parameter Nonlinear (tanpa kalibrasi)

Uji cepat (sekitar 10 menit) untuk parameter nonlinear saja. Tidak ada uji tanda encoder, cari ujung rel, skala, atau titik nol di ujung A. Data disimpan mentah ke `data/<sesi>/` lalu dianalisis terpisah; `identifikasi.m` dan `parameter.json` yang sudah ada tidak berubah.

| Bagian | Yang diukur |
|---|---|
| Ayunan bebas dari sekitar 90°, cart ditahan rem motor | redaman viskos $b_\theta$, Coulomb $T_k$, kuadratik $b_2$ |
| Deadzone naik lalu turun, 5 posisi × 2 arah | $u_b$ (mulai bergerak), $u_c$ (berhenti), perubahan sepanjang rel |
| Step 5 duty × 2 arah × 2 ulangan, diakhiri motor dilepas | peta motor $V(u)$, $T(u)$, gesekan coast |

## Langkah

1. Upload `firmware/uji_nonlinear/uji_nonlinear.ino` (bukan firmware kalibrasi). Tutup Serial Monitor.
2. Ukur dengan penggaris: setengah lebar daerah aman dari tengah rel (mm), jauh dari ujung yang macet.
3. Dari folder `matlab`:

   ```matlab
   uji_nonlinear('COM5', '2026-12-10_alat2_nl');
   ```

4. Ikuti perintah di Command Window:
   - Cart ke tengah, batang diam, Enter (titik nol).
   - Nyalakan daya motor. Dua kali: angkat batang ke horizontal, Enter, lepas tanpa didorong.
   - Enter, lalu tangan jauh dari cart. Deadzone dan step berjalan otomatis.
   - Jika pindah posisi gagal: `u` ulangi, `l` lewati, `b` berhenti.
5. Kirim nama folder sesi untuk dianalisis.

Arah duty → +x ditentukan otomatis dari uji deadzone pertama. Tanda sudut dan skala dihitung saat analisis. Skala 24 count/mm (spek encoder dan pulley) hanya dipakai untuk batas aman dan tampilan.

Nilai yang bisa diubah ada di blok `C.*` di awal `matlab/uji_nonlinear.m`. Pengaman firmware (`HEARTBEAT_MS`, `TELAT_US`, `MACET_MS`, prediksi batas) jangan dilonggarkan.
