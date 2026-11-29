# Laporan IEEE

Kerangka laporan akhir dalam bahasa Inggris. Format dan strukturnya mengikuti [IEEE Conference Template](https://www.overleaf.com/latex/templates/ieee-conference-template/grfzhhncsfqn), template resmi IEEE di Overleaf. Seluruh laporan ada di satu file, `main.tex`. **Panjang laporan maksimal 12 halaman.** Aturan tugas tidak menjelaskan apakah referensi ikut dihitung, jadi usahakan seluruh PDF, termasuk referensi, tidak lebih dari 12 halaman.

## Cara memakai di Overleaf
1. Di Overleaf, buat **New Project → Blank Project**.
2. Salin **seluruh isi** `main.tex`, lalu ganti semua isi `main.tex` di Overleaf.
3. Pastikan `main.tex` menjadi dokumen utama dan compiler-nya **pdfLaTeX**, lalu klik **Recompile**.
4. Kalau gambar sudah ada, unggah ke Overleaf dengan nama dan folder yang sama, misalnya `figures/diagram/flowchart.pdf`. Gambar yang belum ada akan tampil sebagai kotak merah selama mode draf.

Daftar pustaka sudah ada di `main.tex`, jadi file `.bib` tidak diperlukan. `IEEEtran.cls` sudah tersedia di TeX Live, distribusi LaTeX yang dipakai Overleaf.

Setelah disalin, **versi Overleaf menjadi versi utama**. Perubahan di sana tidak otomatis masuk ke repo, jadi salin kembali versi finalnya ke `report/main.tex`.

## Mengisi laporan
- Ganti setiap `\TODO{...}` dengan hasil yang sudah diukur atau diperiksa. **Jangan mengisinya dengan perkiraan.**
- Simpan gambar dengan nama yang diminta di `\reportfig`, dalam format `.pdf` atau `.png`. Gambar akan muncul otomatis. Kalau keduanya ada, yang dipakai adalah PDF.
- Semua teks di gambar harus berbahasa Inggris, lengkap dengan satuan, dan mudah dibaca. Input motor ditulis sebagai **duty cycle**. Label grafik dari skrip MATLAB sudah berbahasa Inggris. Jalankan ulang skripnya, karena **gambar lama tidak ikut berubah**.
- Untuk versi final, ganti `\drafttrue` menjadi `\draftfalse`. Semua `\TODO` dan gambar yang belum ada akan menimbulkan **error**. Overleaf kadang tetap membuat PDF meskipun ada error, jadi pastikan **log tidak berisi error**.
- Jangan mengubah margin, font, ukuran huruf, atau jarak baris agar muat 12 halaman. Ringkas isi laporannya.
- Ukuran kertasnya **A4** (`a4paper`), sesuai keputusan tim. Aturan tugas tidak menyebut ukuran kertas.

## Kesesuaian dengan ketentuan

| Ketentuan | Bagian di `main.tex` |
|---|---|
| I. Introduction | *Introduction* |
| II.a Model nonlinear, linear, dan diskrit | *Modelling* |
| II.b Spesifikasi dan alasannya | *Control Design Specifications* |
| III.a Controller dan controller + observer | *Controller Design* |
| III.b Uji kestabilan closed-loop: analitik **dan** komputasi | *Simulation* |
| IV.a Rangkaian, hubungan antarbagian, uji komponen dan integrasi | *Circuit Design* |
| IV.b Program embedded dan data CSV | *Flowchart Program* |
| V. Open-loop, closed-loop, gangguan, perbandingan, berbagai kondisi, dan rekomendasi | *Result and Analysis* |
| VI. Conclusion | *Conclusion* |

Nama dan urutan bagian di atas mengikuti ketentuan. IEEE menomori subbagian dengan **A, B**, bukan a, b. Di `main.tex`, komentar `% Target length` adalah pembagian halaman yang **disarankan**, bukan ketentuan. Video dan presentasi dinilai terpisah dari laporan.

## Yang harus dipastikan
1. **Model cart:** model cart nonlinear di laporan sengaja berupa **placeholder**. Data 29 November tidak mendukung satu nilai `u_c` untuk seluruh rel, sedangkan simulator dan firmware masih memakainya. Isi bagian ini setelah ada model yang didukung data baru. Model linear, rancangan, dan simulasi di laporan juga masih sementara. Jika modelnya berubah, sesuaikan semuanya.
2. **Spesifikasi:** tetapkan targetnya sebelum perbandingan akhir. Contoh "overshoot **at least** 20%" di soal tidak jelas, jadi tanyakan kepada dosen dan jangan langsung disalin.
3. **Hardware:** isi tipe komponen dan rangkaian hanya setelah dicek dari label, datasheet, foto, dan pengukuran.
4. **Referensi:** data keempat artikel sudah dicocokkan dengan Crossref, tetapi isi artikelnya belum dibaca dalam proyek ini. Baca dan pastikan setiap artikel mendukung kalimat yang mengutipnya. Cek juga nomor halaman Åström–Furuta di situs penerbit, karena ada sumber yang berbeda.
5. **Penulis:** isi nama, program studi, dan email ketiga anggota.

## Pemeriksaan akhir
- [ ] Log tidak berisi error saat memakai `\draftfalse`.
- [ ] Tidak ada tanda `??`, teks template, atau komentar revisi di PDF.
- [ ] Seluruh PDF maksimal 12 halaman dan semua gambar terbaca.
- [ ] Judul dan abstrak tidak berisi simbol, rumus, atau catatan kaki. Abstrak juga tidak berisi sitasi.
- [ ] Semua angka dapat ditelusuri ke file data dan ID parameter yang benar.
- [ ] Percobaan yang gagal dan target yang tidak tercapai ikut dilaporkan.
- [ ] Rumus di laporan sama dengan kode yang dipakai saat pengujian akhir.
