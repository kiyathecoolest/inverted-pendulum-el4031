# Swing-Up dan Balancing Inverted Pendulum (ESP32, MATLAB)

**Daftar isi**

- [Struktur folder](#struktur-folder)
- [Konvensi](#konvensi)
- [Pin ESP32](#pin-esp32)
- [Cara pakai](#cara-pakai)
- [Jika uji gagal: nilai yang bisa diubah](#jika-uji-gagal-nilai-yang-bisa-diubah)
  - [Kalibrasi (`auto_kalibrasi`)](#kalibrasi-auto_kalibrasi)
  - [Kendali (`lab_kendali`)](#kendali-lab_kendali)
- [Aturan data](#aturan-data)
- [Arsip versi lama](#arsip-versi-lama)

Tugas Besar EL4031 Sistem Kendali Multivariabel. Targetnya adalah mengayunkan pendulum dari posisi menggantung sampai tegak (**swing-up**), lalu menjaganya tetap seimbang (**balancing**) di rel yang pendek. Ada dua pengendali yang dibandingkan:

- **C1:** DLQR dengan kecepatan dari turunan encoder yang difilter (EMA).
- **C2:** DLQR dengan *prediction observer*.

C1 dan C2 memakai swing-up yang sama. Rencana dan daftar tugas ada di [plan.md](plan.md) dan [todo.md](todo.md).

> **Status (29 Nov 2026):** program kalibrasi dan kendali sudah lolos kompilasi ESP32 dan diuji dengan alat tiruan di PC, tetapi **belum diuji di alat asli**. Parameter alat belum diukur, sehingga semua mode motor di firmware kendali **masih terkunci**. Folder yang masih kosong akan diisi pada phase-nya masing-masing.

## Struktur folder

| Folder | Isi | Diisi pada | Status |
|---|---|---|---|
| `hardware/foto`, `wiring`, `datasheet` | Foto alat dan label, wiring aktual, datasheet | Phase 1 (Task 1–2) | Kosong |
| `firmware/kalibrasi` | Uji komponen dan pengiriman data mentah | Phase 1 | Siap |
| `matlab/auto_kalibrasi.m` | Kalibrasi otomatis satu perintah (disarankan) | Phase 1 | Baru; dicek dengan data sintetis, belum di alat |
| `matlab/lab_kalibrasi.m` | Menu uji kalibrasi manual (cadangan, untuk mengulang satu uji) | Phase 1 | Siap; diuji dengan ESP32 tiruan, belum di alat |
| `matlab/+alat/` | Komunikasi serial ESP32, grafik real-time, penyimpanan CSV (dipakai kedua menu) | Phase 1–4 | Siap |
| `data/<sesi>/` | CSV mentah dan hasil olahan; dibuat otomatis per sesi | Phase 1–4 | Kosong |
| `matlab/identifikasi.m` | Data CSV → parameter + validasi model | Phase 1 (Task 3) | Siap |
| `matlab/` (skrip baru) | Analisis open-loop dan perbandingan C1/C2 | Phase 2–4 | Dibuat saat phase-nya |
| `matlab/kontrol_digital.m` | Langkah CTMS *Digital Controller Design* dengan model proyek, termasuk cek loop ESP32 dan `parameter.h`. Petanya: [docs/ctms_ke_proyek.md](docs/ctms_ke_proyek.md) | Phase 2–4 | Siap |
| `matlab/analisis_observer.m` | Controller 2: rank, pole, matriks orde 8, separation principle, error estimasi, kompromi pole vs noise | Phase 2 | Siap |
| `matlab/uji_ketahanan.m` | C1, C2, dan swing-up pada semua variasi parameter | Phase 3 | Siap |
| `matlab/analisis_eksperimen.m` | Log `lab_kendali` → tingkat keberhasilan, metrik C1 vs C2, simulasi vs eksperimen | Phase 4 | Siap |
| `matlab/simulasi_swingup.m` | Rancangan C1/C2, swing-up, dan simulasi nonlinear | Phase 2–3 | Siap |
| `matlab/ekspor_parameter.m` | Pemeriksaan hasil → `firmware/kendali/parameter.h` | Phase 3 | Siap |
| `matlab/+pendulum/` | Fungsi bersama: model dua arah (`fisik.m`, `model_linear.m`), rancangan, simulator. Penurunan dan rujukan: [docs/model_dinamika.md](docs/model_dinamika.md) | Semua | Siap; swing-up dirancang ulang untuk model dua arah (`swingup.m`), belum diuji di alat |
| `firmware/kendali` | Open-loop, balancing, swing-up, dan pengaman | Phase 4 | Siap; parameter masih kosong |
| `matlab/lab_kendali.m` | Menu uji kendali + grafik real-time + pencatat CSV | Phase 4 | Siap; diuji dengan ESP32 tiruan, belum di alat |
| `docs/` | Panduan kalibrasi dan kendali; dokumen desain berikutnya | Semua | Sebagian |
| `report/main.tex` | Laporan IEEE dalam satu file, termasuk daftar pustaka; petunjuk ada di `report/README.md` | Phase 2–5 | Kerangka siap; hasil uji belum diisi |
| `report/references` | File pendukung daftar pustaka | Phase 2–5 | Kosong |
| `report/figures/<bagian>` | Grafik final: `kalibrasi`, `model`, `simulasi`, `eksperimen`, `diagram` | Phase 1–5 | Kosong |
| `video/mentah`, `final` | Rekaman uji; **tidak di-commit** (terlalu besar) | Phase 4–5 | Kosong |
| `presentation/` | Slide dan asetnya | Phase 5 | Kosong |
| `submission/` | Berkas akhir yang dikumpulkan, termasuk link video | Phase 5 | Kosong |
| `arsip/` | Program, model Simulink, dan grafik versi lama | — | Hanya referensi |

Grafik di `data/<sesi>/hasil/` adalah hasil kerja. Salin hanya versi final ke `report/figures/`, supaya laporan tidak tercampur grafik dari sesi lain.

## Konvensi

| Besaran | Definisi |
|---|---|
| $x$ | 0 di ujung A, positif ke arah B (ujung rel diberi label A dan B) |
| $\theta$ | **0 menggantung, $\pm\pi$ tegak**; positif jika ujung bawah batang yang menggantung didorong ke arah +x |
| $\phi$ | $\mathrm{wrap}(\theta-\pi)$, dipakai untuk balancing di dekat posisi tegak |
| $u$ | **Duty cycle** $-1$ sampai $1$; positif menggerakkan cart ke +x |
| $u_b$, $u_c$ | Deadzone duty: saat cart **mulai** bergerak dan saat **sudah** bergerak |

Semua input motor, termasuk deadzone, CAP, log, dan rumus, memakai **duty**, bukan nilai PWM. Nilai timer hanya dipakai di fungsi `motor()` pada firmware. Deadzone tetap bergantung pada frekuensi PWM, catu daya, dan driver. Karena itu, firmware kendali menolak kompilasi jika frekuensi atau resolusi PWM berbeda dari saat kalibrasi.

Tanda encoder dan motor dicari lewat pengujian, bukan diasumsikan.

## Pin ESP32

| Komponen | GPIO | Catatan |
|---|---|---|
| L298N `ENA`, `IN1`, `IN2` | 25, 26, 27 | PWM 1000 Hz, 8-bit (256 tingkat duty) |
| Encoder sudut (`ENCA1`, `ENCA2`) | 33, 32 | Dibaca dalam mode 4× |
| Encoder cart (`ENCB1`, `ENCB2`) | 39, 36 | Tidak punya pull-up internal; dibaca dalam mode 4× |

Sinyal encoder ke ESP32 **tidak boleh lebih dari 3,3 V**. Ukur dulu sebelum menyambungkannya.

## Cara pakai

> **Keselamatan:** siapkan pemutus daya motor fisik. Matikan daya motor saat upload, saat menyentuh cart, dan pada uji yang tidak memakai motor. Baca panduannya sebelum menyalakan motor.

Hanya perlu **MATLAB (R2019b atau lebih baru)** dan Arduino IDE; tidak ada Python. Semua perintah MATLAB dijalankan dari folder `matlab`. Ganti `COM5` dan nama sesi sesuai kondisi kalian (`serialportlist` menampilkan port yang ada). Tutup Serial Monitor Arduino dulu, karena port hanya bisa dipakai satu program.

Menu berjalan di Command Window. Selama setiap uji, jendela grafik menampilkan sinyal secara real-time (cart, sudut, kecepatan, duty, estimasi observer, energi) dan semua sampel disimpan ke CSV. Untuk berhenti: tombol **STOP** atau **SPASI** di jendela grafik, atau Ctrl+C. Pada uji kendali, tombol **G** menandai waktu gangguan.

1. **Kalibrasi:** upload `firmware/kalibrasi`, lalu ikuti [docs/panduan_kalibrasi.md](docs/panduan_kalibrasi.md).

   ```matlab
   auto_kalibrasi('COM5', '2026-12-06_alat2');   % otomatis (disarankan), langsung menjalankan identifikasi
   lab_kalibrasi('COM5', '2026-12-06_alat2');    % menu manual, cadangan untuk mengulang satu uji
   ```

2. **Identifikasi, simulasi, dan ekspor:** jalankan dari folder `matlab`. Simulasi membutuhkan Control System Toolbox. Periksa semua grafik dan peringatan sebelum ekspor.

   ```matlab
   identifikasi('../data/2026-12-02_alat1');
   simulasi_swingup('../data/2026-12-02_alat1/hasil/parameter.json');
   kontrol_digital('../data/2026-12-02_alat1');        % langkah CTMS + bukti analitik
   analisis_observer('../data/2026-12-02_alat1/hasil/parameter.json');
   uji_ketahanan('../data/2026-12-02_alat1');
   ekspor_parameter('../data/2026-12-02_alat1');
   ```

3. **Kendali:** upload `firmware/kendali`, cocokkan ID parameter, lalu ikuti [docs/panduan_kendali.md](docs/panduan_kendali.md).

   ```matlab
   lab_kendali('COM5', '2026-12-05_alat1');
   ```

4. **Analisis eksperimen:** setelah setiap sesi kendali, dari folder `matlab`:

   ```matlab
   analisis_eksperimen('../data/2026-12-05_alat1');
   ```

Untuk mencoba simulasi sebelum ada data, jalankan `simulasi_swingup('contoh')`. Semua angkanya **karangan**, jadi jangan dipakai untuk alat atau laporan.

## Jika uji gagal: nilai yang bisa diubah

Nilai disebut dengan **namanya**, bukan nomor baris, karena nomor baris berubah setiap kali file diedit. Cari namanya dengan Ctrl+F.

- MATLAB kalibrasi: blok `C.*` di awal [matlab/auto_kalibrasi.m](matlab/auto_kalibrasi.m) ("Nilai yang DITETAPKAN tim").
- Firmware kalibrasi: blok `constexpr` di awal [firmware/kalibrasi/kalibrasi.ino](firmware/kalibrasi/kalibrasi.ino).
- Firmware kendali: blok `constexpr` di awal [firmware/kendali/kendali.ino](firmware/kendali/kendali.ino). **Jangan edit `parameter.h` dengan tangan**; file itu dibuat ulang oleh `ekspor_parameter`.

> **Pengaman, jangan dilonggarkan supaya uji "lolos":** `HEARTBEAT_MS`, `TELAT_US`, `MACET_MS`, `MACET_COUNT`, `C.TSTOP_MS`, `JATUH_RAD`, `ENERGI_MAKS`, `ILEGAL_MAKS`. Semuanya menghentikan motor saat ada yang salah. Jika salah satunya sering muncul, cari penyebabnya (mekanik, kabel, laptop) dan diskusikan dengan tim sebelum mengubahnya. Setelah mengubah firmware, upload ulang. Jika **perintah** serial firmware kalibrasi diubah, naikkan `VERSI` (ino) dan `VERSI_FIRMWARE` (`auto_kalibrasi.m`) bersama-sama.

**Jendela PANTAU (langkah tangan).** Setiap langkah "dorong/geser cart … lalu Enter" (titik nol, tengah, cek titik nol, pemulihan reset) membuka jendela real-time: cx dalam count dan mm dari ujung A, sudut batang dalam count dan derajat (0 = menggantung), jumlah transisi ilegal encoder, serta apakah cart di dalam batas aman. Atur posisinya sambil melihat angka itu, lalu tekan Enter/Spasi di jendela itu atau klik LANJUT. Skala mm memakai 24 count/mm dari `C.SPEK_*`.

**Jika uji gagal: sesi tidak berhenti sendiri (sejak 9 Des 2026).** Motor dihentikan, lalu program mencetak `>>> PERLU INTERVENSI`, posisi cart (count dan mm dari ujung A), dan daftar yang perlu dicek untuk penyebab itu. Lalu kamu memilih:

| Pilihan | Artinya |
|---|---|
| `u` ulangi | Perbaiki dulu (dorong cart, kencangkan kabel, dan sebagainya), lalu uji yang sama diulang |
| `l` lewati | Uji itu dilewati; datanya tetap tersimpan tetapi tidak dipakai identifikasi. Saat **pindah posisi** gagal, `l` berarti cart sudah kamu dorong dengan tangan ke dekat tujuan |
| `a` cek titik nol | Matikan daya motor, dorong cart ke ujung A: count dibandingkan dengan 0 (toleransi `C.CEK_NOL_TOL`, 24 count = 1 mm). Jika bergeser, titik nol dan batas aman bisa dipasang lagi. Hasilnya dicatat di `titik_cek_nol.csv`, lalu menu muncul lagi |
| `b` berhenti | Sesi selesai. Data yang sudah direkam tetap tersimpan; ulangi di sesi baru |

Uji arah motor, deadzone di tengah, dan tanda θ tidak bisa dilewati (hasilnya dibutuhkan langkah berikutnya), jadi pilihannya hanya `u` atau `b`. Jika ESP32 ter-reset, `u` memasang lagi titik nol dan batas: matikan daya motor, dorong cart ke ujung A, Enter; geser ke tengah, biarkan batang diam, Enter; lalu ketik NYALA. Batas aman tetap sama karena dihitung dari ujung A. Yang masih berhenti langsung: Ctrl+C, dan kesalahan pengaturan sebelum uji (misalnya firmware beda versi atau duty step terlalu rapat).

### Kalibrasi (`auto_kalibrasi`)

| Pesan / alasan | Penyebab yang mungkin | Yang bisa diubah | Catatan |
|---|---|---|---|
| `Firmware kalibrasi di ESP32 ... butuh versi N` | Firmware lama di ESP32 | Tidak ada; upload ulang `kalibrasi.ino` dari repo yang sudah di-pull | — |
| `Cart tidak bergerak sampai CAP maksimum 1.00` (uji arah atau deadzone) | Daya motor mati, jumper ENA, kabel, atau cart benar-benar terjepit | Tidak di kode: cek kelistrikan dan mekanik | Sejak 9 Des `C.CAP` dan `C.CAP_MAKS` = 1 (keputusan tim), jadi tidak ada lagi pertanyaan "Naikkan CAP". Untuk membatasi lagi, kecilkan keduanya |
| `pindah ke ... count berhenti: MACET` | Titik berat: gesekan di situ lebih besar dari $u_b$ di tengah | Otomatis: perpindahan dicoba ulang dengan duty +0,1 sampai CAP. Jika tetap macet di duty 1: X lebih kecil, atau `C.DZ_JARAK_BATAS` lebih besar | 9 Des: pindah ke 398 count (17 mm dari ujung A) macet di duty 0,561 |
| `Step duty ... : MACET` (uji step) | Duty step di bawah $u_b$ titik berat yang dilewati cart | Pilih `l` (lewati) untuk duty rendah; atau perbaiki rel di posisi itu; `C.LEVEL_STEP` | 9 Des (alat 2): step duty 0,547 macet di 1225 count (51 mm); deadzone di 1562 count butuh $u_b$+ 0,90 |
| cx negatif, `DI_LUAR_BATAS`, atau cart tidak bergerak padahal count di tengah | Count cart hilang: belt/pulley encoder slip atau meloncat gigi, baut longgar di poros encoder. Tanpa transisi ilegal = mekanik, bukan noise | Pilih `a` saat intervensi (cek dan setel ulang titik nol); `C.KE_DUTY_MAKS` lebih kecil jika slip saat perpindahan cepat | 9 Des (`alat2_03`): step −0,652 di "2128 count" tidak bergerak sama sekali (batang pun diam), lalu cx < 161. Perpindahan KE kini direkam sebagai `pindah_*.csv` |
| `Motor terbalik di kedua arah` | Kabel motor terbalik | Otomatis: tanda motor dibalik lalu diuji ulang. Manual: `a.tanya('SIGN M 1')` di awal `auto_kalibrasi.m` menjadi `SIGN M -1`, atau tukar kabel motor | Sebelum 9 Des, uji ulang setelah dibalik tidak jalan jika CAP sudah dinaikkan dua kali (bug, sudah diperbaiki) |
| `GAGAL: kedua arah tidak konsisten` / `arah masih salah setelah tanda motor dibalik` | Driver, IN1/IN2, atau encoder cart | Tidak di kode. Cek wiring; pin ada di `IN1`, `IN2`, `ENA`, `ENCB1`, `ENCB2` (ino) | Jika pin diubah, ubah juga di `kendali.ino` |
| `Duty gerak ... butuh CAP lebih tinggi` / `CAP ... terlalu dekat dengan u_b` | Duty pindah posisi = $u_b$ + `C.TAMBAH_DUTY` melebihi CAP | `C.CAP_MAKS`, `C.TAMBAH_DUTY` | Duty gerak harus ≥ $u_b$ + 0,03, kalau tidak cart tersendat |
| `Count tidak bertambah dari ujung A ke tengah` (langkah 1c) | Label ujung A/B tertukar | Tidak ada; titik nol diambil dari ujung seberangnya | — |
| `Batas A ... melewati ujung A` (langkah 1c) | X terlalu besar untuk posisi tengah itu | `C.REL_SETENGAH_CM` lebih kecil (atau jawab X lebih kecil), atau geser tengah menjauhi ujung A | Batas B **tidak** diperiksa program: pastikan sendiri tengah + X masih di dalam rel |
| Lebar daerah aman | Keputusan tim | `C.REL_SETENGAH_CM` (cm, dari tengah ke tiap sisi). `[]` = ditanyakan | Skala tetap 24 count/mm dari `C.SPEK_*`; tanpa tanda di rel |
| Skala cart alat lain berbeda | Encoder/pulley lain | `C.SPEK_CART_PPR`, `C.SPEK_PULLEY_GIGI`, `C.SPEK_PITCH_MM` | Skala spesifikasi selalu dipakai; penggaris hanya pembanding |
| Deadzone sepanjang rel: `TIDAK bergerak sampai CAP` di suatu posisi | Titik berat di rel | X lebih kecil; `C.DZ_JARAK_BATAS`, `C.DZ_POSISI`; atau `C.CAP_MAKS` | Lebih baik rel/belt/roda diperbaiki dulu |
| `HEARTBEAT_PUTUS` | Laptop telat mengirim heartbeat (biasanya karena grafik live) | `C.GRAFIK_LANGSUNG = false`; `C.GAMBAR_MAKS_S`, `C.JEDA_HB_TURUN_S` | `HEARTBEAT_MS` (ino) adalah pengaman |
| `LOOP_TERLAMBAT` | Loop ESP32 terlambat | Tidak di kode; cek apakah ada kode tambahan/Serial print di firmware | `TELAT_US` adalah pengaman |
| `MACET` / `MACET_AWAL` | Count cart diam padahal motor menyala: titik berat, encoder cart lepas | Mekanik dulu. `MACET_MS`, `CARI_MACET_MS`, `GESER_MIN` (ino) | Pengaman; jangan dilonggarkan tanpa diskusi |
| `Duty step ... terlalu rapat` | $u_b$ dekat `C.CAP_STEP` | `C.CAP_STEP`, `C.LEVEL_STEP` | Butuh ≥ 3 level dengan jarak ≥ 0,03 |
| Uji step sering `BATAS_PREDIKSI`, data pendek | Rel pendek untuk duty tinggi | X lebih besar (jika rel masih licin); `C.STEP_MS` lebih kecil | `C.TSTOP_MS` jangan dikecilkan asal |
| `PERIKSA: V harus naik bersama duty` / `error validasi > 2x latih` (peta motor) | Titik berat di jalur step, atau step latih dan validasi mulai di posisi rel yang berbeda (deadzone bergantung posisi) | Tidak di kode: mulai step di bagian rel yang sama (sekitar tengah), atau perbaiki rel. Duty step: `C.LEVEL_STEP` | Sejak 9 Des model motor = peta duty → $V$, $T$ per arah (lihat [docs/panduan_kalibrasi.md](docs/panduan_kalibrasi.md) §4.7). alat2_04: validasi −0,504 mulai 176 mm, latih 145 mm |
| `Amplitudo ... tidak tercapai dalam 15 s` (ayunan) | Pompa tidak cukup kuat atau rel pendek | `C.AMP_DEG` (amplitudo lebih kecil), `C.N_AYUN` | Duty pompa sudah dinaikkan otomatis per ulangan |
| `PERIKSA: selisih > 10%` (c ukur vs $\omega^2/g$) | Skala salah, tanda θ, cart bergeser saat ayun, sabuk loncat gigi | Tidak di kode; cek data dan grafik `kopling` | Jangan lanjut ke desain sebelum jelas |
| Skala sudut perlu dicek ulang | Encoder sudut dicurigai | `C.CEK_SUDUT_TANGAN = true` (putaran tangan) | Bawaan: 4000 count/putaran dari spesifikasi |
| Ingin batas rel dicari motor | — | `C.REL_MANUAL = false`; lalu `C.MARGIN`, `C.DUTY_REL`, `C.MAKS_LANGKAH_REL`, `C.BERAT_PERSEN` | 6 Des: cara ini berhenti di titik berat, bukan ujung rel |

### Kendali (`lab_kendali`)

Nilai rancangan (gain, swing-up `SW_*`, batas rel, duty teruji) datang dari `simulasi_swingup` → `ekspor_parameter` → `parameter.h`. Untuk mengubahnya, ubah masukan simulasi lalu **ekspor ulang**, bukan edit `parameter.h`.

| Alasan berhenti | Penyebab yang mungkin | Yang bisa diubah | Catatan |
|---|---|---|---|
| `PARAMETER_KOSONG`, `SWINGUP_TIDAK_DIIZINKAN`, `BALANCE_TIDAK_DIIZINKAN` | Belum ekspor, atau ekspor mengunci mode yang gagal di simulasi | Kalibrasi/identifikasi ulang, `simulasi_swingup`, `ekspor_parameter` | Kunci ini sengaja; jangan dibuka manual |
| `BATAS_PREDIKSI` / `BATAS_TERLEWATI` | Swing-up butuh rel lebih panjang dari yang ada | `simulasi_swingup(sumber, X)` dengan setengah rel X (m), lalu ekspor ulang; perintah `REL` hanya bisa mempersempit | Minimal `REL_MIN` (10 mm) |
| `ENERGI_BERLEBIH` | Swing-up memompa terlalu kuat | Kisi `A`, `kp`, `lead` di `simulasi_swingup`, lalu ekspor ulang | `ENERGI_MAKS` adalah pengaman |
| `GAGAL_TANGKAP` | Sudut tangkap/zona luncur tidak cocok dengan alat | Kisi sudut tangkap dan zona di `simulasi_swingup`; `GAGAL_TANGKAP_MAKS` (kendali.ino) hanya jumlah percobaan | Cek dulu apakah model cocok dengan data |
| `JATUH` | Balancing tidak stabil, tanda salah, atau parameter tidak cocok | Rancangan ulang (`kontrol_digital`, `analisis_observer`); `JATUH_RAD` adalah pengaman | — |
| `TANDA_THETA_SALAH`, `BELUM_CEK_THETA` | Tanda encoder sudut belum/salah dicek | Ulangi menu 1 `lab_kendali` ("Titik nol dan cek tanda") | — |
| `TIDAK_DIANGKAT` | Balancing angkat manual belum dimulai dalam waktu tunggu | Angkat batang sampai dekat tegak dan diam; syarat di `ANGKAT_RAD`, `ANGKAT_W`, `ANGKAT_MS` | — |
| `MACET` / `ARAH_SALAH` | Cart tidak bergerak / berlawanan dengan duty | Mekanik dan wiring; `MACET_MS`, `MACET_COUNT` adalah pengaman | — |
| `ENCODER_ILEGAL` | Lebih dari `ILEGAL_MAKS` transisi ilegal | Kabel/pull-up encoder (maks 3,3 V) | Pengaman |
| `HEARTBEAT_PUTUS` / `LOOP_TERLAMBAT` | Laptop telat (> 300 ms) / loop ESP32 telat | Tutup program lain, matikan grafik berat; `HEARTBEAT_MS`, `TELAT_US` adalah pengaman | — |
| `HOME_TIDAK_SAMPAI` | Cart gagal kembali ke tengah | `V_HOME`, `HOME_KP`, `HOME_TOL` (kendali.ino); cek titik berat | — |

## Aturan data

- Gunakan **nama sesi berbeda untuk setiap alat**, atau setelah mekanik atau kabel diubah.
- `parameter.h` hanya berlaku untuk alat yang diukur. **Ekspor ulang** sebelum memakainya di alat lain atau setelah alat diubah. Setiap ekspor disimpan di `data/<sesi>/hasil/ekspor/<ID>/` agar log kendali bisa ditelusuri ke rancangannya.
- Simpan semua hasil uji, termasuk yang gagal. Folder `data/` ikut di-commit karena menjadi data historis untuk laporan.
- Nilai yang belum diukur tidak diisi dengan tebakan. MATLAB menampilkannya sebagai `BELUM DIUKUR`.

## Arsip versi lama

Folder `arsip/` berisi skrip analisis open-loop dan modelnya, model Simulink tim (`modelling.slx`, `modelling1.slx`, `params_pendulum.m`), serta grafik lama. **Angka di dalamnya belum diperbarui dengan hasil ukur dan bukan acuan desain.** Skrip lama memakai input PWM −255 sampai 255, bukan duty. Di `modelling.slx` juga ada rumus yang salah tulis: `u(1)-u(2)=b*u(3)`.

Program yang sudah digantikan telah dihapus, tetapi masih tersedia di commit `38236bc`:

| Program lama | Pengganti |
|---|---|
| `kalibrasi_pendulum.ino` | `firmware/kalibrasi`, `matlab/lab_kalibrasi.m`, `matlab/identifikasi.m` |
| `pendulum_lqr_realtime.ino`, `PendulumLQR/` | `firmware/kendali` |
| `monitor.py` | `matlab/lab_kalibrasi.m`, `matlab/lab_kendali.m` |
| `tools/lab.py`, `tools/kendali.py` (Python, dihapus 5 Des 2026; ada di commit `4307b62`) | `matlab/lab_kalibrasi.m`, `matlab/lab_kendali.m`, `matlab/+alat/` |
| `design_and_test.py`, `verify_in_matlab.m`, `perancangan_lqr.m`, `simulasi_closed_loop.m` | `matlab/simulasi_swingup.m`, `matlab/ekspor_parameter.m` |

Sejak 5 Des 2026 simulasi baru juga memakai model nonlinear **dua arah** (lihat [docs/model_dinamika.md](docs/model_dinamika.md)), tetapi parameternya dipetakan dari hasil identifikasi, bukan angka `simulasi_closed_loop.m` lama.
