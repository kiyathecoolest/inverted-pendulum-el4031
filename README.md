# Swing-Up dan Balancing Inverted Pendulum (ESP32, MATLAB)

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
