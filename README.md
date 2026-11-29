# Swing-Up dan Balancing Inverted Pendulum (ESP32, Python, MATLAB)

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
| `tools/lab.py` | Menu dan pencatat uji kalibrasi | Phase 1 | Siap |
| `data/<sesi>/` | CSV mentah dan hasil olahan; dibuat otomatis per sesi | Phase 1–4 | Kosong |
| `matlab/identifikasi.m` | Data CSV → parameter + validasi model | Phase 1 (Task 3) | Siap |
| `matlab/` (skrip baru) | Analisis open-loop, perbandingan C1/C2, analisis eksperimen | Phase 2–4 | Dibuat saat phase-nya |
| `matlab/simulasi_swingup.m` | Rancangan C1/C2, swing-up, dan simulasi nonlinear | Phase 2–3 | Siap |
| `matlab/ekspor_parameter.m` | Pemeriksaan hasil → `firmware/kendali/parameter.h` | Phase 3 | Siap |
| `matlab/+pendulum/` | Fungsi bersama: model, rancangan, simulator | Semua | Siap |
| `firmware/kendali` | Open-loop, balancing, swing-up, dan pengaman | Phase 4 | Siap; parameter masih kosong |
| `tools/kendali.py` | Menu dan pencatat uji kendali | Phase 4 | Siap |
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

Pasang pyserial sekali saja. Semua perintah `python` dijalankan dari folder utama repo. Ganti `COM5` dan nama sesi sesuai kondisi kalian:

```powershell
python -m pip install pyserial
```

1. **Kalibrasi:** upload `firmware/kalibrasi`, lalu ikuti [docs/panduan_kalibrasi.md](docs/panduan_kalibrasi.md).

   ```powershell
   python tools/lab.py COM5 --sesi 2026-12-02_alat1
   ```

2. **Identifikasi, simulasi, dan ekspor:** jalankan dari folder `matlab`. Simulasi membutuhkan Control System Toolbox. Periksa semua grafik dan peringatan sebelum ekspor.

   ```matlab
   identifikasi('../data/2026-12-02_alat1');
   simulasi_swingup('../data/2026-12-02_alat1/hasil/parameter.json');
   ekspor_parameter('../data/2026-12-02_alat1');
   ```

3. **Kendali:** upload `firmware/kendali`, cocokkan ID parameter, lalu ikuti [docs/panduan_kendali.md](docs/panduan_kendali.md).

   ```powershell
   python tools/kendali.py COM5 --sesi 2026-12-05_alat1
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
| `kalibrasi_pendulum.ino` | `firmware/kalibrasi`, `tools/lab.py`, `matlab/identifikasi.m` |
| `pendulum_lqr_realtime.ino`, `PendulumLQR/` | `firmware/kendali` |
| `monitor.py` | `tools/lab.py`, `tools/kendali.py` |
| `design_and_test.py`, `verify_in_matlab.m`, `perancangan_lqr.m`, `simulasi_closed_loop.m` | `matlab/simulasi_swingup.m`, `matlab/ekspor_parameter.m` |

`simulasi_closed_loop.m` memakai model nonlinear **dua arah**, sedangkan simulasi baru memakai model satu arah. Jika data menunjukkan batang cukup memengaruhi gerak cart, rumus lama itu bisa dilihat lagi dengan:

```powershell
git show 38236bc:simulasi_closed_loop.m
```
