# Implementation Plan: EL4031 Inverted Pendulum Control System (Rebuild)

## Overview
Merancang, menyimulasikan, mengimplementasikan pada perangkat keras nyata (ESP32 + driver L298N + catu daya 12 V + 2 quadrature encoder), mendokumentasikan dalam laporan IEEE Conference berbahasa Inggris (maksimal 12 halaman, Overleaf/LaTeX), serta memublikasikan video pengujian YouTube untuk sistem **Linear Cart-Pole Inverted Pendulum** guna memenuhi seluruh ketentuan Tugas Besar EL4031 (tenggat: **24 Desember 2026**, dikerjakan oleh **3 orang**).

**Target akhir: sistem harus bisa *swing-up* dari posisi menggantung ($\theta=0$), lalu *balancing* di posisi tegak ($\theta=\pm\pi$).** Swing-up adalah target utama proyek (tidak diwajibkan di soal) dan harus dirancang sesuai rel yang pendek. Balancing diselesaikan lebih dulu karena diperlukan untuk menangkap batang setelah swing-up.

Proyek ini dibangun ulang secara sistematis dari nol untuk mengatasi kegagalan eksperimen sebelumnya (hasil kalibrasi belum jelas dan cart langsung menabrak batas rel) serta melengkapi syarat wajib mata kuliah yang belum terpenuhi (implementasi & perbandingan **Controller** vs **Controller + Observer/Estimator**).

## Course Requirements & Grading Rubric Mapping (EL4031 — 100 Poin)
1. **Perancangan Pengendali (max 20 poin):**
   - Model Plant: Nonlinear, Linearized LTI, dan Discrete-Time LTI.
   - Minimal 2 skema pengendali & perbandingannya:
     - **Skema 1 (Controller):** Discrete-Time LQR (atau Pole Placement) dengan diferensiasi numerik terfilter (EMA / Alpha-Beta) pada $x, \theta$.
     - **Skema 2 (Controller + Observer/Estimator):** Discrete-Time LQR + Discrete Full-Order Luenberger Prediction Observer (atau Steady-State Kalman Filter / LQG), sesuai materi EL4031 W7a & W13.
   - Pengujian kestabilan wajib dilakukan **secara analitik** (eigenvalue $s$-plane/$z$-plane $|z|<1$, rank controllability/observability, Separation Principle) **DAN secara komputasi** (simulasi).
2. **Implementasi Hardware (max 30 poin):**
   - **Pengujian komponen elektronika secara individual** (Encoder A, Encoder B, Motor DC + L298N + 12 V supply) **DAN pengujian integrasi seluruh sistem**.
   - Implementasi *open-loop* dan *closed-loop* (kedua skema pengendali) secara *real-time* di perangkat keras.
   - **Menyimpan data pengukuran (*logging*) ke dalam format `.csv` / `.txt` sebagai data historis.**
3. **Penulisan Laporan (max 20 poin):**
   - Format IEEE Conference (LaTeX/Overleaf), Bahasa Inggris, maksimal 12 halaman, ringkas dan tidak berbelit-belit.
   - **Justifikasi teknis wajib berbasis engineering & hasil pengujian empiris** (bukan asumsi), menyertakan angka hasil pengukuran aktual.
   - Section wajib: `I. Introduction`, `II. Problem Statement` (`a. Modelling`, `b. Control Design Specifications`), `III. Research Method` (`a. Controller Design`, `b. Simulation`), `IV. Implementation` (`a. Circuit Design`, `b. Flowchart Program`), `V. Result and Analysis`, `VI. Conclusion`.
4. **Analisis (max 20 poin):**
   - Interpretasi mendalam hasil simulasi vs implementasi, evaluasi performa di berbagai kondisi (awal miring, gangguan sentilan, perbandingan Controller 1 vs 2), serta rekomendasi peningkatan desain ke depan.
5. **Presentasi & Video Pengujian (max 10 poin):**
   - Video pengujian YouTube: uji hardware *open-loop* + gangguan (*disturbance*) dan *closed-loop* + gangguan (*disturbance*).
   - Slide presentasi lengkap & penyampaian lancar beserta hasil pengujian dan analisis.

## Architecture Decisions (Pipeline `.ino` + `.m`)
Menggabungkan **ESP32 (`.ino`) + MATLAB (`.m`)** (keputusan 5 Des 2026: Python dihapus; MATLAB menjadi satu-satunya program di laptop) dengan pembagian peran tegas:
1. **ESP32 (`.ino`) — Real-Time Execution & Raw Data Streaming:**
   - Menjalankan loop deterministik (100–200 Hz via `micros()` / timer), membaca quadrature encoder, menggerakkan driver L298N (`ENA/IN1/IN2`), serta mengirim baris data CSV mentah (`t_us, mode, countA, countB, x_m, phi_rad, u_pwm, ...`) lewat USB Serial.
   - Tidak melakukan *curve fitting* atau komputasi berat di ESP32 agar data tidak kehilangan sampel.
2. **MATLAB `serialport` (`lab_kalibrasi.m`, `lab_kendali.m`, paket `+alat`) — Host Test Runner, Emergency Stop, Grafik Real-Time, & `.csv` Logger:**
   - Menampilkan setiap state secara real-time selama uji (cart, sudut, kecepatan, duty, estimasi observer, energi).
   - Menjadi antarmuka menu di Command Window untuk menjalankan uji komponen satu per satu (`ENC_A`, `ENC_B`, `MOTOR_DZ`, `MOTOR_STEP`, `PEND_SWING`) dan uji sistem terintegrasi (`OPEN_LOOP`, `CTRL1`, `CTRL2`).
   - Menyimpan seluruh stream serial secara deterministik ke file `.csv` / `.txt` berstempel waktu (memenuhi syarat data historis rubrik Poin 30), serta menyediakan tombol *emergency stop* cepat dari laptop.
3. **MATLAB (`.m`) — Empirical Identification, Analytical Proof, Control Design, & Simulation:**
   - Membaca file `.csv` hasil logger (`readtable`) untuk melakukan **regresi/curve-fitting akurat** (mencari kurva deadzone L298N, $v_{\max}$ & $\tau$ di berbagai tingkat duty, $T_{\text{swing}}$ & $I$, serta validasi faktor skala encoder).
   - Membuktikan kestabilan secara **analitik** dan **komputasi** (simulasi RK4 nonlinear + emulasi ESP32), lalu men-generate header parameter C++ (`firmware/kendali/parameter.h`) untuk `.ino` serta mem-plot overlay **Simulasi vs Eksperimen `.csv`** untuk laporan.
- **Engine Simulasi Utama:** Menggunakan **MATLAB Script (`.m`)** dengan solver RK4 untuk plant nonlinear kontinu dan emulasi diskrit $T_s$ agar konsisten 1:1 dengan loop diskrit ESP32. Simulink opsional jika waktu tersisa.
- **Variabel Input Kontrol ($u$):** Menggunakan **Normalized Signed Duty Cycle $u \in [-1, +1]$** di seluruh pemodelan, MATLAB, logger, dan hukum kontrol ESP32. Konversi ke integer PWM timer (`0..PWM_MAX`) + pin arah `IN1/IN2` dilakukan tepat di lapisan aktuator setelah kompensasi deadzone dan saturasi, sehingga model & gain $\mathbf{K}_d$ independen terhadap perubahan resolusi PWM ESP32 (8/10/12-bit) dan terhindar dari pengondisian numerik ekstrem.
- **Konvensi & Unit Tunggal:** Seluruh kode MATLAB dan firmware ESP32 memakai satuan SI (meter, radian, detik) dengan referensi tengah rel aktual $x_{\text{ref}} = (x_{\min}+x_{\max})/2$ dan konvensi sudut **$\theta=0$ menggantung, $\theta=\pm\pi$ tegak**. Di dekat posisi tegak, $\phi=\mathrm{wrap}(\theta-\pi)$. $\theta$ positif jika ujung bawah batang yang menggantung didorong ke arah $+x$; tandanya **diuji di alat**, lalu dicek lagi dari data ($c>0$). Detail: `docs/panduan_kalibrasi.md`.
- **Mode kendali:** `IDLE -> SWING-UP -> BALANCE (C1/C2)`, dengan `FAULT` dari semua mode aktif. C1 dan C2 memakai swing-up yang sama agar perbandingannya adil. Mode angkat manual tetap ada untuk pengujian dan cadangan.
- **Kompensasi deadzone:** bedakan input saat mulai bergerak ($u_b$) dan saat sudah bergerak ($u_c$). Semua deadzone dinyatakan sebagai **duty** ($u_b$, $u_c\in[0,1]$), bukan nilai PWM, agar model dan laporan tidak bergantung pada resolusi PWM. Deadzone tetap bergantung pada frekuensi PWM, catu daya, dan driver; firmware kendali menolak kompilasi jika frekuensi/resolusi PWM berbeda dari kalibrasi. Observer memakai `u_model` (input setelah deadzone diperhitungkan). Kompensasi berdasarkan posisi hanya dipakai jika terbukti dari data.
- **Urutan Implementasi & Laporan Overleaf:** modelling dan desain C1, C2, serta swing-up diselesaikan lebih dulu (Fase 1–3). Firmware kendali dimulai di awal Fase 4. Laporan ditulis mulai Fase 4 (Bab I–IV) dan diselesaikan di Fase 5 (Bab V–VI); selama Fase 1–3 setiap anggota mencatat rumus, pilihan desain, dan alasannya.

## Team Division (3 Orang, s.d. 24 Des 2026)

**Prinsip:** setiap anggota memegang **satu bidang teknis dari awal sampai akhir** dan **menulis sendiri bagian laporan untuk bidang itu**. Tidak ada anggota yang khusus menulis laporan. Sesi alat dihadiri ketiganya: satu memegang laptop, satu siap memutus daya, satu mencatat dan merekam.

**Urutan fokus:** sampai Checkpoint 3, fokusnya **modelling dan desain C1, C2, dan swing-up**. Firmware kendali (Task 10) mulai di awal Fase 4. Laporan mulai ditulis di Fase 4 untuk Bab II–III dan di Fase 5 untuk Bab V–VI. Selama Fase 1–3, setiap orang mencatat rumus, pilihan desain, dan alasannya agar mudah dipindah ke laporan.

| | **Anggota A — Modelling & Hardware** | **Anggota B — Controller 1 & Swing-up** | **Anggota C — Controller 2 & Bukti Kestabilan** |
|---|---|---|---|
| **Modelling & desain (Fase 1–3)** | Task 1–3 (memimpin sesi kalibrasi); model cart/motor baru yang memperhitungkan gesekan bergantung posisi; Task 4 (model nonlinear, linear di tegak dan menggantung, ZOH, open-loop, rank controllability/observability); rentang variasi parameter dari sebaran data | Task 5 (spesifikasi); Task 6 (C1: DLQR + EMA); Task 7A (swing-up, syarat tangkap, perpindahan ke balancing); Task 9 (skenario dan metrik C1 vs C2) | Task 7 (C2: observer prediksi atau Kalman, $\mathbf{L}_d$, pengaruh noise kuantisasi, isi awal observer saat pindah dari swing-up); bukti analitik **kedua** controller (matriks loop orde-8, $\lvert z\rvert<1$, separation principle); uji ketahanan C1 dan C2 terhadap variasi parameter |
| **Firmware & eksperimen (Fase 4)** | Task 11 (uji open-loop + gangguan); pantau mekanik | Tuning C1 dan swing-up di alat | Task 10 (ekspor `parameter.h`, firmware `kendali`, `lab_kendali`, uji kering); memimpin Task 12 dan 12A; tuning observer |
| **Diserahkan ke anggota lain** | Struktur parameter `P` untuk model cart baru (paling awal), lalu parameter terukur dan model linear | $\mathbf{K}_d$ dan pole closed-loop C1 ke C; syarat tangkap swing-up | $\mathbf{L}_d$ dan hasil uji ketahanan ke B; `parameter.h` teruji, CSV eksperimen, video mentah |
| **Bagian laporan** | II.A *Modelling*; IV.A *Circuit Design* (uji komponen + integrasi); V: identifikasi & open-loop | II.B *Control Design Specifications*; III.A bagian C1 dan swing-up; III.B bagian simulasi (komputasi); V: perbandingan simulasi C1 vs C2 | III.A bagian C2; III.B bagian bukti analitik; IV.B *Flowchart Program*; V: closed-loop + gangguan, swing-up, simulasi vs eksperimen |
| **Bagian bersama** | I. *Introduction*; editor akhir (kompilasi, $\le 12$ halaman, konsistensi notasi dan angka); diagram rangkaian | VI. *Conclusion* + rekomendasi; abstrak | Flowchart; Task 15 video YouTube |
| **Review silang** | Membaca bagian C | Membaca bagian A | Membaca bagian B |

Slide presentasi (Task 16): setiap anggota membuat dan membawakan slide untuk bagiannya sendiri.

### Fokus sekarang: modelling, C1, C2, dan swing-up (mulai 3 Des)

**Kondisi data:** data `data/2026-11-29_kalibrasi-alat-2_01` **tidak boleh dipakai untuk desain**. Skala x belum ada, skala sudut harus diulang, dan model cart dengan $u_c$ konstan gagal divalidasi. Data ini hanya dipakai A untuk mencari **bentuk** model gesekan dalam satuan count (posisi `cx` tercatat di file deadzone dan step). Untuk mengecek kode, pakai `pendulum.muat_parameter('contoh')`. Angkanya **karangan** dan tidak boleh masuk laporan atau `parameter.h`.

**Pembagian file** (agar tidak ada dua orang mengubah fungsi yang sama):

| | A | B | C |
|---|---|---|---|
| **File** | `identifikasi.m` (motor dan gesekan), `+pendulum/model_linear.m`, `+pendulum/muat_parameter.m`, `+pendulum/variasi.m`, fungsi `langkah()` dan `kompensasi()` di `+pendulum/simulasi.m` | `+pendulum/rancang.m` (bagian $\mathbf{K}$, $Q/R$, EMA), `simulasi_swingup.m`, cabang C1 dan swing-up di fungsi utama `simulasi.m` | Fungsi observer baru (bagian $\mathbf{L}$ dipindah dari `rancang.m`), `+pendulum/matriks_loop.m`, cabang C2 di fungsi utama `simulasi.m` |

**Urutan dan titik serah:**
1. **A, hari pertama:** tetapkan bentuk field `P` untuk model cart baru (misalnya apakah $u_c$ menjadi fungsi posisi), agar B dan C bisa langsung memakainya.
2. **A, B, C paralel:** model linear memakai `u_model` (input setelah deadzone dikompensasi), jadi rumus C1, C2, dan swing-up bisa dikerjakan sambil A menyusun model gesekan.
3. **B → C:** begitu $\mathbf{K}_d$ ada, C memilih pole observer ($2$–$4\times$ lebih cepat dari pole C1).
4. **C → B:** hasil uji ketahanan menunjukkan apakah C1 dan swing-up perlu diubah.
5. **Setelah data kalibrasi baru layak:** A menjalankan fitting ulang, lalu B dan C menjalankan ulang desain dan simulasi. Kodenya sudah siap, jadi tinggal dijalankan.

### Tugas per fase

Fase bisa tumpang tindih: anggota yang belum menerima masukan dari fase sebelumnya menyiapkan skrip lebih dulu, lalu mengisi angkanya setelah data datang. **Angka di laporan dan desain hanya diambil dari data terukur.** Sesi alat mengikuti tabel *Akses Alat* di bawah.

#### Fase 1 — Kalibrasi & identifikasi (s.d. 6 Des; sesi alat 2–3 dan 5–6 Des)
| | Di alat | Di luar alat |
|---|---|---|
| **A** | Memimpin Task 1–3 sesuai `docs/panduan_kalibrasi.md`. **Perbaiki mekanik dulu** (titik berat di dalam batas aman, gesekan tidak berulang). Ulangi menu 2, menu 3 dengan penggaris, menu 4 dengan prosedur yang benar, menu 5 dengan cart diklem, menu 7–8 dengan lebih banyak uji lepas, dan menu 10. Foto label dan wiring. | Petakan deadzone dan kecepatan terhadap posisi dari data 29 Nov; pilih bentuk model cart; tetapkan field `P`; siapkan fitting dan validasinya di `identifikasi.m`. Jalankan `identifikasi` setelah setiap sesi. |
| **B** | Mengambil data dan mencatat | Turunkan persamaan energi swing-up dengan konvensi proyek; periksa rumus DLQR dan EMA di `rancang.m`; tanyakan maksud "overshoot at least 20%" ke dosen. |
| **C** | Memegang pemutus daya, merekam uji komponen | Pisahkan observer dari `rancang.m`; periksa rumus observer (W7a, W13) dan `matriks_loop.m`; pastikan observer memakai `u_model`. |

**Selesai jika:** Checkpoint 1 tercapai (tidak ada parameter `[ASUMSI]`, polaritas terkonfirmasi) dan ketiganya sudah mereview hasil identifikasi.

#### Fase 2 — Pemodelan & desain controller (6–8 Des; swing-up s.d. 11 Des)
| | Pekerjaan |
|---|---|
| **A** | Task 4 dengan parameter terukur: model nonlinear dengan model cart baru di `simulasi.m`, `model_linear.m` (tegak dan menggantung, ZOH), pole $s$/$z$, rank controllability/observability, respons open-loop. Cek model terhadap data validasi yang tidak ikut fitting. Tetapkan rentang `variasi.m` dari sebaran data. |
| **B** | Task 5 spesifikasi; Task 6 C1 (DLQR + EMA), serahkan $\mathbf{K}_d$ ke C secepatnya; Task 7A swing-up dan syarat tangkap. |
| **C** | Task 7 C2: $\mathbf{L}_d$, plot error estimasi konvergen meski $\hat{\mathbf{x}}(0)\neq\mathbf{x}(0)$, isi awal observer saat pindah dari swing-up (bersama B). Bukti analitik C1 dan C2: matriks loop orde-8 dan separation principle. |

**Selesai jika:** Checkpoint 2 tercapai ($\mathbf{K}_d$, $\mathbf{L}_d$ final, semua pole $|z|<1$, bukti analitik lengkap).

#### Fase 3 — Simulasi & perbandingan (8–12 Des; balancing sebelum sesi 9 Des)
| | Pekerjaan |
|---|---|
| **A** | Uji sanity simulator ($\mathbf{K}_d=0$ harus jatuh sesuai analisis open-loop); pastikan kuantisasi encoder dan deadzone di simulator sama dengan hasil identifikasi. |
| **B** | Task 9: skenario kemiringan awal, gangguan, dan noise untuk C1 dan C2; tabel metrik; simulasi swing-up C1 dan C2. Gambar ke `report/figures/simulasi/`. |
| **C** | Uji ketahanan C1, C2, dan swing-up pada semua variasi parameter (`variasi.m`); error estimasi observer dan pengaruh noise kuantisasi. |

**Selesai jika:** Checkpoint 3 tercapai: kedua controller lolos simulasi tanpa menyentuh batas rel, swing-up lolos semua variasi parameter.

#### Fase 4 — Eksperimen hardware & video (9–20 Des; sesi 9–10, 12–13, 16–17, 19–20 Des)
| | Tugas teknis | Laporan |
|---|---|---|
| **A** | Task 11: uji open-loop + gangguan, simpan CSV, rekam video bagian 1. Selama sesi: pantau mekanik dan daerah macet di ujung rel, ukur ulang jika ada yang berubah. | II.A dan I; draf V bagian open-loop (langsung dari CSV) |
| **B** | Tuning C1 di alat ($Q/R$, EMA) dan parameter swing-up; simulasi ulang setiap kali parameter berubah, agar simulasi dan firmware tetap sama. | II.B, III.A (C1 dan swing-up), III.B (simulasi); perbarui jika desain berubah |
| **C** | Awal fase: Task 10 (ekspor `parameter.h`, firmware `kendali`, `lab_kendali`, uji kering dengan motor mati: tanda, failsafe, estimasi observer). Lalu memimpin Task 12 (balancing C1 vs C2 + gangguan, angkat manual) lalu Task 12A (swing-up + balancing C1 dan C2). Tuning pole observer C2. Catat **semua** percobaan termasuk yang gagal; rekam video bagian 2 dan 3; hitung metrik eksperimen. | III.A (C2), III.B (bukti analitik), IV.B; draf V bagian eksperimen setiap selesai sesi |

**Selesai jika:** firmware lolos uji kering sebelum dipakai dengan motor, dan Checkpoint 4 tercapai: semua CSV dan video mentah lengkap paling lambat **20 Des**.

#### Fase 5 — Laporan, video & presentasi (20–24 Des)
| | Tugas teknis | Laporan |
|---|---|---|
| **A** | Diagram rangkaian final (Task 13); sebagai editor: gabungkan semua bagian di Overleaf, `\draftfalse` tanpa error, $\le 12$ halaman, cek setiap angka bisa ditelusuri ke file data. | V bagian identifikasi & open-loop final; membaca bagian C |
| **B** | Plot simulasi final dan tabel perbandingan C1 vs C2 (simulasi). | V bagian simulasi final; VI *Conclusion* + rekomendasi; abstrak; membaca bagian A |
| **C** | Flowchart final (Task 13); edit dan unggah video YouTube (Task 15), cek link di tab incognito. | V bagian eksperimen dan simulasi vs eksperimen final; membaca bagian B |
| **Semua** | Task 16: slide untuk bagian masing-masing, gladi bersih, cek akhir berkas pengumpulan. | |

**Selesai jika:** Checkpoint 5 tercapai dan semua berkas terkumpul sebelum **24 Des**.

## Akses Alat
Alat bisa dipakai **Rabu, Kamis, dan akhir pekan**. Jika rentang tanggal di atas tidak cocok, pekerjaan di alat mengikuti jadwal ini:

| Sesi | Target |
|---|---|
| 2-3 Des | Kalibrasi lengkap sesuai `docs/panduan_kalibrasi.md` |
| 5-6 Des | Ulangi data yang lemah, validasi model, dan mulai balancing jika semua syarat terpenuhi |
| 9-10 & 12-13 Des | Balancing C1 dan C2, lalu mulai swing-up |
| 16-17 & 19-20 Des | Swing-up + balancing, data akhir, dan video |

## Task List

### Phase 1: Audit Hardware & Kalibrasi dari Nol (s.d. 6 Des; sesi alat 2–3 & 5–6 Des)
- [ ] Task 1: Pengukuran ulang dimensi fisik, massa, rel aktual, dan spesifikasi encoder — **A**
- [ ] Task 2: Verifikasi wiring ESP32–L298N–12V–Encoder & uji polaritas dasar — **A**
- [ ] Task 3: Pengambilan data identifikasi motor ($v_{\max}, \tau$, deadzone) & bandul ($l, I$) yang bersih — **A**
- [ ] Checkpoint 1: Parameter fisik & model motor tervalidasi

### Phase 2: Pemodelan Matematis & Perancangan 2 Controller (6 – 8 Des; swing-up s.d. 11 Des)
- [ ] Task 4: Skrip pemodelan matematis (Nonlinear, Linearized, Discrete ZOH) & analisis Open-Loop — **A**
- [ ] Task 5: Penetapan Control Design Specifications berbasis batasan fisik aktual — **B**
- [ ] Task 6: Perancangan Controller 1 (DLQR tanpa state observer) — **B**
- [ ] Task 7: Perancangan Controller 2 (DLQR + Discrete State Observer / Kalman Filter) — **C** (termasuk bukti analitik C1 & C2)
- [ ] Task 7A: Perancangan swing-up untuk rel pendek & perpindahan mode ke C1/C2 — **B**
- [ ] Checkpoint 2: Kedua desain stabil di domain-$z$ & lulus cek controllability/observability

### Phase 3: Simulasi & Perbandingan Performa (8 – 12 Des)
- [ ] Task 8: Simulator nonlinear RK4 + emulasi perangkat keras ESP32 (kuantisasi, deadzone, saturasi) — **A plant, B C1/swing-up, C C2**
- [ ] Task 9: Eksekusi skenario uji & kompilasi metrik perbandingan Controller 1 vs Controller 2 — **B; uji ketahanan C**
- [ ] Checkpoint 3: Kedua controller lulus simulasi tanpa menyentuh batas rel aktual

### Phase 4: Implementasi Firmware ESP32, Pengujian Hardware & Video (9 – 20 Des)
- [ ] Task 10: Firmware ESP32 real-time (mode Open-Loop, Controller 1, Controller 2, failsafe, CSV logger) — **C**
- [ ] Task 11: Uji hardware Open-Loop + disturbance & rekam video bagian 1 — **A**
- [ ] Task 12: Uji hardware Closed-Loop (Controller 1 vs Controller 2) + disturbance, tuning, & rekam video bagian 2 — **C, tuning B**
- [ ] Task 12A: Uji hardware swing-up + balancing (C1 dan C2) & rekam video bagian 3 — **C, tuning B**
- [ ] Checkpoint 4: Swing-up + balancing berhasil di hardware pada kedua skema & seluruh data/video terkumpul

### Phase 5: Penulisan Laporan IEEE Overleaf, Video, & Presentasi (20 – 24 Des)
- [ ] Task 13: Pembuatan diagram rangkaian (Bab IV.a) dan flowchart program (Bab IV.b) — **A rangkaian, C flowchart**
- [ ] Task 14: Penggabungan & finalisasi laporan IEEE di Overleaf (Bab I–IV ditulis per bagian mulai Fase 4, Bab V–VI di Fase 5, maks 12 halaman) — **semua, per bagian; editor A**
- [ ] Task 15: Editing & upload video pengujian ke YouTube — **C**
- [ ] Task 16: Penyusunan slide presentasi lengkap & final check pengumpulan (maks 24 Des) — **semua**
- [ ] Checkpoint 5: Seluruh deliverable Tugas Besar siap dikumpulkan & dipresentasikan

## Risks and Mitigations
| Risk | Impact | Mitigation |
|---|---|---|
| Resolusi/PPR encoder tidak diketahui pasti dan menyebabkan skala posisi/sudut salah | High | Task 1 mengukur langsung jumlah count per putaran penuh (360 deg) dan per cm pergeseran rel secara empiris sebelum menulis model |
| Voltage drop L298N (~2 V) dan deadzone timing belt membuat model motor tidak akurat | High | Task 3 mengukur respons step berbeban pada beberapa tingkat duty dan melakukan uji ulang agar `v_max`, `tau`, $u_b$, dan $u_c$ mencerminkan kondisi nyata |
| Cart macet di ujung rel dan motor tidak bisa mengeluarkannya | High | Batas aman ditetapkan sebelum daerah berat (Task 1); mekanik diperbaiki lebih dulu; pengaman di kedua sisi memperhitungkan jarak berhenti |
| Rel terlalu pendek untuk swing-up | High | Task 7A memakai gerak posisi dengan prediksi fase, diuji terhadap variasi parameter sebelum dicoba di alat |
| Tanda motor/encoder salah (arah motor pada log lama terbalik) | High | Menu 1 dan 6 `lab_kalibrasi`, pengunci arah di firmware, dan pengecekan $c>0$ di MATLAB |
| Panjang rel terlalu pendek untuk menangkap kemiringan awal | High | Task 1 mengukur travel mekanik maksimum aktual dan Task 5 menetapkan batas kondisi awal serta margin aman (20% dari ujung rel) |
| Sensor noise / bounce pada interrupt quadrature 4x memicu gerak liar motor | High | Task 2 menguji pembacaan encoder saat motor aktif dan diam; Task 7 memanfaatkan observer (Controller 2) untuk meredam noise |
| Deadline 24 Desember berbenturan dengan UAS EL4031 (Minggu 16) | Med | Menjaga pekerjaan hardware selesai paling lambat 20 Desember agar 4 hari terakhir fokus ke laporan & video |

## Open Items (To Be Resolved in Phase 1)
- Nilai aktual panjang lintasan aman rel fisik ($x_{\min}, x_{\max}$).
- Nilai aktual PPR kedua encoder (Encoder A sudut dan Encoder B cart) serta konfirmasi apakah butuh resistor pull-up eksternal.
- Data aktual $v_{\max}$, $\tau$, serta deadzone duty $u_b$ dan $u_c$ dari catu daya 12 V + driver L298N.
- Posisi pusat massa $l$ dan momen inersia $I$ aktual batang pendulum (seragam vs ada beban ujung).
