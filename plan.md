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

## Architecture Decisions (Pipeline `.ino` + `.py` + `.m`)
Menggabungkan **ESP32 (`.ino`) + Python (`.py`) + MATLAB (`.m`)** dengan pembagian peran tegas:
1. **ESP32 (`.ino`) — Real-Time Execution & Raw Data Streaming:**
   - Menjalankan loop deterministik (100–200 Hz via `micros()` / timer), membaca quadrature encoder, menggerakkan driver L298N (`ENA/IN1/IN2`), serta mengirim baris data CSV mentah (`t_us, mode, countA, countB, x_m, phi_rad, u_pwm, ...`) lewat USB Serial.
   - Tidak melakukan *curve fitting* atau komputasi berat di ESP32 agar data tidak kehilangan sampel.
2. **Python (`.py` via `pyserial`) — Host Test Runner, Emergency Stop, & `.csv`/`.txt` Logger:**
   - Menjadi antarmuka CLI terstruktur untuk menjalankan uji komponen satu per satu (`ENC_A`, `ENC_B`, `MOTOR_DZ`, `MOTOR_STEP`, `PEND_SWING`) dan uji sistem terintegrasi (`OPEN_LOOP`, `CTRL1`, `CTRL2`).
   - Menyimpan seluruh stream serial secara deterministik ke file `.csv` / `.txt` berstempel waktu (memenuhi syarat data historis rubrik Poin 30), serta menyediakan tombol *emergency stop* cepat dari laptop.
3. **MATLAB (`.m`) — Empirical Identification, Analytical Proof, Control Design, & Simulation:**
   - Membaca file `.csv` hasil Python (`readtable`) untuk melakukan **regresi/curve-fitting akurat** (mencari kurva deadzone L298N, $v_{\max}$ & $\tau$ di berbagai tingkat duty, $T_{\text{swing}}$ & $I$, serta validasi faktor skala encoder).
   - Membuktikan kestabilan secara **analitik** dan **komputasi** (simulasi RK4 nonlinear + emulasi ESP32), lalu men-generate header parameter C++ (`firmware/kendali/parameter.h`) untuk `.ino` serta mem-plot overlay **Simulasi vs Eksperimen `.csv`** untuk laporan.
- **Engine Simulasi Utama:** Menggunakan **MATLAB Script (`.m`)** dengan solver RK4 untuk plant nonlinear kontinu dan emulasi diskrit $T_s$ agar konsisten 1:1 dengan loop diskrit ESP32. Simulink opsional jika waktu tersisa.
- **Variabel Input Kontrol ($u$):** Menggunakan **Normalized Signed Duty Cycle $u \in [-1, +1]$** di seluruh pemodelan, MATLAB, Python logger, dan hukum kontrol ESP32. Konversi ke integer PWM timer (`0..PWM_MAX`) + pin arah `IN1/IN2` dilakukan tepat di lapisan aktuator setelah kompensasi deadzone dan saturasi, sehingga model & gain $\mathbf{K}_d$ independen terhadap perubahan resolusi PWM ESP32 (8/10/12-bit) dan terhindar dari pengondisian numerik ekstrem.
- **Konvensi & Unit Tunggal:** Seluruh kode MATLAB dan firmware ESP32 memakai satuan SI (meter, radian, detik) dengan referensi tengah rel aktual $x_{\text{ref}} = (x_{\min}+x_{\max})/2$ dan konvensi sudut **$\theta=0$ menggantung, $\theta=\pm\pi$ tegak**. Di dekat posisi tegak, $\phi=\mathrm{wrap}(\theta-\pi)$. $\theta$ positif jika ujung bawah batang yang menggantung didorong ke arah $+x$; tandanya **diuji di alat**, lalu dicek lagi dari data ($c>0$). Detail: `docs/panduan_kalibrasi.md`.
- **Mode kendali:** `IDLE -> SWING-UP -> BALANCE (C1/C2)`, dengan `FAULT` dari semua mode aktif. C1 dan C2 memakai swing-up yang sama agar perbandingannya adil. Mode angkat manual tetap ada untuk pengujian dan cadangan.
- **Kompensasi deadzone:** bedakan input saat mulai bergerak ($u_b$) dan saat sudah bergerak ($u_c$). Semua deadzone dinyatakan sebagai **duty** ($u_b$, $u_c\in[0,1]$), bukan nilai PWM, agar model dan laporan tidak bergantung pada resolusi PWM. Deadzone tetap bergantung pada frekuensi PWM, catu daya, dan driver; firmware kendali menolak kompilasi jika frekuensi/resolusi PWM berbeda dari kalibrasi. Observer memakai `u_model` (input setelah deadzone diperhitungkan). Kompensasi berdasarkan posisi hanya dipakai jika terbukti dari data.
- **Alur Paralel Implementasi & Laporan Overleaf:** Penulisan laporan IEEE di Overleaf dikerjakan **paralel sejak Fase 1** (Bab I, penurunan simbolik Bab II.a, dan Circuit Design Bab IV.a dibuat bersamaan dengan kalibrasi hardware), lalu diisi data empiris, simulasi, dan eksperimen secara bertahap di setiap fase.

## Team Division (3 Orang, 25 Nov – 24 Des 2026)
- **Minggu 1 (25 Nov – 1 Des) — Fase 1 (Hardware & Kalibrasi):** Semua bersama-sama di lab memverifikasi mekanik, encoder, L298N, dan mengambil data identifikasi bersih.
- **Minggu 2 (2 – 8 Des) — Fase 2 (Modeling & Control Design):**
  - Anggota A: Penurunan model matematis (nonlinear, linear, diskrit) & skrip analisis open-loop + controllability/observability.
  - Anggota B: Desain Controller 1 (DLQR/Pole Placement) & Controller 2 (Observer/Kalman Filter) di MATLAB.
  - Anggota C: Penyusunan template LaTeX IEEE di Overleaf + menggambar Circuit Design awal (Bab IV.a) & kerangka Bab I–II.
- **Minggu 2–3 (9 – 15 Des) — Fase 3 (Simulasi & Persiapan Firmware):**
  - Anggota A & B: Simulasi perbandingan nonlinear RK4 & ekstraksi grafik/tabel metrik.
  - Anggota C: Penulisan firmware ESP32 baru + logger Python/Serial + Flowchart Program (Bab IV.b).
- **Minggu 3 (15 – 20 Des) — Fase 4 (Eksperimen Hardware & Video):**
  - Semua: Pengujian open-loop + disturbance, closed-loop Controller 1 vs Controller 2 + disturbance, fine-tuning di alat, logging CSV, dan perekaman video.
- **Minggu 4 (20 – 24 Des) — Fase 5 (Analisis, Laporan IEEE, & Submisi):**
  - Anggota A & B: Plot perbandingan simulasi vs eksperimen & penulisan Bab V–VI.
  - Anggota C: Finalisasi editing video YouTube, kompilasi penuh LaTeX (maks 12 halaman), dan pengecekan kualitas akhir.

## Akses Alat
Alat bisa dipakai **Rabu, Kamis, dan akhir pekan**. Jika rentang tanggal di atas tidak cocok, pekerjaan di alat mengikuti jadwal ini:

| Sesi | Target |
|---|---|
| 2-3 Des | Kalibrasi lengkap sesuai `docs/panduan_kalibrasi.md` |
| 5-6 Des | Ulangi data yang lemah, validasi model, dan mulai balancing jika semua syarat terpenuhi |
| 9-10 & 12-13 Des | Balancing C1 dan C2, lalu mulai swing-up |
| 16-17 & 19-20 Des | Swing-up + balancing, data akhir, dan video |

## Task List

### Phase 1: Audit Hardware & Kalibrasi dari Nol (25 Nov – 1 Des)
- [ ] Task 1: Pengukuran ulang dimensi fisik, massa, rel aktual, dan spesifikasi encoder
- [ ] Task 2: Verifikasi wiring ESP32–L298N–12V–Encoder & uji polaritas dasar
- [ ] Task 3: Pengambilan data identifikasi motor ($v_{\max}, \tau$, deadzone) & bandul ($l, I$) yang bersih
- [ ] Checkpoint 1: Parameter fisik & model motor tervalidasi

### Phase 2: Pemodelan Matematis & Perancangan 2 Controller (2 – 8 Des)
- [ ] Task 4: Skrip pemodelan matematis (Nonlinear, Linearized, Discrete ZOH) & analisis Open-Loop
- [ ] Task 5: Penetapan Control Design Specifications berbasis batasan fisik aktual
- [ ] Task 6: Perancangan Controller 1 (DLQR tanpa state observer)
- [ ] Task 7: Perancangan Controller 2 (DLQR + Discrete State Observer / Kalman Filter)
- [ ] Task 7A: Perancangan swing-up untuk rel pendek & perpindahan mode ke C1/C2
- [ ] Checkpoint 2: Kedua desain stabil di domain-$z$ & lulus cek controllability/observability

### Phase 3: Simulasi & Perbandingan Performa (9 – 15 Des)
- [ ] Task 8: Simulator nonlinear RK4 + emulasi perangkat keras ESP32 (kuantisasi, deadzone, saturasi)
- [ ] Task 9: Eksekusi skenario uji & kompilasi metrik perbandingan Controller 1 vs Controller 2
- [ ] Checkpoint 3: Kedua controller lulus simulasi tanpa menyentuh batas rel aktual

### Phase 4: Implementasi Firmware ESP32, Pengujian Hardware & Video (15 – 20 Des)
- [ ] Task 10: Firmware ESP32 real-time (mode Open-Loop, Controller 1, Controller 2, failsafe, CSV logger)
- [ ] Task 11: Uji hardware Open-Loop + disturbance & rekam video bagian 1
- [ ] Task 12: Uji hardware Closed-Loop (Controller 1 vs Controller 2) + disturbance, tuning, & rekam video bagian 2
- [ ] Task 12A: Uji hardware swing-up + balancing (C1 dan C2) & rekam video bagian 3
- [ ] Checkpoint 4: Swing-up + balancing berhasil di hardware pada kedua skema & seluruh data/video terkumpul

### Phase 5: Penulisan Laporan IEEE Overleaf, Video, & Presentasi (20 – 24 Des)
- [ ] Task 13: Pembuatan diagram rangkaian (Bab IV.a) dan flowchart program (Bab IV.b)
- [ ] Task 14: Penulisan laporan IEEE Conference Bahasa Inggris di Overleaf (Bab I–VI, maks 12 halaman)
- [ ] Task 15: Editing & upload video pengujian ke YouTube
- [ ] Task 16: Penyusunan slide presentasi lengkap & final check pengumpulan (maks 24 Des)
- [ ] Checkpoint 5: Seluruh deliverable Tugas Besar siap dikumpulkan & dipresentasikan

## Risks and Mitigations
| Risk | Impact | Mitigation |
|---|---|---|
| Resolusi/PPR encoder tidak diketahui pasti dan menyebabkan skala posisi/sudut salah | High | Task 1 mengukur langsung jumlah count per putaran penuh (360 deg) dan per cm pergeseran rel secara empiris sebelum menulis model |
| Voltage drop L298N (~2 V) dan deadzone timing belt membuat model motor tidak akurat | High | Task 3 mengukur respons step berbeban pada beberapa tingkat duty dan melakukan uji ulang agar `v_max`, `tau`, $u_b$, dan $u_c$ mencerminkan kondisi nyata |
| Cart macet di ujung rel dan motor tidak bisa mengeluarkannya | High | Batas aman ditetapkan sebelum daerah berat (Task 1); mekanik diperbaiki lebih dulu; pengaman di kedua sisi memperhitungkan jarak berhenti |
| Rel terlalu pendek untuk swing-up | High | Task 7A memakai gerak posisi dengan prediksi fase, diuji terhadap variasi parameter sebelum dicoba di alat |
| Tanda motor/encoder salah (arah motor pada log lama terbalik) | High | Menu 1 dan 6 `lab.py`, pengunci arah di firmware, dan pengecekan $c>0$ di MATLAB |
| Panjang rel terlalu pendek untuk menangkap kemiringan awal | High | Task 1 mengukur travel mekanik maksimum aktual dan Task 5 menetapkan batas kondisi awal serta margin aman (20% dari ujung rel) |
| Sensor noise / bounce pada interrupt quadrature 4x memicu gerak liar motor | High | Task 2 menguji pembacaan encoder saat motor aktif dan diam; Task 7 memanfaatkan observer (Controller 2) untuk meredam noise |
| Deadline 24 Desember berbenturan dengan UAS EL4031 (Minggu 16) | Med | Menjaga pekerjaan hardware selesai paling lambat 20 Desember agar 4 hari terakhir fokus ke laporan & video |

## Open Items (To Be Resolved in Phase 1)
- Nilai aktual panjang lintasan aman rel fisik ($x_{\min}, x_{\max}$).
- Nilai aktual PPR kedua encoder (Encoder A sudut dan Encoder B cart) serta konfirmasi apakah butuh resistor pull-up eksternal.
- Data aktual $v_{\max}$, $\tau$, serta deadzone duty $u_b$ dan $u_c$ dari catu daya 12 V + driver L298N.
- Posisi pusat massa $l$ dan momen inersia $I$ aktual batang pendulum (seragam vs ada beban ujung).
