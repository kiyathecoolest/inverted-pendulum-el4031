# Task Checklist: EL4031 Inverted Pendulum Tubes

> **Target akhir:** swing-up dari $\theta=0$, lalu balancing di $\theta=\pm\pi$.
> **Cara mencari semua nilai:** `docs/panduan_kalibrasi.md`. **Akses alat:** Rabu, Kamis, dan akhir pekan.
> Log lama `kalibrasi.txt` (disimpan di luar repo) hanya referensi, bukan nilai desain.

## Phase 1: Audit Hardware & Kalibrasi dari Nol (s.d. 6 Des; sesi alat 2–3 & 5–6 Des)

### Task 1: Pengukuran ulang dimensi fisik, massa, rel aktual, dan spesifikasi encoder
**Description:** Mengukur seluruh besaran mekanik dasar secara langsung tanpa mengandalkan angka lama yang saling bertentangan di repositori sebelumnya.
**Acceptance criteria:**
- [ ] Panjang rel total fisik dan rentang aman gerak cart ($x_{\min}, x_{\max}$) terukur dengan penggaris/kaliper (dalam cm/m).
- [ ] Massa cart + efektif sabuk ($M$), massa batang pendulum ($m$), panjang batang ($L$), dan titik pusat massa ($l$ dengan uji keseimbangan jari/pisau) tertimbang/terukur dan disimpan lewat `lab_kalibrasi` menu 11 (wajib untuk model dua arah, lihat `docs/model_dinamika.md`).
- [ ] Jumlah pulsa per 1 putaran penuh (360 deg) Encoder A dan jumlah pulsa per jarak tempuh terukur (misal 10 cm) Encoder B tercatat dalam mode pembacaan yang konsisten (1x vs 4x).
**Verification:**
- [ ] Menu 1–4 `lab_kalibrasi` selesai: tanda encoder, rel, skala cart (sisa maks $\le$ 1 mm), dan skala sudut.
- [ ] Batas aman berada di daerah yang ringan; penyebab cart macet di ujung sudah diperiksa.
- [ ] Manual check: Menggeser cart manual sejauh 10 cm dan memutar pendulum tepat 1 putaran penuh menghasilkan pembacaan Serial yang cocok dengan penggaris/busur (error < 2%).
**Dependencies:** None
**Files likely touched:**
- `hardware/` (foto, wiring, datasheet, dan lembar ukur)
**Estimated scope:** Small (1 file + pengukuran lab)

---

### Task 2: Verifikasi wiring & uji komponen elektronika individual (`.ino` + `.py` logger)
**Description:** Memastikan koneksi pin (ESP32–L298N–12V–Encoder A & B), common ground, dan menguji **masing-masing komponen elektronika secara terpisah** (syarat rubrik Implementasi Hardware poin 30) dengan penyimpanan log `.csv` via MATLAB (`lab_kalibrasi.m`).
**Acceptance criteria:**
- [ ] Tabel pinout terverifikasi sesuai wiring aktual (`ENA`, `IN1`, `IN2`, `ENCA1/2`, `ENCB1/2`, supply 12 V, GND bersama).
- [ ] Uji individual Encoder A (sudut), Encoder B (cart), dan Motor DC + L298N berhasil dijalankan serta log pengujian masing-masing komponen tersimpan sebagai `.csv`.
- [ ] Tegangan sinyal encoder $\le$ 3,3 V sebelum disambungkan ke ESP32, dan tipe outputnya tercatat.
- [ ] Duty positif secara konsisten menggerakkan cart ke arah $+x$ (dari A ke B), dan mendorong ujung bawah batang ke arah $+x$ menaikkan $\theta$ tanpa *missed counts* atau *noise* saat motor menyala.
**Verification:**
- [ ] Manual check: Mengembalikan cart ke titik nol setelah beberapa kali maju-mundur menghasilkan bacaan encoder kembali ke $0 \pm 2$ count; file `.csv` hasil logger MATLAB valid dan terbaca di MATLAB.
**Dependencies:** Task 1
**Files likely touched:**
- `firmware/kalibrasi/kalibrasi.ino`
- `matlab/lab_kalibrasi.m` (menu 1, 6, 10)
**Estimated scope:** Small (2 files)

---

### Task 3: Pengambilan data identifikasi motor & bandul (`.ino` -> `.py` CSV -> `.m` curve-fit)
**Description:** Mengambil data mentah berkecepatan tinggi melalui `.ino` + `.py` logger lalu memprosesnya dengan *curve-fitting* di MATLAB untuk mendapatkan parameter aktual (deadzone duty $u_b$ dan $u_c$, `v_max`, `tau`, `l`, `I`, serta gesekan redaman ayun $b_\theta$) tanpa mengandalkan estimasi kasar di ESP32.
**Acceptance criteria:**
- [ ] Deadzone duty maju dan mundur terukur di beberapa percobaan (termasuk memetakan hubungan duty vs kecepatan tunak untuk melihat efek *voltage drop* L298N).
- [ ] Kurva step motor pada minimal 3 tingkat duty di atas $u_b$ tersimpan ke `.csv` dan di-fit di MATLAB ke model orde-1 $\frac{K_u}{\tau s + 1}$ dengan residual/R² yang tercatat (untuk justifikasi empiris di laporan).
- [ ] Uji ayun bebas (5 ulangan, 10°–15°, **cart diklem**) tersimpan ke `.csv`; $\omega$, redaman, dan periode tiap siklus dihitung di MATLAB. $I$ dan $l$ hanya diperlukan jika memakai model dua arah.
- [ ] $u_b$ (mulai bergerak) dan $u_c$ (saat bergerak) dibedakan; pengaruh posisi diuji dengan data.
- [ ] Jarak berhenti (direm) dan gesekan (dilepas) terukur.
- [ ] $c$ dari data gerak bernilai positif dan selisihnya dari $\omega^2/g$ $\le$ 10%.
- [ ] Setiap duty dan arah punya data validasi yang tidak ikut fitting.
**Verification:**
- [ ] Plot MATLAB terhadap data `.csv` uji step motor & ayun bandul menunjukkan kesesuaian kurva model vs data empiris.
**Dependencies:** Task 2
**Files likely touched:**
- `firmware/kalibrasi/kalibrasi.ino`
- `matlab/lab_kalibrasi.m` (menu 5, 7, 8, 9)
- `matlab/identifikasi.m`
- `data/<sesi>/`
**Estimated scope:** Medium (3 scripts + CSV logs)

---

### Checkpoint 1: Setelah Tasks 1–3
- [ ] Seluruh parameter mekanik, sensor, dan aktuator aktual terisi tanpa satu pun nilai `[ASUMSI]` yang belum teruji.
- [ ] Polaritas motor & encoder terkonfirmasi 100% sesuai FBD.
- [ ] Review hasil identifikasi bertiga sebelum masuk tahap pemodelan.

---

## Phase 2: Pemodelan Matematis & Perancangan 2 Controller (6 – 8 Des; swing-up s.d. 11 Des)

### Task 4: Skrip pemodelan matematis (Nonlinear, Linearized, Discrete ZOH) & analisis Open-Loop
**Description:** Membangun skrip MATLAB baru yang mendefinisikan model nonlinear, linearisasi di $\theta = \pi$, representasi state-space & transfer function, serta diskretisasi ZOH pada $T_s$ (5 ms atau 10 ms sesuai dinamika $\tau_{\text{fall}}$), lalu menguji sifat open-loop sesuai W2–W5a & W9–W10.
**Acceptance criteria:**
- [ ] Model nonlinear berlaku untuk semua sudut ($\theta=0$ bawah, $\pm\pi$ tegak), lalu dilinearisasi di posisi tegak dengan $\phi=\mathrm{wrap}(\theta-\pi)$.
- [ ] Model nonlinear $\dot{\mathbf{x}} = f(\mathbf{x}, u)$ dan matriks linear $(\mathbf{A}, \mathbf{B}, \mathbf{C}, \mathbf{D})$ serta diskrit $(\mathbf{A}_d, \mathbf{B}_d, \mathbf{C}_d, \mathbf{D}_d)$ terdefinisi bersih.
- [ ] `rank(ctrb(A,B)) == 4` dan `rank(obsv(A,C)) == 4` (dan berlaku juga untuk $(\mathbf{A}_d, \mathbf{B}_d, \mathbf{C}_d)$).
- [ ] Lokasi pole open-loop (s-plane & z-plane), *doubling time*, dan grafik respon open-loop tersimpan rapi.
**Verification:**
- [ ] Menjalankan skrip MATLAB tanpa error dan menghasilkan nilai numerik eigen/rank serta plot open-loop.
**Dependencies:** Checkpoint 1
**Files likely touched:**
- `matlab/plant_model.m`
- `matlab/open_loop_analysis.m`
**Estimated scope:** Small (2 files)

---

### Task 5: Penetapan Control Design Specifications berbasis batasan fisik aktual
**Description:** Menetapkan spesifikasi desain kuantitatif untuk Bab II.b laporan berdasarkan kemampuan motor aktual ($v_{\max}, \tau$) dan panjang rel aktual ($x_{\min}, x_{\max}$).
**Acceptance criteria:**
- [ ] Spesifikasi target tertulis eksplisit untuk: batas simpangan rel ($|x - x_{\text{ref}}| < x_{\text{limit}}$), *settling time* ($t_s$), batas sudut puncak ($|\phi|_{\max}$), *steady-state error* ($e_{ss}$), dan batas saturasi aktuator (duty $u \in [-u_{\text{teruji}}, u_{\text{teruji}}]$).
- [ ] Setiap angka spesifikasi disertai justifikasi fisis (misal terkait pole open-loop RHP dan tegangan L298N).
**Verification:**
- [ ] Disepakati oleh seluruh anggota tim dan konsisten dengan hasil Task 4.
**Dependencies:** Task 4
**Files likely touched:**
- `docs/design_specs.md`
**Estimated scope:** XS (1 file)

---

### Task 6: Perancangan Controller 1 (DLQR tanpa State Observer)
**Description:** Merancang kontroler diskrit full-state feedback (DLQR dengan pembobotan Bryson's Rule) yang diimplementasikan bersama diferensiasi numerik terfilter (EMA) sebagai pembanding baseline tanpa observer.
**Acceptance criteria:**
- [ ] Matriks bobot $\mathbf{Q}, R$ dan gain $\mathbf{K}_d$ terhitung dengan `dlqr(Ad, Bd, Q, R)`.
- [ ] Seluruh pole closed-loop $(\mathbf{A}_d - \mathbf{B}_d\mathbf{K}_d)$ berada di dalam *unit circle* ($|z| < 1$) dan memenuhi estimasi batas rel.
- [ ] Matriks **lengkap** plant + turunan numerik + EMA (+ delay jika ada) juga stabil.
**Verification:**
- [ ] Uji respons linear diskrit (`dlsim` / loop diskrit) di MATLAB menunjukkan stabilitas & sinyal kontrol tidak terus-menerus jenuh.
**Dependencies:** Task 4, Task 5
**Files likely touched:**
- `matlab/design_controllers.m`
**Estimated scope:** Small (1 file)

---

### Task 7: Perancangan Controller 2 (DLQR + Discrete State Observer / Kalman Filter)
**Description:** Merancang Discrete Full-Order Prediction Observer ($\hat{\mathbf{x}}(k+1) = (\mathbf{A}_d - \mathbf{L}_d\mathbf{C}_d)\hat{\mathbf{x}}(k) + \mathbf{B}_d u(k) + \mathbf{L}_d \mathbf{y}(k)$) sesuai W13 (atau steady-state Kalman Filter) untuk mengestimasi keempat state dari pengukuran posisi $\mathbf{y}=[x,\phi]^T$.
**Acceptance criteria:**
- [ ] Gain observer $\mathbf{L}_d$ terhitung (pole placement di $z$-plane dengan `place(Ad',Cd',p)'`, karena `acker` tidak mendukung 2 output, atau `kalman`/`dlqe` dengan matriks kovariansi noise kuantisasi encoder).
- [ ] Seluruh pole observer $(\mathbf{A}_d - \mathbf{L}_d\mathbf{C}_d)$ berada di dalam *unit circle* ($2\text{--}4\times$ lebih cepat daripada pole controller, dengan memperhatikan kompromi noise encoder sesuai W13 slide 9).
- [ ] Observer memakai `u_model` setelah saturasi dan kompensasi deadzone.
- [ ] *Separation principle* terverifikasi pada matriks sistem gabungan orde-8.
**Verification:**
- [ ] Plot error estimasi $\mathbf{x} - \hat{\mathbf{x}}$ pada MATLAB konvergen menuju nol meskipun inisialisasi $\hat{\mathbf{x}}(0) \neq \mathbf{x}(0)$ dan terdapat noise kuantisasi encoder.
**Dependencies:** Task 6
**Files likely touched:**
- `matlab/design_controllers.m`
**Estimated scope:** Small (1 file)

---

### Task 7A: Perancangan Swing-Up dan Perpindahan Mode
**Description:** Merancang swing-up dari $\theta=0$ ke sekitar $\pm\pi$ di dalam batas rel, lalu menangkap batang dengan C1 atau C2. C1 dan C2 memakai parameter swing-up yang sama.
**Acceptance criteria:**
- [x] Penurunan energi dan arah gerak cart untuk menambah energi ditulis dengan konvensi $\theta$ proyek (`docs/model_dinamika.md` §5; hukum dua arah dengan kompensasi reaksi batang dan zona luncur, 5 Des 2026).
- [ ] Syarat tangkap memakai $\phi$, $\dot\phi$, kecepatan cart, dan posisi cart. Observer diisi dengan state terukur sebelum pindah ke C2.
- [ ] Simulasi dengan **parameter terukur** berhasil untuk C1 dan C2, termasuk pada semua variasi parameter.
**Verification:**
- [ ] `simulasi_swingup` tidak menyentuh batas rel dan menjaga batang tegak setelah ditangkap.
**Dependencies:** Checkpoint 1, Task 6, Task 7
**Files likely touched:**
- `matlab/simulasi_swingup.m`, `matlab/+pendulum/swingup.m`, `firmware/kendali/inti.h`
**Estimated scope:** Medium (3 file)

---

### Checkpoint 2: Setelah Tasks 4–7A
- [ ] Pembuktian kestabilan **analitik** (polinomial karakteristik, nilai eigen $|z|<1$, rank controllability/observability, Separation Principle) dan **komputasi** awal terverifikasi (syarat rubrik Perancangan Pengendali poin 20).
- [ ] Kedua desain controller (`K_d` dan `L_d`) sudah menghasilkan matriks konstanta numerik final.
- [ ] Review pole location ($z$-plane) & kestabilan gabungan bersama tim.

---

## Phase 3: Simulasi & Perbandingan Performa (8 – 12 Des)

### Task 8: Simulator nonlinear RK4 + emulasi perangkat keras ESP32
**Description:** Membangun simulator plant nonlinear penuh (tanpa aproksimasi sudut kecil) diintegrasikan dengan RK4 dan emulasi perilaku mikrokontroler ($T_s$, kuantisasi encoder, deadzone motor L298N, saturasi duty, delay komputasi 1 sampel).
**Acceptance criteria:**
- [ ] Satu fungsi simulator mendukung mode Controller 1 (diferensiasi + EMA) dan Controller 2 (observer dengan `u_applied` pasca-saturasi).
- [ ] Memodelkan secara akurat kuantisasi pulsa encoder aktual (dari Task 1) dan deadzone motor aktual (dari Task 3).
**Verification:**
- [ ] Uji sanity check: dengan `K_d = 0` pada kondisi miring awal, simulator nonlinear mereproduksi jatuhnya pendulum sesuai analisis open-loop.
**Dependencies:** Checkpoint 2
**Files likely touched:**
- `matlab/simulate_comparison.m`
**Estimated scope:** Small (1 file)

---

### Task 9: Eksekusi skenario uji & kompilasi metrik perbandingan Controller 1 vs Controller 2
**Description:** Menjalankan skenario uji terstandar pada simulasi untuk membandingkan Controller 1 dan Controller 2 secara kuantitatif (settling time, overshoot/deviasi sudut puncak, deviasi posisi rel, steady-state error, RMS duty).
**Acceptance criteria:**
- [ ] Minimal 3 skenario berjalan sukses: (1) kemiringan awal $\phi_0$, (2) gangguan sentilan/impuls di $t > 0$, (3) kondisi noise kuantisasi / ketidakpastian parameter.
- [ ] Grafik perbandingan respon waktu ($\phi(t), x(t), u(t)$) dan tabel metrik perbandingan tersimpan otomatis sebagai gambar beresolusi tinggi (`.png`/`.pdf`) untuk laporan Overleaf.
**Verification:**
- [ ] Kedua controller mempertahankan $x(t)$ tetap di dalam batas aman rel pada skenario nominal.
**Dependencies:** Task 8
**Files likely touched:**
- `matlab/simulate_comparison.m`
- `report/figures/simulasi/`
**Estimated scope:** Small (2 files)

---

### Checkpoint 3: Setelah Tasks 8–9
- [ ] Grafik dan angka perbandingan simulasi sudah siap untuk masuk ke Bab III.b & Bab V laporan.
- [ ] Nilai gain `K_d`, `Ad`, `Bd`, `Cd`, `L_d`, deadzone duty, dan parameter skala sensor siap diekspor ke firmware ESP32.

---

## Phase 4: Implementasi Firmware ESP32, Pengujian Hardware & Video (9 – 20 Des)

### Task 10: Firmware ESP32 real-time (Open-Loop, Controller 1, Controller 2, Failsafe, CSV Logger)
**Description:** Menulis ulang firmware ESP32 dengan eksekusi loop deterministik (frekuensi $1/T_s$), mendukung pemilihan mode via Serial (open-loop, balancing dengan angkat manual, dan swing-up + balancing; dua mode terakhir tersedia untuk Controller 1 dan Controller 2 + Observer), kompensasi deadzone, *anti-jitter*, dan pengaman batas rel/sudut.
**Acceptance criteria:**
- [ ] Firmware berhasil dikompilasi dan diunggah ke ESP32 tanpa error.
- [ ] Loop sampling deterministik dengan pemantauan jitter (`dt_us`).
- [ ] `parameter.h` dibuat oleh `ekspor_parameter.m` dari data alat (tidak diisi manual), dan ID-nya cocok di `lab_kendali`.
- [ ] Tersedia menu MATLAB (`matlab/lab_kendali.m`, dengan grafik real-time) untuk menyimpan CSV berstempel waktu (mode, pengukuran, estimasi, energi, `um`, `um_eff`, duty, dan `dt_us`) secara real-time tanpa membuat loop kontrol melambat.
**Verification:**
- [ ] Uji kering: batang miring ke +x ($\phi<0$) menghasilkan duty positif, dan sebaliknya. Ikuti `docs/panduan_kendali.md`.
- [ ] Uji kering (motor off / catu 12V dilepas): menggerakkan cart & pendulum dengan tangan menunjukkan perubahan state dan estimasi observer yang wajar pada Serial/CSV logger, serta failsafe aktif saat melewati batas rel atau sudut.
**Dependencies:** Checkpoint 3
**Files likely touched:**
- `firmware/kendali/kendali.ino`, `inti.h`, `parameter.h` (kerangka sudah dibuat, belum diuji di alat)
- `matlab/lab_kendali.m`
- `matlab/ekspor_parameter.m`
**Estimated scope:** Medium (5 files)

---

### Task 11: Uji hardware Open-Loop + disturbance & rekam video bagian 1
**Description:** Menguji sistem fisik tanpa kontroler (open-loop) saat diberi gangguan/sentilan dan gangguan pulsa duty kecil untuk membuktikan ketidakstabilan alami plant serta merekam video & data log CSV.
**Acceptance criteria:**
- [ ] Video memperlihatkan dengan jelas kondisi alat, posisi awal, gangguan yang diberikan secara open-loop, dan respon jatuh/divergen pendulum (aman tanpa merusak alat).
- [ ] Data CSV pengujian open-loop tersimpan untuk dibandingkan di Bab V laporan.
**Verification:**
- [ ] Rekaman video jelas terlihat alat + gerakan pendulum, file CSV valid dan dapat di-plot di MATLAB.
**Dependencies:** Task 10
**Files likely touched:**
- `data/<sesi>/kendali/openloop_*.csv`
**Estimated scope:** Small (1 data file + video)

---

### Task 12: Uji hardware Closed-Loop (Controller 1 vs Controller 2) + disturbance & rekam video bagian 2
**Description:** Melakukan pengujian fisik dan *fine-tuning* (kompensasi deadzone duty, filter EMA, bobot $Q/R$, atau pole observer $\mathbf{L}_d$) pada kedua skema controller hingga pendulum stabil berdiri di tengah rel dan mampu menahan gangguan sentilan, lalu merekam log CSV dan video YouTube bagian 2.
**Acceptance criteria:**
- [ ] **Controller 1** dan **Controller 2** keduanya berhasil menjaga pendulum tetap tegak dan menahan cart dalam batas aman rel.
- [ ] Keduanya diuji dengan gangguan fisik (sentilan pada batang atau gangguan dorongan ringan) dan tercatat respon pemulihannya di file CSV.
- [ ] Video closed-loop + disturbance untuk Controller 1 dan Controller 2 terekam jelas (termasuk tampilan serial plotter/monitor jika memungkinkan).
**Verification:**
- [ ] Plot MATLAB dari log `balance_C1_*.csv` dan `balance_C2_*.csv` menunjukkan pendulum kembali ke sekitar $180^\circ$ ($\phi \approx 0$) dan cart bertahan di dalam rel serta dapat dihitung metrik eksperimennya ($t_s$, deviasi maksimum, usaha duty/RMS duty).
**Dependencies:** Task 11
**Files likely touched:**
- `data/<sesi>/kendali/balance_C1_*.csv`
- `data/<sesi>/kendali/balance_C2_*.csv`
- `matlab/plot_experiment_vs_sim.m`
**Estimated scope:** Medium (3 files + video)

---

### Task 12A: Uji hardware Swing-Up + Balancing & rekam video bagian 3
**Description:** Menguji swing-up dari posisi menggantung sampai balancing dengan C1 dan C2, setelah balancing dengan angkat manual berhasil.
**Acceptance criteria:**
- [ ] Balancing C1 dan C2 sudah berhasil dengan angkat manual (Task 12).
- [ ] Energi dan gerak cart dinaikkan bertahap tanpa melewati batas aman atau masuk ke daerah macet.
- [ ] C1 dan C2 diuji beberapa kali; **semua** percobaan, termasuk yang gagal, masuk ke tingkat keberhasilan.
**Verification:**
- [ ] CSV mencatat mode, $x$, $\theta$, energi, duty, `u_model`, estimasi, dan alasan fault; video menunjukkan gerakan dari bawah sampai tegak.
**Dependencies:** Task 7A, Task 12
**Files likely touched:**
- `firmware/kendali/` (hasil ekspor terbaru)
- `data/<sesi>/kendali/swingup_*.csv`
**Estimated scope:** Medium (firmware + data + video)

---

### Checkpoint 4: Setelah Tasks 10–12A
- [ ] Seluruh data eksperimen (open-loop, Controller 1, Controller 2, swing-up + balancing) dan rekaman video mentah selesai paling lambat **20 Desember 2026**.
- [ ] Seluruh plot perbandingan Simulasi vs Eksperimen sudah tergenerate.

---

## Phase 5: Penulisan Laporan IEEE Overleaf, Video, & Presentasi (20 – 24 Des)

### Task 13: Pembuatan diagram rangkaian (Bab IV.a) dan flowchart program (Bab IV.b)
**Description:** Membuat diagram skematik wiring hardware aktual (ESP32, L298N, Motor DC, 2 Encoder, Power Supply 12 V + step-down/USB) dan flowchart alur program kendali embedded untuk Bab IV laporan.
**Acceptance criteria:**
- [ ] Diagram rangkaian jelas menampilkan seluruh nomor pin aktual, jalur power 12 V, jalur logika/PWM, dan common ground.
- [ ] Flowchart program menggambarkan inisialisasi, timer loop $T_s$, pembacaan encoder, pemilihan controller/observer, kompensasi deadzone, dan failsafe.
**Verification:**
- [ ] Gambar diagram diekspor resolusi tinggi (PDF/PNG) dan terbaca jelas pada kolom ganda format IEEE.
**Dependencies:** Task 10
**Files likely touched:**
- `report/figures/diagram/circuit_diagram.pdf`
- `report/figures/diagram/flowchart.pdf`
**Estimated scope:** Small (2 files)

---

### Task 14: Penggabungan & finalisasi laporan IEEE Conference Bahasa Inggris di Overleaf (Bab I–VI)
**Pembagian penulisan (lihat `plan.md`, Team Division):** A menulis I, II.A, IV.A, dan bagian V tentang identifikasi & open-loop. B menulis abstrak, II.B, III.A bagian C1 & swing-up, III.B bagian simulasi, bagian V tentang simulasi, dan VI. C menulis III.A bagian C2 (observer), III.B bagian bukti analitik, IV.B, dan bagian V tentang eksperimen closed-loop & swing-up. Bab I–IV ditulis mulai Fase 4 dan Bab V–VI di Fase 5, dari catatan desain masing-masing, dan dibaca silang (A→C, B→A, C→B). A menjadi editor akhir.
**Description:** Menyusun laporan lengkap berbahasa Inggris sesuai template IEEE Conference (maksimal 12 halaman) dengan struktur wajib (`I. Introduction` s.d. `VI. Conclusion`), justifikasi berbasis pengujian empiris (bukan asumsi), serta analisis multi-kondisi dan rekomendasi perbaikan (syarat rubrik Penulisan & Analisis poin 20).
**Acceptance criteria:**
- [ ] Seluruh persamaan (nonlinear, linearisasi, diskrit ZOH, DLQR, Observer), pembuktian analitik + komputasi, nilai parameter empiris dari `.csv`, dan grafik perbandingan simulasi vs eksperimen tercantum konsisten.
- [ ] Bab V memuat analisis mendalam Controller 1 vs Controller 2 di berbagai kondisi serta sub-bagian rekomendasi peningkatan desain pengendali di masa depan.
- [ ] Panjang dokumen $\le 12$ halaman, argumen ringkas tidak berbelit-belit, Bahasa Inggris akademik rapi, format IEEE (margin, font, persamaan, referensi) sesuai.
**Verification:**
- [ ] Kompilasi LaTeX di Overleaf menghasilkan 0 error, jumlah halaman $\le 12$, semua sitasi dan referensi gambar valid.
**Dependencies:** Checkpoint 4, Task 13
**Files likely touched:**
- `report/main.tex` (satu file untuk disalin ke Overleaf; salin versi finalnya kembali ke repo)
**Estimated scope:** Medium (LaTeX source + figures)

---

### Task 15: Editing & upload video pengujian ke YouTube
**Description:** Menggabungkan video pengujian komponen/open-loop + disturbance dan closed-loop (Controller 1 & 2) + disturbance dengan teks penjelas singkat, mengunggah ke YouTube, dan memverifikasi tautannya.
**Acceptance criteria:**
- [ ] Video memperlihatkan uji *open-loop* + gangguan dan *closed-loop* + gangguan secara jelas, terunggah ke YouTube (Unlisted/Public sesuai ketentuan dosen).
- [ ] Link video dicantumkan di laporan / formulir pengumpulan.
**Verification:**
- [ ] Tonton ulang video dari awal sampai akhir dan buka link YouTube di tab incognito.
**Dependencies:** Task 12
**Files likely touched:**
- `video/` (mentah dan final tidak di-commit; simpan link YouTube di `submission/`)
**Estimated scope:** Small

---

### Task 16: Penyusunan slide presentasi lengkap & final check pengumpulan
**Description:** Membuat slide presentasi (untuk memenuhi rubrik Presentasi poin 10) yang ringkas, runtut, memuat video pengujian, hasil analisis simulasi vs eksperimen `.csv`, dan melakukan pengecekan akhir seluruh berkas sebelum 24 Desember 2026.
**Acceptance criteria:**
- [ ] Slide mencakup latar belakang, pemodelan (nonlinear/linear/diskrit), desain 2 controller + bukti analitik, implementasi hardware, perbandingan hasil simulasi vs eksperimen, video uji, kesimpulan, dan saran.
- [ ] Setiap anggota membuat dan membawakan slide untuk bagiannya sendiri (A: modelling & hardware, B: C1 & swing-up, C: C2, bukti kestabilan & eksperimen); sudah di-gladi bersih.
**Verification:**
- [ ] Seluruh link video, PDF laporan Overleaf, archive kode `.ino`/`.py`/`.m`, data `.csv`, dan slide presentasi terverifikasi lengkap.
**Dependencies:** Task 14, Task 15
**Files likely touched:**
- `presentation/` (slide dan aset)
- `submission/` (berkas final yang dikumpulkan)
**Estimated scope:** Small
