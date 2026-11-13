# Sistem Kendali Cart-Pole Inverted Pendulum (ESP32 & MATLAB)

Repositori ini berisi rancangan pemodelan matematis, analisis _open-loop_, perancangan kontroler **Discrete-Time Linear Quadratic Regulator (DLQR)**, simulasi _closed-loop_ nonlinear, serta implementasi kendali _real-time_ $100\text{ Hz}$ pada mikrokontroler **ESP32** untuk sistem _linear cart-pole inverted pendulum_.

Tujuan utama sistem kendali ini adalah menjaga batang pendulum tetap seimbang secara vertikal di titik kesetimbangan atas ($\theta = 180^\circ$) sekaligus menahan posisi kereta (_cart_) tetap berada di titik tengah rel ($x_{\text{ref}} = 6.2\text{ cm}$) pada lintasan fisik yang terbatas ($0.4\text{ cm}$ s.d. $12.0\text{ cm}$).

---

## 1. Struktur Repositori

```text
inverted-pendulum-el4031/
├── model_inverted_pendulum.m                  # Tahap 1 & 2: Parameter fisik & model State-Space linear
├── analisis_open_loop.m                       # Tahap 3: Analisis poles-zeros, doubling time & respon open-loop
├── perancangan_lqr.m                          # Tahap 4: Pembobotan Bryson & perhitungan gain DLQR (K_d)
├── simulasi_closed_loop.m                     # Tahap 5: Simulasi nonlinear RK4 + emulasi digital ESP32 100 Hz
├── ESP32_Pendulum_LQR/
│   ├── kalibrasi_pendulum/
│   │   └── kalibrasi_pendulum.ino             # Skrip kalibrasi hardware (deadzone, v_max, tau, inersia)
│   └── pendulum_lqr_realtime/
│       └── pendulum_lqr_realtime.ino          # Firmware kendali real-time DLQR 100 Hz untuk ESP32
└── README.md                                  # Dokumentasi proyek & panduan penyesuaian parameter
```

---

## 2. Spesifikasi Perangkat Keras & Pinout ESP32

### Spesifikasi Sistem Default

- **Mikrokontroler:** ESP32 (resolusi PWM 8-bit: $0\text{--}255$, frekuensi loop kendali $100\text{ Hz}$ / $T_s = 0.01\text{ s}$).
- **Massa Cart + Timing Belt ($M$):** $0.32\text{ kg}$
- **Massa Batang Pendulum ($m$):** $0.175\text{ kg}$
- **Panjang Batang Pendulum ($L$):** $0.32\text{ m}$ (jarak poros ke pusat massa $l = 0.16\text{ m}$)
- **Lintasan Rel Aman:** $0.4\text{ cm}$ s.d. $12.0\text{ cm}$ (titik tengah $x_{\text{ref}} = 6.2\text{ cm}$, margin gerak $\pm 5.8\text{ cm}$)

### Konfigurasi Pin ESP32

| Komponen                         |      Pin ESP32       | Keterangan                                                                                                           |
| :------------------------------- | :------------------: | :------------------------------------------------------------------------------------------------------------------- |
| **Motor Driver `ENA`**           |      `GPIO 25`       | Sinyal PWM kecepatan motor ($0\text{--}255$)                                                                         |
| **Motor Driver `IN1`**           |      `GPIO 26`       | Kontrol arah putaran motor 1 (`+PWM` menggerakkan _cart_ ke kanan / $+x$)                                            |
| **Motor Driver `IN2`**           |      `GPIO 27`       | Kontrol arah putaran motor 2                                                                                         |
| **Encoder A (`ENCA1`, `ENCA2`)** | `GPIO 33`, `GPIO 32` | Sudut pendulum ($1000\text{ PPR}$ mode 1x $\rightarrow$ $4000\text{ counts/rev}$ mode 4x, $0.09^\circ\text{/count}$) |
| **Encoder B (`ENCB1`, `ENCB2`)** | `GPIO 39`, `GPIO 36` | Posisi _cart_ ($600\text{ PPR}$ mode 1x $\rightarrow$ $2400\text{ counts/rev}$ mode 4x, pin _input-only_)            |

---

## 3. Panduan Kalibrasi & Penyesuaian Parameter

Jika Anda menjalankan repositori ini pada perangkat keras baru atau setelah melakukan modifikasi mekanik (mengganti batang pendulum, mengubah tegangan _timing belt_, atau mengganti motor/catu daya), ikuti **4 langkah berurutan** di bawah ini.

### Langkah 1: Kalibrasi Parameter Aktual via ESP32

Unggah file `kalibrasi_pendulum.ino` ke ESP32 dan buka **Serial Monitor** pada _baud rate_ `115200`:

1. **Mode `[1]` — Verifikasi Sensor & Polaritas:**
   - Pastikan saat _cart_ digeser ke kanan, posisi $x$ bertambah positif.
   - Pastikan saat batang pendulum diangkat dari bawah ($0^\circ$) ke posisi tegak atas, sudut terbaca mendekati $180^\circ$.
   - Verifikasi faktor konversi pulley (`CM_PER_DEG`) dengan menggeser _cart_ sejauh jarak terukur (misal $10\text{ cm}$) dan membandingkannya dengan pembacaan Serial Monitor.
2. **Mode `[2]` — Ukur Deadzone Sabuk Timing (`PWM_dz`):**
   - Mencari nilai PWM minimum yang dibutuhkan agar _cart_ mulai bergerak melawan gesekan statis _timing belt_ dan motor. Catat nilai **`PWM_dz`**.
3. **Mode `[3]` — Ukur Kecepatan Tunak (`v_max`) & Konstanta Waktu Motor (`tau`):**
   - Menggerakkan _cart_ pada daya penuh ($255\text{ PWM}$) untuk mengukur kecepatan maksimum **`v_max`** ($\text{m/s}$) dan waktu untuk mencapai $63.2\%$ kecepatan tunak **`tau`** ($\text{s}$).
4. **Mode `[4]` — Ukur Momen Inersia Batang (`I`):**
   - Lepas sabuk atau tahan _cart_ agar diam, lalu ayunkan batang pendulum bebas di posisi bawah untuk menghitung periode osilasi alami $T_{\text{osc}}$ dan momen inersia **`I`** ($\text{kg}\cdot\text{m}^2$).
5. **Pengukuran Manual Titik Berat (`l`):**
   - Jika distribusi massa batang pendulum tidak seragam (misalnya ada baut pemberat di ujung), seimbangkan batang secara horizontal di atas jari/penumpu dan ukur jarak dari poros putar ke titik seimbang tersebut sebagai **`l`** ($\text{m}$).

---

### Langkah 2: Perbarui Parameter & Hitung Ulang Gain di MATLAB

Buka MATLAB dan arahkan _Current Folder_ ke direktori utama repositori ini, lalu lakukan perubahan berikut:

1. **Ubah Parameter Fisik di `model_inverted_pendulum.m`:**
   Buka file `model_inverted_pendulum.m` dan ganti nilai parameter yang masih berstatus asumsi dengan angka aktual hasil Langkah 1:

   ```matlab
   L       = 0.32;       % Panjang batang pendulum [m]
   M       = 0.32;       % Massa cart + sabuk timing [kg]
   m       = 0.175;      % Massa batang pendulum [kg]
   l       = 0.16;       % Jarak poros ke pusat massa batang [m]
   I       = 0.001493;   % Momen inersia pusat massa batang [kg.m^2]
   PWM_dz  = 35;         % Hasil kalibrasi Mode [2] [-]
   v_max   = 0.48;       % Hasil kalibrasi Mode [3] [m/s]
   tau     = 0.07;       % Hasil kalibrasi Mode [3] [s]
   Ts      = 0.01;       % Periode sampling ESP32 (10 ms = 100 Hz) [s]
   ```

   *(Pastikan variabel turunan `I_pivot = I + m*l^2;`tetap terdefinisi di dalam`model_inverted_pendulum.m` karena digunakan oleh simulator nonlinear).\*

2. **(Opsional) Tuning Agresivitas Kontroler di `perancangan_lqr.m`:**
   Jika respon dirasa terlalu lambat atau terlalu agresif, sesuaikan batas desain _Bryson's Rule_ pada `perancangan_lqr.m`:

   ```matlab
   x_lim      = 0.018;          % [m]   Perkecil jika cart sering mendekati ujung rel
   xdot_lim   = 0.35;           % [m/s] Batas desain kecepatan cart
   phi_lim    = deg2rad(7.0);   % [rad] Perkecil jika ingin sudut lebih kaku
   phidot_lim = 1.2;            % [rad/s] Batas desain kecepatan sudut
   u_lim      = 210;            % [-]   Sisakan margin (255 - PWM_dz) agar tidak cepat jenuh
   ```

3. **Jalankan Simulasi Verifikasi (`simulasi_closed_loop.m`):**
   Cukup jalankan `simulasi_closed_loop.m` di MATLAB (skrip ini otomatis memanggil `model_inverted_pendulum.m` dan `perancangan_lqr.m`).
   - Pastikan pada _Command Window_ seluruh skenario menunjukkan **`Status Pengaman : AMAN (Tidak ada cutoff)`** dan posisi _cart_ tetap berada di dalam rentang $0.4\text{--}12.0\text{ cm}$.
   - Salin **4 angka terbaru** yang tercetak pada baris:
     ```text
     Gain DLQR Diskrit K_d = [k1, k2, k3, k4]
     ```

---

### Langkah 3: Salin Gain & Parameter ke Firmware ESP32

Skrip MATLAB dan firmware Arduino/ESP32 berjalan terpisah, sehingga hasil perhitungan MATLAB wajib disalin ke file **`ESP32_Pendulum_LQR/pendulum_lqr_realtime/pendulum_lqr_realtime.ino`**:

1. **Salin 4 Nilai Gain DLQR (`K_d`) dan `pwm_deadzone`:**
   Ubah bagian konfigurasi kontroler di `pendulum_lqr_realtime.ino`:

   ```cpp
   // Salin dari output Command Window MATLAB: Gain DLQR Diskrit K_d
   constexpr float K1_X           = -9689.75f;  // K_d(1)
   constexpr float K2_XDOT        = -4643.61f;  // K_d(2)
   constexpr float K3_PHI         =  8925.37f;  // K_d(3)
   constexpr float K4_PHIDOT      =  1285.71f;  // K_d(4)

   // Salin dari hasil Mode [2] kalibrasi_pendulum.ino
   int pwm_deadzone               = 35;
   ```

2. **Periksa Konfigurasi Sensor & Batas Rel (Jika Perlu):**
   Jika Anda mengganti spesifikasi encoder, pulley, atau panjang rel, sesuaikan konstanta berikut di bagian atas `pendulum_lqr_realtime.ino`:

   ```cpp
   constexpr float PPR_A_4X       = 4000.0f;          // 4 x PPR asli Encoder A
   constexpr float PPR_B_4X       = 2400.0f;          // 4 x PPR asli Encoder B
   constexpr float CM_PER_DEG     = 27.5f / 981.84f;  // Rasio perpindahan belt [cm/deg]

   constexpr float X_SAFE_MIN     = 0.004f;           // Batas aman kiri [m]
   constexpr float X_SAFE_MAX     = 0.120f;           // Batas aman kanan [m]
   constexpr float X_REF          = 0.062f;           // Titik tengah target [m]
   ```

3. **Unggah ke ESP32:**
   _Compile_ dan _upload_ `pendulum_lqr_realtime.ino` ke board ESP32.

---

## 4. Prosedur Pengoperasian & Troubleshooting

### Perintah Serial Monitor (`115200 baud`)

- **`z`**: Kalibrasi titik nol sensor dengan posisi _cart_ berada di batas aman **kiri ($0.4\text{ cm}$)** dan pendulum diam menggantung di bawah ($0^\circ$).
- **`c`**: Kalibrasi titik nol sensor dengan posisi _cart_ berada langsung di **tengah rel ($6.2\text{ cm}$)** dan pendulum diam menggantung di bawah ($0^\circ$).
- **`a`**: Masuk ke mode **`ARMED`**. Angkat batang pendulum perlahan menuju posisi tegak atas; begitu sudut masuk ke rentang $180^\circ \pm 5^\circ$, kontroler DLQR otomatis aktif (**`BALANCING`**).
- **`s`**: **`STOP`** darurat—mematikan motor seketika dan kembali ke mode `IDLE`.
- **`dXX`**: Mengubah nilai `pwm_deadzone` secara langsung tanpa perlu _upload_ ulang (contoh: ketik `d30` untuk mengatur `pwm_deadzone = 30`).

### Panduan Troubleshooting Cepat

- **Motor mendorong ke arah yang salah (pendulum langsung terlempar):** Polaritas motor terbalik. Tukar kabel `IN1` dan `IN2` atau balik logika `HIGH`/`LOW` di dalam fungsi `setMotorPWM()`.
- **Cart berosilasi bolak-balik lambat (_hunting_) di sekitar titik tengah:** Nilai `pwm_deadzone` terlalu besar. Kurangi lewat Serial Monitor (misal ketik `d20`).
- **Motor terdengar berdengung/bergetar kasar saat diam tegak:** Turunkan nilai `ALPHA_LPF` (misal dari `0.20f` ke `0.15f`) atau naikkan sedikit `DB_PHI_RAD` pada `pendulum_lqr_realtime.ino`.
- **Cart berhenti agak meleset dari $6.2\text{ cm}$:** Pastikan meja tempat rel diletakkan rata (_waterpass_) dan kalibrasi titik nol dilakukan saat batang pendulum benar-benar diam vertikal di bawah.
