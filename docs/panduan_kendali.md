# Panduan Firmware Kendali

Pakai panduan ini **setelah** `docs/panduan_kalibrasi.md` selesai. Konvensinya sama: $\theta=0$ menggantung, $\pm\pi$ tegak, dan $x$ positif dari A ke B.

## 1. Dari data ke firmware

```
identifikasi.m ──► parameter.json ──► simulasi_swingup.m ──► rancangan.json
                                                                  │
                    konfig.json (tanda & batas dari lab_kalibrasi) ──────┤
                                                                  ▼
                                     ekspor_parameter.m ──► firmware/kendali/parameter.h
```

| File | Fungsi |
|---|---|
| `firmware/kendali/kendali.ino` | Mode, pengaman, encoder, motor, dan komunikasi |
| `firmware/kendali/inti.h` | Rumus C1, C2, swing-up, dan kompensasi deadzone |
| `firmware/kendali/parameter.h` | Nilai dari MATLAB. **Jangan diubah dengan tangan** |
| `matlab/lab_kendali.m` | Menu uji dan pencatat CSV |
| `matlab/ekspor_parameter.m` | Memeriksa hasil, lalu menulis `parameter.h` |

Isi awal `parameter.h` adalah **kosong**, sehingga semua mode motor ditolak (`PARAMETER_KOSONG`).

Di MATLAB, dari folder `matlab` di repo ini (ganti nama sesinya):

```matlab
identifikasi('../data/2026-12-02_alat1');
simulasi_swingup('../data/2026-12-02_alat1/hasil/parameter.json');
ekspor_parameter('../data/2026-12-02_alat1');
```

**Jangan ekspor jika grafik atau peringatan dari `identifikasi` belum beres.** Ekspor hanya memeriksa kelengkapan dan konsistensi data, bukan apakah model cocok dengan alat. Ekspor ditolak jika:
- rancangan lebih lama dari parameter, atau dibuat dari parameter yang berbeda;
- simulasi memakai panjang rel percobaan;
- tanda atau batas rel belum lengkap atau tidak cocok.

| Mode | Diizinkan jika |
|---|---|
| Balancing C1/C2 | Controller itu pulih dari gangguan di simulasi |
| Swing-up | C1 **dan** C2 berhasil pada model nominal dan **semua** variasi parameter |

Jika swing-up terkunci, jangan ubah `SWINGUP` dengan tangan. Pilihannya: perbaiki mekanik agar rel aman lebih panjang, uji duty lebih tinggi secara bertahap di kalibrasi (duty kendali dibatasi sampai nilai tertinggi yang teruji **di kedua arah**), atau ubah rancangan, lalu ulangi simulasi.

Setelah ekspor, **matikan daya motor**, upload `firmware/kendali/kendali.ino`, lalu pastikan ID di `lab_kendali` sama dengan ID dari MATLAB.

## 2. Cara kerja

```
IDLE ──BAL──► ANGKAT ──tegak & diam 0,3 s──► LEPAS ──batang dilepas──► BALANCE
IDLE ──SWING──► SWING ──syarat tangkap──► BALANCE ──|phi| > 25°──► SWING (gagal tangkap ke-4 = berhenti)
Pada mode dengan motor, pengaman aktif ──► PASCA (motor direm, tetap merekam) ──► IDLE
```

Jika balancing dimulai dengan angkat manual, $|\phi|>25°$ langsung menghentikan uji (`JATUH`).

Pengaman diperiksa tiap **2 ms**. Kendali dan log berjalan tiap **10 ms**. Urutannya:

1. Baca encoder, lalu hitung kecepatan dengan EMA.
2. Hitung $\phi=\mathrm{wrap}(\theta-\pi)$ dan energi $E_n$, lalu tentukan mode.
3. C1: $u=-K[x,v,\phi,\dot\phi]^T$ dengan kecepatan dari EMA. C2: $u=-K\hat{\mathbf x}$.
4. Batasi input, lalu tambahkan kompensasi deadzone. Hasilnya duty, yang baru diubah menjadi nilai timer di fungsi `motor()`.
5. Hitung `um_eff`, yaitu input yang diperkirakan **benar-benar memengaruhi cart** setelah duty dibulatkan dan dibatasi.
6. Saat balancing, perbarui observer: $\hat{\mathbf x}_{k+1}=A_d\hat{\mathbf x}_k+B_d\,um_{eff}+L(\mathbf y_k-C\hat{\mathbf x}_k)$.

Observer tetap dihitung saat C1 aktif agar estimasinya bisa dibandingkan di log, tetapi **tidak memengaruhi C1**. Sebelum balancing dimulai, observer diisi dengan posisi dan kecepatan terbaru.

### Mengapa motor menunggu batang dilepas?
Agar cart bisa kembali ke tengah, gain posisi harus **negatif**. Jika batang masih dipegang pada sudut tetap, gain ini justru membuat cart terus menjauh. Masalah ini muncul saat uji dengan alat tiruan. Karena itu, motor baru aktif setelah batang miring sendiri sekitar 0,8° dari posisi saat dipegang. Gerakan tangan yang cepat tetap bisa terbaca sebagai lepas, jadi **tangan harus selalu jauh dari jalur cart**.

### Pengaman

| Alasan berhenti | Arti |
|---|---|
| `BATAS_PREDIKSI` / `BATAS_TERLEWATI` | Cart akan melewati / sudah melewati batas aman |
| `JATUH` / `GAGAL_TANGKAP` | Sudut balancing > 25° / gagal menangkap untuk ke-4 kali |
| `ENERGI_BERLEBIH` | Energi swing-up $E_n>1$ |
| `MACET` / `ARAH_SALAH` | Cart tidak bergerak / bergerak berlawanan dengan duty |
| `ENCODER_ILEGAL` | Lebih dari 5 transisi encoder ilegal |
| `HEARTBEAT_PUTUS` / `LOOP_TERLAMBAT` | Laptop tidak terhubung > 300 ms / loop terlambat > 5 ms |
| `TIDAK_DIANGKAT` | Balancing belum dimulai setelah 30 s |
| `STOP_PENGGUNA` | Dihentikan dari laptop |

Macet dan salah arah saat kendali hanya bisa dideteksi ketika duty jelas di atas $u_b$ dan arahnya tetap selama 150 ms. Saat uji arah (menu 2), encoder cart yang mati juga belum tentu terdeteksi. **Jika cart bergerak tetapi uji tidak segera berhenti, putus daya motor.** Angka pengaman ini adalah pilihan desain, bukan hasil ukur. Jangan dilonggarkan hanya supaya uji bisa lanjut; cari penyebabnya dulu.

## 3. Urutan uji di alat

Dari folder `matlab` di MATLAB:

```matlab
lab_kendali('COM5', '2026-12-05_alat1');
```

Setiap uji membuka jendela grafik real-time: posisi cart (dan estimasi), sudut θ (garis ±180° = tegak), kecepatan cart dan sudut (dan estimasi), duty, serta energi swing-up. Baris status menampilkan mode firmware (ANGKAT, LEPAS, SWING, BALANCE, PASCA). Tombol **STOP** / **SPASI** = berhenti, **G** = tandai gangguan; jendela grafik harus aktif. Semua sampel disimpan ke CSV, walaupun grafik hanya menampilkan 10 detik terakhir. Khusus uji yang menyalakan motor (menu 2, 5, 6, 8, 9), garis grafik baru digambar **setelah uji selesai** supaya heartbeat tidak telat; selama uji hanya baris status dan tombol STOP yang aktif.

Titik nol dan pengecekan **hilang setiap ESP32 reset**. Jika itu terjadi, ulangi menu 1 dan 2, lalu atur lagi CAP, AMP, dan rel aman. Karena REFX menjadi dasar semua batas, dorong cart ke ujung A dengan cara yang **sama seperti saat kalibrasi**. Menu 1 menolak titik nol sudut jika batang belum diam, dan setelah cek tanda batang harus dilepas sampai diam: bacaannya harus kembali ke 0 � 1�. Jika tidak, motor dikunci lagi. Pada 10 Des 2026 nol yang salah sekitar 5� membuat balancing gagal dalam 0,23 s.

| Langkah | Menu | Daya motor | Lanjut jika |
|---|---|---|---|
| 1. Titik nol dan tanda θ | 1 | **Mati** | Tanda θ benar |
| 2. Uji kering C1 dan C2 | 4 | **Mati** | Arah dan nilai di log masuk akal |
| 3. Open-loop + gangguan | 3 | **Mati** | Data dan video tersimpan |
| 4. Arah motor | 2 | Menyala | Kedua arah benar |
| 5. Balancing C1, lalu C2 | 5 | Menyala | Berhasil beberapa kali tanpa melewati batas |
| 6. Balancing + gangguan | 5 | Menyala | Pulih dari gangguan kecil |
| 7. Swing-up dengan AMP kecil | 6 | Menyala | Arah dan rentang gerak cart sesuai |
| 8. Swing-up + balancing | 6 | Menyala | C1 dan C2 berhasil dalam uji berulang |
| 9. Home | 9 | Menyala | Cart sampai di tengah dan batang diam di θ ≈ 0 |
| 10. Otomatis (opsional) | 8 | Menyala | Langkah 5–8 sudah berhasil untuk controller itu |

Matikan daya motor setiap kali akan menyentuh cart atau mengatur posisi. Pengecualiannya hanya mengangkat **ujung batang** untuk balancing di langkah 5–6. Tangan tetap harus jauh dari jalur cart.

### Uji kering
Motor tidak menyala. Kolom `duty` menunjukkan duty yang **akan** dikirim. Periksa dengan batang di dekat posisi tegak, cart diam di tengah, dan gerakan tangan yang pelan:

| Posisi ujung atas batang | $\phi$ | Duty yang benar |
|---|---|---|
| Miring ke B (+x) | Negatif | **Positif** (cart mengejar ke B) |
| Miring ke A (−x) | Positif | **Negatif** (cart mengejar ke A) |

**Jika tandanya terbalik, jangan nyalakan motor.** Periksa juga apakah `xh_x` dan `xh_phi` mendekati `x` dan `phi` saat batang dan cart ditahan diam. Estimasi kecepatan C2 di uji kering **tidak bisa dipakai menilai observer**, karena observer menganggap motor bergerak padahal motor mati.

### Open-loop
Menu ini untuk pengujian **tanpa pengendali**. Rekam dua kondisi: batang di dekat posisi tegak yang dilepas, lalu jatuh, dan batang menggantung yang disentil. Motor tidak menyala. Respons sistem terhadap input duty tanpa controller bisa diambil dari uji step saat kalibrasi.

### Balancing
1. Mulai dengan CAP awal (duty 0,47). Jika deadzone terlalu besar sehingga motor tidak cukup kuat, naikkan CAP **bertahap** di menu 7. CAP tidak bisa melebihi duty teruji. **Simulasi memakai duty teruji penuh**, jadi hasil dengan CAP lebih kecil bisa lebih buruk.
2. Angkat **ujung** batang sampai tegak, lalu tahan diam.
3. Setelah muncul `LEPASKAN SEKARANG`, lepaskan tanpa mendorong, lalu jauhkan tangan.
4. Mulai dari 3–5 detik, baru perpanjang jika stabil.
5. Tekan **G** tepat saat memberi gangguan. Kolom `tanda` akan mencatat waktunya (Windows). Waktunya bergantung pada reaksi orang, jadi tentukan awal gangguan yang lebih tepat dari data sudut.

Untuk membandingkan C1 dan C2, gunakan CAP, posisi awal, gangguan, durasi, dan jumlah ulangan yang sama.

### Swing-up
1. Pastikan balancing sudah berhasil dengan controller yang akan dipakai.
2. Mulai dengan AMP 50% dan waktu singkat (3–4 s) untuk mengecek arah dan rentang cart. AMP kecil mungkin tidak bisa membuat batang tegak.
3. Naikkan AMP sedikit demi sedikit, dan cek log setiap kali. Rancangan simulasi memakai **AMP 100%** dan **CAP sebesar duty teruji**.
4. **Area putaran batang harus kosong.** Batang bisa berputar penuh.


### Otomatis (menu 8)
Satu menu untuk menegakkan batang. Setelah Enter, firmware menjalankan **home** dulu (lihat di bawah). Setelah itu motor **mati** dan firmware menunggu keadaan batang jelas (mode 9), lalu memilih sendiri:

| Keadaan batang | Dibaca dari | Yang dijalankan |
|---|---|---|
| Menggantung diam selama 0,3 s, cart dekat tengah | $\lvert\theta\rvert < 3°$, $\lvert\dot\theta\rvert < 0{,}3$ rad/s, $\lvert x\rvert < 0{,}2X$ | Swing-up, lalu balancing saat syarat tangkap terpenuhi |
| Diangkat ke dekat tegak | $\lvert\phi\rvert < 30°$ (kembali menunggu jika $\lvert\phi\rvert > 45°$) | Tunggu dilepas, lalu balancing (sama dengan menu 5). Jika batang diturunkan lagi, swing-up **tidak** dimulai sendiri karena tangan mungkin masih dekat |
| Jatuh saat balancing | $\lvert\phi\rvert > 25°$ | Swing-up lagi, maksimal 3 kali |

Perpindahan swing-up → balancing memakai syarat tangkap yang sama dengan simulasi: $\lvert\phi\rvert$ di bawah sudut tangkap, mode jatuh $\phi + \dot\theta/\omega$ masih bisa dikejar dengan kecepatan cart saat itu, dan $\lvert x\rvert < 0{,}9X$. Jika swing-up dikunci, hanya jalur angkat manual yang bisa dipakai dan jatuh berarti berhenti. Jika keadaan tidak jelas selama 30 s, uji berhenti dengan `BATANG_TIDAK_SIAP`. Untuk data perbandingan C1 dan C2, tetap pakai menu 5 dan 6 supaya kondisi awalnya sama.

Setelah uji berhenti, MATLAB menawarkan **home lalu ulangi**. Jika cart sudah melewati batas rel (`lewat_batas = 1`), yang ditawarkan hanya home, tanpa ulang, karena penyebabnya harus dicek dulu. Jika uji dihentikan pengguna atau karena gangguan alat (heartbeat, encoder ilegal, arah salah), tidak ada tawaran.

### Home (menu 9, juga otomatis di awal menu 8)
1. Cart digerakkan pelan ke tengah: kecepatan $-2x$ (1/s), maksimal 0,04 m/s, dengan kompensasi deadzone yang sama dengan controller. Angka ini pilihan desain supaya batang tidak banyak berayun, bukan hasil ukur.
2. Home boleh dimulai dari **luar** batas rel, misalnya setelah berhenti di ujung. Selama di luar batas, cart hanya boleh bergerak ke tengah; jika bergerak menjauh, uji berhenti dengan `ARAH_SALAH`. Pengaman macet, heartbeat, encoder ilegal, dan prediksi batas tetap aktif.
3. Setelah $\lvert x\rvert < 3$ mm dan cart diam, motor mati. Firmware menunggu batang diam menggantung: $\lvert\theta\rvert < 3°$ dan $\lvert\dot\theta\rvert < 0{,}3$ rad/s selama 0,3 s. Hasilnya `HOME_SELESAI`.
4. Jika cart tidak sampai dalam 20 s: `HOME_TIDAK_SAMPAI`. Jika batang tidak diam dalam 30 s: `BATANG_BELUM_DIAM`. Jika batang terlihat diam tetapi $\theta$ tidak mendekati 0, titik nol sudut bergeser: ulangi menu 1. Home **memeriksa** titik nol, tidak mengubahnya.

Home memakai arah motor, jadi menu 1 dan 2 tetap wajib setiap ESP32 reset.

### Rel aman (menu 7)
Setengah rel aman adalah jarak terjauh cart dari tengah. Nilai awalnya dari kalibrasi dan hanya bisa **dipersempit** (minimal 10 mm). Semua pengaman batas rel, syarat tangkap, dan syarat "cart di tengah" memakai nilai ini. Nilai ini hilang saat ESP32 reset. Swing-up dirancang untuk rel hasil kalibrasi, jadi rel yang lebih sempit bisa membuatnya berhenti karena `BATAS_PREDIKSI`. Untuk rancangan yang sesuai dengan rel sempit, jalankan `simulasi_swingup(sumber, X)` dengan X dalam meter, lalu ekspor ulang. Firmware kemudian memakai X itu sebagai batas.

## 4. Data

Semua percobaan masuk ke `data/<sesi>/kendali/indeks.csv`, **termasuk yang gagal**. `SELESAI` berarti uji berjalan sampai waktunya habis, **bukan selalu berhasil**. Untuk balancing, `balance_di_akhir` harus 1. Untuk swing-up, cek juga `lama_balance_s` dan grafik θ. Tetapkan kriteria berhasil **sebelum** mengambil data, misalnya lama balancing minimum, lalu pakai untuk C1 dan C2.

| Kolom log | Arti |
|---|---|
| `mode` | 1 open-loop, 2 kering, 3 angkat, 4 swing-up, 5 balancing, 6 uji arah, 7 setelah berhenti, 8 menunggu dilepas, 9 otomatis menunggu, 10 home |
| `ctrl` | 0 tanpa controller, 1 = C1, 2 = C2 |
| `x`, `theta` | Posisi dari tengah (m) dan sudut (rad, tidak di-*wrap*) |
| `vf`, `wf` | Kecepatan dari EMA (m/s, rad/s) |
| `xh_x`, `xh_v`, `xh_phi`, `xh_dphi` | Estimasi observer. Saat balancing, ini **prediksi untuk sampel berikutnya**: bandingkan `xh` baris $k$ dengan pengukuran baris $k+1$ |
| `um`, `um_eff`, `duty` | Input model, input efektif, dan duty timer sebenarnya (−1 sampai 1) |
| `dt_us` | Periode kendali sebenarnya; idealnya sekitar 10000 |
| `ilegal`, `tanda` | Transisi encoder ilegal dan jumlah penanda gangguan |

`um_eff` dihitung dari model, bukan dari sensor arus atau tegangan. Arus motor dan tegangan sebenarnya tidak diukur.

## 5. Yang sudah dan belum diuji

**Sudah diuji:** kompilasi dengan ESP32 core 3.3.12 untuk target *ESP32 Dev Module* (parameter kosong dan terisi), serta loop tertutup dengan **alat tiruan** di PC. Uji ini mencakup balancing C1/C2, swing-up, pelepasan batang, serta pengaman macet, salah arah, encoder ilegal, STOP, heartbeat, dan batas prediksi.

**Belum diuji:** alat asli, USB/serial asli, waktu eksekusi ESP32, noise listrik, dan mekanik sebenarnya. Model alat tiruan serupa dengan model rancangan, jadi hasilnya **bukan bukti performa alat**.

Jika rumus di `inti.h` diubah, ubah juga `matlab/+pendulum/simulasi.m` (swing-up: `matlab/+pendulum/swingup.m`), lalu jalankan lagi simulasi dan uji kering. Hukum swing-up yang baru (5 Des 2026) sudah dibandingkan langsung: `inti.h` yang dikompilasi g++ dan `pendulum.swingup` memberi input motor yang sama (selisih maks 3e-7 pada 500 keadaan acak). Uji kering dengan alat tiruan belum diulang untuk hukum baru ini.
