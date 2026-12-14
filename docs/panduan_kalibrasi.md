# Panduan Kalibrasi Pendulum

Panduan ini menjelaskan cara **mencari setiap nilai**: rumusnya, langkah di lab, program yang dipakai, dan syarat datanya layak dipakai. Jangan mengisi nilai yang belum diukur dengan tebakan.

## 0. Kalibrasi otomatis (disarankan)

Satu perintah menjalankan semua uji. Manusia hanya dibutuhkan sekitar 3 menit di awal, saat daya motor mati. Persiapan kelistrikan, keselamatan, dan upload firmware tetap mengikuti bagian 3.

```matlab
auto_kalibrasi('COM5', '2026-12-06_alat2');   % pakai nama sesi BARU setiap kali
```

**Bagian 1 — daya motor MATI (manusia):**

| Langkah | Yang dilakukan | Menggantikan |
|---|---|---|
| a. Ukuran fisik | Ketik M, m, l (dan L jika diukur), sekali ukur. Dilewati jika sudah ada di sesi | Menu 11 |
| b. Nol sudut (bawaan) | Biarkan batang menggantung diam; program menunggu diam lalu menjadikannya θ = 0. Skala sudut dari spesifikasi 1000 P/R × 4 = 4000 count/putaran (alat 3, 6 Des: ukur 4001,5). Encoder sudut yang rusak tetap terlihat di tahap tanda θ dan ayunan | Menu 4 |
| b. (jika `C.CEK_SUDUT_TANGAN = true`) Skala sudut | Tahan cart. Putar batang **satu putaran penuh** (arah bebas), lepaskan, biarkan diam sendiri, Enter. Lalu satu putaran balik, Enter. **Tidak perlu tanda acuan dan PPR:** posisi menggantung diam selalu sama karena gravitasi | Menu 4 |
| c. Titik nol cart dan **batas rel** (`C.REL_MANUAL = true`, bawaan) | Tentukan sendiri **X = setengah lebar daerah aman (cm)**: isi `C.REL_SETENGAH_CM`, atau biarkan `[]` dan program menanyakannya. Dorong cart ke ujung A sampai mentok, Enter (= 0). Geser cart ke **posisi tengah** yang diinginkan, Enter. Batas aman = tengah ± X × 10 × **24 count/mm** (skala tetap dari spesifikasi, tidak diukur, tanpa tanda di rel). Program menolak jika batas A melewati ujung A; **batas B harus kamu pastikan sendiri** masih di dalam rel dan licin | Menu 2 |
| c. (jika `C.REL_MANUAL = false`) | Dorong cart ke ujung A sampai mentok, Enter. Geser ke tengah, Enter. Batas rel dicari motor di langkah 3 bagian 2 | Menu 2 (sebagian) |

**Bagian 2 — daya motor MENYALA (otomatis, sekitar 18–25 menit).** Satu orang tetap memegang pemutus daya.

| Urutan | Yang dilakukan alat | Menggantikan |
|---|---|---|
| 1. Arah motor | Uji DIR kedua arah, tanda motor dibalik lewat program jika perlu | Menu 6 |
| 2. Deadzone $u_b$ | 3 kali per arah di tengah rel (dipakai untuk duty gerak saat mencari batas rel) | Menu 7 |
| 3. **Batas rel aman** (hanya jika `C.REL_MANUAL = false`) | Pada 6 Des 2026 (alat 3) langkah ini berhenti di titik berat di tengah rel, bukan di ujung, sehingga daerah aman jauh terlalu sempit. Karena itu bawaannya sekarang batas tengah ± X (bagian 1c). Cart berjalan dengan **duty 1** (CAP dinaikkan sementara ke 1 hanya untuk langkah ini, lalu dikembalikan) ke A, ke B, lalu ke A lagi, **sampai macet di pembatas hardware** ujung rel (diam 300 ms). Setelah tiap ujung, cart langsung kembali ke tengah dengan duty gerak biasa. Batas aman = 5% panjang rel ke dalam dari tiap ujung. Dua kali ke A juga memeriksa count yang hilang (bandingkan dengan titik nol tangan = 0). **Anggapan:** pembatas hardware menghentikan cart di ujung tetapi motor masih bisa menarik cart menjauh dari ujung | Menu 2 dan 10 |
| 3b. Deadzone sepanjang rel | Uji $u_b$ di 5 posisi merata di daerah aman (terluar ±5% atau minimal 120 count ke dalam dari batas aman), 2 ulangan per arah. Gesekan biasanya lebih berat ke ujung, jadi nilai tengah saja bisa terlalu kecil. Hasil per posisi di `titik_deadzone_posisi.csv`; `identifikasi` memberi `ub_plus/ub_minus` (rata-rata posisi), `ub_maks_*` (titik terberat), dan `ub_poli_*` jika terbukti bergantung posisi. Jika ada titik yang tidak bergerak sampai CAP, daerah aman perlu dipersempit (X lebih kecil, atau `C.MARGIN`) atau rel diperbaiki | Menu 7 |
| 4. Tanda θ | Cart didorong singkat ke +x dan −x. Batang harus tertinggal ke arah sebaliknya; jika tidak, tanda θ dibalik lewat program | Menu 1 dan bagian 4.8 |
| 5. Uji step | **4 tingkat duty sampai 1,0** × 2 arah × (2 direm + 1 dilepas). CAP dinaikkan sementara ke `CAP_STEP` (1,0) hanya selama uji ini, lalu dikembalikan. Duty naik dari kecil ke besar; firmware tetap mengerem lebih awal jika cart akan melewati batas aman. Cart dipindah otomatis ke posisi awal dan menunggu batang diam | Menu 8 |
| 6. Ayunan bebas | Cart memompa ayunan sampai **12°, 30°, dan 50°** (2 ulangan per amplitudo), lalu **direm** dan ayunan bebas direkam 20 s. Tidak perlu klem | Menu 5 |

Setelah itu `identifikasi` dijalankan otomatis.

**Grafik real-time.** Sebelum bagian 2, jendela grafik terbuka sekitar 4 detik dengan data buatan (motor belum menyala) untuk mengukur apakah laptop cukup cepat. Jika cukup, grafik tampil live selama uji. Jika tidak, atau jika heartbeat mulai telat di tengah kalibrasi, grafik digambar sesudah tiap uji dan program menuliskan alasannya.

**Skala dari spesifikasi (aturan tetap sejak 9 Des 2026).** Encoder cart Omron E6B2-CWZ6C 600 P/R dipasang di satu ujung rel; pulley HTD 5M 20T di porosnya dililit belt yang membawa cart (motor Japan Servo DME38S6HPA di ujung lain tidak memengaruhi skala). Firmware membaca x4, jadi
$k_x = \dfrac{20 \times 5\ \text{mm}}{4 \times 600} = 0{,}041\overline{6}\ \text{mm/count}$ (24 count/mm). Encoder batang 1000 P/R → 4000 count/putaran, dipakai langsung (bagian 1b); jika `C.CEK_SUDUT_TANGAN = true`, hasil putaran tangan dibandingkan dengan nilai ini (selisih > 1% diberi peringatan). Nilai ini ada di `C.SPEK_*` pada `auto_kalibrasi.m` dan disimpan di `konfig.json` sesi. Skala ini **selalu** dipakai (keputusan tim 9 Des 2026): tidak ada tanda di rel, dan data penggaris menu 3 (jika ada) hanya dicetak sebagai pembanding. Satu-satunya pemeriksa otomatis adalah kopling $c$ terhadap $\omega^2/g$ (batas 10%). Jika suatu alat punya encoder atau pulley lain, ubah `C.SPEK_*`.

**Skala cart dari kopling (cadangan jika spesifikasi tidak ada di konfig).** Untuk benda kaku yang berayun pada poros, $c=ml/J_p=\omega^2/g$ (persis). $\omega$ diukur dari **periode** ayunan, jadi tidak bergantung pada skala apa pun. Uji step memberi $c$ dalam rad/count cart, sehingga

$$k_x\;[\text{m/count}]=\frac{c\;[\text{rad/count}]}{\omega^2/g\;[\text{rad/m}]}$$

Konsekuensinya, $c$ tidak lagi bisa dipakai untuk memeriksa skala (dia sudah dipakai untuk menghitungnya), tetapi **tandanya** tetap diperiksa. Cara ini hanya dipakai untuk sesi tanpa `spek_*` di `konfig.json` (misalnya `lab_kalibrasi` manual tanpa penggaris).

**Nilai yang ditetapkan tim** (bagian atas `auto_kalibrasi.m`, bukan hasil ukur): CAP 1 (`C.CAP` = `C.CAP_MAKS` = 1 sejak 9 Des 2026; firmware sendiri mulai di 0,47 sampai MATLAB mengirim CAP), TSTOP 150 ms, margin rel 5%, duty pencarian ujung rel 1 (`DUTY_REL`), duty pindah posisi = $u_b$ + 0,10 per arah (dinaikkan 0,1 per percobaan sampai CAP jika macet), deadzone 5 posisi × 2 ulangan, duty step tertinggi 1 (`CAP_STEP`) dengan level `[0,15 0,4 0,7 1]`, amplitudo ayunan 12°, 30°, 50°. Ubah di sana jika perlu.

**Mengapa sampai duty 1 dan amplitudo besar** (pelajaran dari protokol kit lain, rev3 dan amandemen rev3.0, 4 Des 2026): model yang hanya diidentifikasi pada duty kecil dan ayunan kecil bisa cocok dengan datanya, tetapi gagal memprediksi swing-up yang memakai duty sampai 1 dan ayunan besar. Simulasi juga membatasi duty kontroler pada duty tertinggi yang teruji. Peta motor (sejak 9 Des 2026) dibuat dari setiap tingkat duty yang diuji, jadi duty tinggi harus benar-benar diuji, bukan diekstrapolasi.

**Jendela PANTAU (langkah tangan).** Setiap langkah "dorong/geser cart … lalu Enter" (titik nol, tengah, cek titik nol, pemulihan reset) membuka jendela real-time: cx dalam count dan mm dari ujung A, sudut batang dalam count dan derajat (0 = menggantung), jumlah transisi ilegal encoder, serta apakah cart di dalam batas aman. Atur posisinya sambil melihat angka itu, lalu tekan Enter/Spasi di jendela itu atau klik LANJUT. Skala mm memakai 24 count/mm dari `C.SPEK_*`.

**Jika uji gagal:** sesi tidak berhenti sendiri. Program menghentikan motor, mencetak `>>> PERLU INTERVENSI` dengan posisi cart dan daftar yang perlu dicek, lalu menanyakan `u` (ulangi setelah diperbaiki), `l` (lewati uji itu; saat pindah posisi: cart sudah didorong tangan), `a` (cek titik nol: cart didorong ke ujung A, count harus 0; jika bergeser bisa disetel ulang) atau `b` (berhenti; ulangi di **sesi baru**). Setelah ESP32 reset, `u` memasang lagi titik nol dan batas (cart ke ujung A, lalu ke tengah). Rincian di README bagian "Jika uji gagal". Untuk mengulang satu uji saja, menu lama di bawah (`lab_kalibrasi`) tetap bisa dipakai.

Bagian 1–7 di bawah adalah prosedur manual, sebagai cadangan dan sebagai penjelasan rumus.

## 1. Pembagian tugas program

```
Laptop                                   ESP32
matlab/lab_kalibrasi.m  ── perintah, heartbeat ──► firmware/kalibrasi/kalibrasi.ino ──► L298N ──► motor
      ▲                                        │
      └──────── data mentah (checksum) ◄───────┴──── 2 encoder
      │
      ▼
data/<sesi>/*.csv ──► matlab/identifikasi.m ──► hasil/parameter.json
                                                      │
                                                      ▼
                                 matlab/simulasi_swingup.m ──► hasil/rancangan.json
```

| Program | Tugas |
|---|---|
| `firmware/kalibrasi/kalibrasi.ino` | Menggerakkan motor, membaca encoder 500 kali/detik, menjalankan pengaman. **Tidak menghitung parameter.** |
| `matlab/lab_kalibrasi.m` | Memandu uji, mengirim heartbeat, memeriksa data, menyimpan CSV |
| `matlab/identifikasi.m` | Menghitung parameter dan membandingkan model dengan data |
| `matlab/simulasi_swingup.m` | Merancang C1 dan C2, lalu menyimulasikan swing-up + balancing |

Setelah parameter terukur, lanjut ke `docs/panduan_kendali.md`. Motor di firmware kendali terkunci sampai hasil rancangan diekspor dari MATLAB.

## 2. Konvensi

| Besaran | Definisi |
|---|---|
| $x$ | 0 di ujung A, positif ke arah B. Ujung A dan B dipilih dan **diberi label** oleh tim |
| $\theta$ | **0 menggantung, $\pm\pi$ tegak** |
| $\theta$ positif | Saat batang menggantung, ujung bawahnya didorong ke arah **+x (B)** |
| $\phi$ | $\phi=\mathrm{wrap}(\theta-\pi)$, dipakai hanya di dekat posisi tegak |
| Duty $u$ | $-1$ sampai $1$; positif menggerakkan cart ke arah **+x** |

Definisi θ ini **tidak bergantung dari sisi mana alat dilihat**, jadi lebih aman daripada "searah/berlawanan jarum jam". Tanda sebenarnya dicari di alat (menu 1 dan 6), lalu **dicek lagi secara otomatis** dari data gerak (bagian 4.8).

**Mengapa perlu `wrap`?** $+180°$ dan $-180°$ adalah posisi fisik yang sama. Misalnya $\theta=-179°$:
- Tanpa `wrap`: $-179°-180°=-359°$. Controller mengira errornya sangat besar.
- Dengan `wrap`: $+1°$, sesuai keadaan sebenarnya.

### Persamaan dalam θ
$$\ddot\theta=-\omega^2\sin\theta-b\dot\theta-f_p\,\mathrm{sgn}(\dot\theta)-c\cos\theta\,\ddot x$$

$$E_n=\frac{\dot\theta^2}{2\omega^2}-\cos\theta-1,\qquad \dot E_n\approx-\frac{\ddot x\,\dot\theta\cos\theta}{g}\quad\text{(tanpa redaman, } c=\omega^2/g)$$

$E_n=-2$ saat diam menggantung dan $E_n=0$ saat diam tegak. Untuk **menambah** energi, $\ddot x$ harus berlawanan tanda dengan $\dot\theta\cos\theta$. Di dekat posisi tegak persamaannya menjadi $\ddot\phi\approx\omega^2\phi+c\ddot x$ (redaman diabaikan), sama seperti model state-space untuk balancing.

## 3. Persiapan

### 3.1 Keselamatan
- Siapkan **pemutus daya motor fisik**. Tombol STOP/SPASI, Ctrl+C, dan USB bukan pengganti pemutus daya.
- Satu orang memegang laptop, satu orang siap memutus daya. Jauhkan tangan, rambut, dan kabel dari jalur cart.
- **Menu 1–5 dan 10: daya motor MATI.** Menu 6–8: daya motor menyala. Matikan lagi dayanya sebelum menyentuh cart.
- **Encoder cart yang rusak tidak bisa digantikan program.** Pada uji arah dan deadzone, duty naik perlahan sampai ada gerakan terbaca. Jika encoder cart mati, cart bisa bergerak tanpa terdeteksi. **Begitu cart terlihat bergerak tetapi uji tidak berhenti, putus daya.** Jangan lanjut ke menu 6 jika menu 1–3 belum benar.

Pengaman di firmware:

| Kondisi | Akibat |
|---|---|
| Titik nol, batas, atau arah belum diatur | Uji motor ditolak |
| Cart akan melewati batas A **atau** B menurut posisi, kecepatan, dan TSTOP | Motor direm (`BATAS_PREDIKSI`) |
| Cart bergerak ke arah yang salah | Direm; uji motor terkunci sampai menu 6 diulang |
| Uji step: count tidak berubah cukup selama 150 ms | Direm (`MACET`) |
| Laptop tidak mengirim heartbeat selama 500 ms | Direm (`HEARTBEAT_PUTUS`). `auto_kalibrasi` memakai grafik live hanya jika uji kecepatan grafik (tanpa motor, sebelum bagian 2) memberi jeda ≤ 300 ms; jika satu uji motor memberi jeda > 350 ms, sisa uji memakai grafik yang digambar sesudah uji. `C.GRAFIK_LANGSUNG = false` mematikan grafik live sepenuhnya |
| Duty melebihi CAP (awal 0,47) | Uji step ditolak; uji lain berhenti menaikkan duty di CAP |

### 3.2 Kelistrikan (motor mati, ukur dengan multimeter)
1. Ukur **tegangan sinyal** encoder (kanal A dan B). Sinyal ke ESP32 **tidak boleh lebih dari 3,3 V**. Jika lebih, jangan disambungkan; gunakan rangkaian penurun tegangan yang sesuai.
2. Untuk encoder *open-collector*, pasang pull-up eksternal **ke 3,3 V**. GPIO36 dan GPIO39 tidak punya pull-up internal. Tipe output encoder harus dicek dari label/datasheet.
3. Pastikan GND ESP32, driver, encoder, dan catu daya motor terhubung.
4. Lepas jumper **ENA** di modul L298N, jika ada, agar PWM dari ESP32 berfungsi.
5. Catat tipe komponen, tegangan catu daya tanpa beban, dan tegangan saat motor bergerak.

### 3.3 Perangkat lunak
1. Di Arduino IDE, buka `firmware/kalibrasi/kalibrasi.ino` dan pilih board yang **sesuai label ESP32 kalian**. Matikan daya motor, lalu upload. Catatan: saat firmware di-upload atau ESP32 di-reset, keadaan pin motor belum tentu aman. **Daya motor harus mati.**
2. Tutup Serial Monitor, karena port hanya bisa dipakai satu program.
3. Di MATLAB, pindah ke folder `matlab` di repo ini. `serialportlist` menampilkan port yang tersedia.
4. Jalankan (ganti `COM5` dan nama sesi; tanpa argumen, port dipilih dari daftar):
   ```matlab
   lab_kalibrasi('COM5', '2026-12-06_alat2');
   ```
   Menu berjalan di Command Window. Setiap uji membuka jendela grafik real-time (cx, ct, duty, fase). Untuk berhenti: tombol **STOP** atau **SPASI** di jendela grafik (jendela itu harus aktif), atau Ctrl+C di Command Window. Setelah uji, fokus kembali ke Command Window untuk pertanyaan berikutnya.

**Gunakan nama sesi berbeda untuk setiap alat.** Di log lama, dua uji pertama ternyata berasal dari alat lain yang rusak, sehingga datanya tercampur. Pakai sesi baru juga jika mekanik, skala, atau kabel berubah.

Jangan menutup `lab_kalibrasi` di tengah pengambilan data. Membuka port biasanya me-reset ESP32, sehingga **titik nol, batas, dan tanda hilang**. Jika itu terjadi, ulangi menu 1, 2, dan 6. Menu 5 selalu mengatur ulang θ = 0. CAP dan TSTOP juga kembali ke nilai awal.

## 4. Cara mencari setiap nilai

Urutan: **11 → 1 → 2 → 3 → 4 → 5 → 6 → 7 → 8 → 10**. Menu 9 dipakai untuk menaikkan CAP. Menu 11 (ukuran fisik) tidak memakai motor dan bisa dilakukan kapan saja dalam sesi yang sama. Setelah menu 3–5, kalian sudah bisa menjalankan MATLAB untuk memeriksa data awal sebelum menyalakan motor.

### 4.1 Tanda encoder — menu 1
**Dicari:** tanda `sx` dan `st`, supaya arah di program sama dengan konvensi.

1. Geser cart ke arah B, 3 kali.
2. Dorong ujung bawah batang ke arah B sekitar 20° dan tahan, 3 kali.

Program menghitung $s=+1$ jika count bertambah dan $s=-1$ jika berkurang. **Layak jika** ketiga percobaan punya tanda sama dan perubahannya minimal 20 count. Jika tandanya berubah-ubah, periksa kabel kanal A/B, jangan membalik tanda di program.

### 4.2 Rel dan batas aman — menu 2
**Dicari:** panjang rel, batas aman, dan titik tengah.

1. Dorong cart pelan ke ujung A sampai mentok. Posisi ini menjadi $x=0$.
2. Geser ke B sampai cart mulai terasa **ringan** → `aman_A`.
3. Geser terus, lalu berhenti **tepat sebelum terasa berat** → `aman_B`.
4. Dorong ke ujung B → `ujung_B`.
5. Kembali ke ujung A sebanyak 3 kali untuk melihat pengulangan titik nol.

$$x_{ref}=\frac{x_{aman,A}+x_{aman,B}}2,\qquad X=\frac{x_{aman,B}-x_{aman,A}}2$$

Batas aman **bukan** ujung fisik rel. Di ujung, cart macet dan motor tidak bisa mengeluarkannya tanpa bantuan tangan. Jika ragu, pilih batas yang lebih dalam. Sebaiknya perbaiki dulu penyebab macet (kelurusan rel, sabuk, pulley, bearing, kotoran), karena tiap mm rel sangat berguna untuk swing-up dan balancing.

### 4.3 Skala cart — menu 3
**Dicari:** meter per count ($k_x$).

1. **Jangan mulai tanpa penggaris.** Tempel penggaris di rel dan pilih satu garis tepi cart sebagai penunjuk.
2. Pilih minimal 5 posisi yang tersebar. Di setiap posisi: **geser cart, baca penggaris, ketik angkanya dalam mm (bukan nomor titik), lalu Enter**. Angka harus **membesar ke arah B**.
3. Ambil data maju lalu mundur, minimal 2 putaran, untuk melihat pengaruh backlash.

MATLAB mencari garis terbaik: $x_{penggaris}=k_x\cdot count+x_0$. $x_0$ dipakai karena nol penggaris tidak harus sama dengan ujung A.

Program dan MATLAB **menolak** data jika:
- angka penggaris atau count tidak berubah;
- count tidak bertambah saat angka penggaris membesar;
- sisa terbesar melebihi **1 mm dan juga 5% rentang pengukuran**. Batas ini hanya untuk menemukan data yang jelas salah, **bukan batas kelayakan**.

Jika ditolak di menu 3, data disimpan di `titik_skala_x_gagal.csv` dan **tidak dipakai MATLAB**. Data yang terputus di tengah, misalnya karena Ctrl+C, juga disimpan di sana. Perbaiki penyebabnya, lalu ulangi menu 3. Jika programnya tertutup, atau data baru tidak cocok dengan titik yang sudah tersimpan, gunakan **sesi baru**. Jika count tetap sama padahal cart digeser, **jangan lanjut ke uji motor**.

**Layak jika** ada minimal 5 posisi dan sisa terbesar ≤ 1 mm. Jika sisanya lebih, cek cara membaca penggaris, selip, dan backlash. Rumus lama `27.5/981.84` tidak dipakai. Jangan mengulang menu 2 di tengah pengambilan menu 3, karena titik nolnya bisa bergeser.

### 4.4 Skala sudut — menu 4
**Dicari:** radian per count ($k_\theta$).

1. Tahan cart dan tentukan tanda acuan. **Arah +** berarti ujung bawah batang **mulai** bergerak ke B.
2. Saat program menanyakan jumlah putaran, ketik angkanya saja (misalnya 5). **Jangan putar batang dulu.**
3. Ikuti langkah berikut. Tepatkan batang di tanda, baru tekan Enter. Contoh untuk 5 putaran:

   | Langkah | Yang dilakukan | Posisi dari awal |
   |---|---|---|
   | 0 | Tepatkan batang di tanda acuan | 0 |
   | 1 | Putar **5 kali ke arah +** | +5 |
   | 2 | Putar **balik 5 kali ke arah −** | 0 |
   | 3 | Putar **5 kali lagi ke arah −** | −5 |
   | 4 | Putar **balik 5 kali ke arah +** | 0 |

   **Target dihitung dari posisi awal, bukan putaran tambahan.** Kembali ke 0 berarti batang harus diputar balik; jangan hanya tekan Enter.
4. Jika salah putar, ketik `u` lalu Enter untuk mengulang dari awal. Jika langkah terakhir sudah telanjur di-Enter, ambil percobaan baru.
5. Ambil minimal **2 percobaan yang layak**.

Setiap percobaan punya nomor sendiri. Data dari percobaan yang gagal atau dibatalkan **tetap disimpan**, tetapi tidak dipakai MATLAB. Data sesi lama tetap bisa diperiksa MATLAB, tetapi percobaan baru harus memakai **sesi baru**.

$$k_\theta=\frac{2\pi N}{\Delta count}$$

Memakai 5 putaran memperkecil pengaruh kesalahan menepatkan tanda dibanding 1 putaran. Untuk memeriksa satu percobaan, count/putaran dihitung dari selisih count di $+N$ dan $-N$, dibagi $2N$. Untuk nilai akhir, MATLAB mencocokkan satu garis melalui nol ke semua percobaan yang layak.

**Satu percobaan layak jika** kelima langkah lengkap, count bertambah ke arah +, dan error tiap langkah ≤ **0,05 putaran (18°)**. Batas ini hanya untuk menemukan salah putar, **bukan ukuran ketelitian**, jadi tetap tepatkan batang di tanda. Jika hasil antar percobaan berbeda lebih dari 2%, skala sudut dianggap belum terukur.

Salah hitung yang selalu sama **tidak terdeteksi**, misalnya selalu memutar 10 kali saat diminta 5. Karena itu, bandingkan juga dengan label encoder: pada mode 4×, hasilnya 4 × PPR jika encoder terpasang langsung di poros batang.

### 4.5 ω, redaman, dan posisi nol — menu 5
**Dicari:** $\omega$, $b$, $f_p$, dan konsistensi posisi diam. Data ini juga memberi $c=\omega^2/g$ dan periode sudut kecil $T=2\pi/\omega$.

**Mengunci cart:** duty 0 belum tentu mengunci cart. **Matikan daya motor**, lalu klem cart ke rel atau rangka. Jangan menjepit sabuk atau batang. Firmware merekam **kedua encoder**, dan MATLAB menolak data jika cart bergeser lebih dari 0,5 mm. Lihat juga secara langsung, karena encoder yang terlepas pun akan terbaca diam.

1. Diamkan batang, lalu Enter. Posisi ini menjadi $\theta=0$.
2. Simpangkan **10–15°** dan **tahan**, lalu Enter.
3. Setelah muncul `MEREKAM`, tahan sekitar 1 detik, lalu lepaskan **tanpa mendorong**.
4. Setelah perekaman selesai, tunggu batang berhenti **sendiri**, baru tekan Enter. Ini untuk mengecek gesekan di titik nol.
5. Ulangi 5 kali, dengan sisi simpangan bergantian.

**Perbedaan dari cara lama:** skrip lama bisa mulai menghitung saat batang masih dipegang. Skrip baru mencari kapan batang dilepas, **membuang setengah ayunan pertama**, lalu mencocokkan model nonlinear berikut ke semua titik data:
$$\ddot\theta=-\omega^2\sin\theta-b\dot\theta-f_p\,\mathrm{sgn}(\dot\theta)$$

Di kode, `sgn` dihaluskan dengan `tanh`. Periode tiap siklus juga ditampilkan, sehingga siklus yang terlewat langsung terlihat.

**Redaman bergantung amplitudo.** Jika ada ≥ 3 ayunan, dengan amplitudo terbesar ≥ 20° dan ≥ 2× amplitudo terkecil, `identifikasi` memfit satu model untuk semua ayunan dengan suku tambahan $b_2\dot\theta|\dot\theta|$. $b_2$ hanya dipakai jika AIC turun lebih dari 10; jika tidak, $b_2=0$. Nilai $b$, $f_p$ (dan $b_2$) dari model bersama inilah yang disimpan, karena berlaku di seluruh rentang amplitudo. Simulasi memakai $b_2$; model linear tidak terpengaruh karena suku ini nol di titik kerja. Menu 5 manual (10–15°) tidak memenuhi syarat ini, jadi $b$ dan $f_p$ dari menu 5 hanya berlaku pada amplitudo kecil.

**Layak jika** periode antar siklus konsisten (simpangan baku ≤ 2%), model dan data berhimpit di `ayun.png`, dan ω antar ulangan mirip. Teori batang seragam 0,32 m (T = 0,9266 s) hanya **pembanding**. Jika berbeda jauh tetapi datanya konsisten, cek panjang dari poros, distribusi massa, dan bagian lain yang ikut berputar. Jangan mengganti hasil ukur dengan nilai teori.

Perbedaan posisi diam juga penting. Jika posisi diam berbeda-beda karena gesekan, titik tegak ikut bergeser dan cart bisa ikut menjauh dari tengah.

### 4.6 Arah motor — menu 6
**Dicari:** tanda `sm`, supaya duty positif menggerakkan cart ke +x. Letakkan cart di **tengah** batas aman.

Duty dinaikkan perlahan (0,2 per detik), dan motor direm setelah cart bergerak 40 count. Kedua arah harus diuji:

| Hasil | Tindakan |
|---|---|
| Keduanya benar | Selesai |
| Keduanya salah | Program membalik tanda motor, lalu menguji ulang. **Kabel tidak diubah.** |
| Hanya satu yang salah | Berhenti. Cek IN1/IN2, driver, dan encoder |
| `TIDAK_BERGERAK` | Cek daya, jumper ENA, kabel, mekanik, dan encoder. Baru setelah itu naikkan CAP sedikit demi sedikit (menu 9) |

### 4.7 Deadzone, motor, gesekan, dan jarak berhenti — menu 7 dan 8

**Ada dua jenis deadzone:**

| Simbol | Arti | Sumber data |
|---|---|---|
| $u_b$ | Input saat cart **mulai** bergerak dari diam | Menu 7 |
| $d_0$ | Titik nol peta motor: duty saat kecepatan tunak 0 (ekstrapolasi) | Menu 8 |

**Menu 7 — $u_b$:** pilih minimal 5 posisi di daerah aman, dengan 5 ulangan per arah. Duty naik 0,13 per detik; MATLAB mengambil nilainya saat cart sudah bergerak 12 count. Skrip juga menguji pengaruh posisi dengan *leave-one-out*. **Pakai kompensasi berdasarkan posisi hanya jika skrip menunjukkan bukti dan hasilnya terulang pada data baru.** Data `TIDAK_BERGERAK` tidak ikut rata-rata, sehingga hasilnya bisa terlihat lebih kecil dari kenyataan. Perbaiki mekanik atau persempit batas aman, lalu ulangi.

**Menu 8 — peta motor (sejak 9 Des 2026).** Data alat2_04 menunjukkan bahwa satu set $K$, $u_c$, $\tau$ tidak cukup: kecepatan tunak tidak linear terhadap duty, dan konstanta waktu naik bersama kecepatan (sekitar 20 ms di duty 0,65 sampai 65 ms di duty 1). Fit gabungan model lama memberi $\tau$ = 4,8 ms karena ikut mencocokkan fase saat cart melambat di titik berat. Sekarang **setiap step difit sendiri**:

$$x(t)=V\left[s-T\left(1-e^{-s/T}\right)\right],\qquad s=\max(t-t_d,0)$$

Hanya **fase percepatan** yang dipakai, yaitu sampai kecepatan (selisih 20 ms) turun lebih dari 10% dari puncaknya. Hasil per tingkat duty dirata-rata menjadi tabel per arah: duty → kecepatan tunak $V$ dan konstanta waktu $T$ (`motor_duty_*`, `motor_v_*`, `motor_tau_*` di `parameter.json`). Titik pertama tabel adalah $d_0$, hasil ekstrapolasi garis dua tingkat terendah. Model motor menyala di simulasi dan firmware menjadi $\dot v = (V(u)-v)/T(u)$ dengan interpolasi linear (`pendulum.peta_motor`). $x$ di sini adalah jarak dari posisi awal; program mencocokkan **posisi**, bukan kecepatan yang sangat terpengaruh kuantisasi encoder.

1. Pilih minimal **3 nilai duty** yang membuat cart bergerak, dari kecil ke besar sampai duty yang dipakai swing-up. Kecepatan tunak harus naik bersama duty; jika tidak, ada titik berat di jalur step.
2. Mulai dengan duty paling kecil dan waktu singkat, misalnya 150–200 ms. Baru perpanjang atau naikkan duty jika jarak berhenti aman.
3. Ambil minimal **3 ulangan** per duty dan arah. Jalankan dua rangkaian: **direm** untuk jarak berhenti, dan **dilepas (coast)** untuk gesekan. Pada rangkaian coast, motor harus mati karena waktu habis, bukan karena batas. Pakai waktu singkat dan sediakan ruang berhenti yang cukup.
4. **Tunggu batang benar-benar diam sebelum setiap uji.** Data yang sama dipakai untuk mencari $c$.
5. Naikkan CAP bertahap di menu 9. **Jangan langsung ke 1.**
6. Usahakan step **mulai di bagian rel yang sama dengan daerah kerja kendali** (sekitar tengah). Pada alat2_04, semua step arah + mulai di sekitar 41 mm dari ujung A, dekat titik berat (57 mm), sehingga $d_0$ arah + (0,50) lebih besar dari $u_b$ di tengah (0,36).

**Cek hasil:** `identifikasi` mencetak $V$, $T$, delay, dan RMSE setiap step, tabel peta, serta RMSE model tabel untuk data latih dan **validasi** (ulangan terakhir tiap kelompok tidak dipakai membuat tabel). Lihat `motor.png`: garis merah (model peta) harus menempel pada data di fase percepatan. Jika error validasi lebih dari 2× error latih, cek apakah step validasinya mulai di posisi lain (deadzone bergantung posisi).

**Jarak berhenti:** MATLAB membandingkan jarak pengereman dengan kecepatan saat motor dihentikan, lalu menyarankan TSTOP (faktor aman 1,5 + 20 ms, minimum 80 ms). Saran ini hanya berlaku untuk kecepatan yang sudah diuji. Naikkan duty dengan TSTOP lama, dan **jangan kurangi TSTOP** hanya karena hasil pada duty rendah.

**Gesekan saat coast:** setelah motor dilepas, $\dot v=-f_c-f_vv$. Nilai ini dipakai simulasi saat duty 0. Saat motor menyala, gesekan sudah termasuk di peta $V$, jadi pembagian $u_c$ menjadi bagian gesekan dan driver ($\rho$) tidak dipakai lagi sejak 9 Des 2026.

### Mengapa duty, bukan nilai PWM?
Semua input motor dinyatakan sebagai **duty cycle** $u\in[-1,1]$, termasuk $u_b$, titik duty peta motor, CAP, dan batas teruji. Nilai timer hanya dipakai di fungsi `motor()` pada firmware:

$$n=\mathrm{round}(|u|\cdot 2^{B}),\qquad u_{\text{timer}}=\mathrm{sign}(u)\,\frac{n}{2^{B}}$$

$B$ adalah jumlah bit PWM. Driver ESP32 mengubah $n=2^B-1$ menjadi 100%, jadi nilai itu dihindari. Duty di log adalah **$u_{\text{timer}}$**, yaitu duty sebenarnya setelah pembulatan, dan nilai inilah yang dipakai MATLAB.

Dengan duty, rumus dan gain tidak bergantung pada resolusi PWM. Namun, deadzone tetap bisa berubah jika **frekuensi PWM, tegangan catu daya, atau driver** berubah. Karena itu, menu 1 menyimpan frekuensi (saat ini 1000 Hz) dan resolusinya (8-bit = 256 tingkat). Firmware kendali **tidak bisa dikompilasi** jika frekuensi atau resolusinya berbeda. Jika salah satunya diubah, ulangi kalibrasi.

**Pengaruh batang terhadap cart (opsional, disarankan):** ulangi sebagian uji step **tanpa batang** di sesi terpisah, tanpa perubahan lain. Sesi ini juga perlu menu 1, 2, 3, 4, dan 6. Lewati menu 5. Bandingkan peta motor ($V$ dan $T$ per duty). Jika perbedaannya lebih besar dari sebaran antar ulangan, reaksi batang di data step cukup besar untuk diperhitungkan.

### 4.8 c dan pengecekan tanda θ — dihitung dari menu 8
**Dicari:** pengaruh percepatan cart terhadap batang. Saat cart mulai dipercepat ke +x dari keadaan diam, batang yang menggantung harus tertinggal ke arah −x:

$$\ddot\theta(0)=-c\,\ddot x(0)\quad\Rightarrow\quad\theta\text{ awalnya menjadi negatif}$$

Percepatan dari encoder sangat terpengaruh noise. Karena itu, MATLAB memakai $r=\dot\theta+c\cos\theta\,v$, sehingga hanya butuh **kecepatan** cart:

$$\dot\theta=r-c\cos\theta\,v$$
$$\dot r=-\omega^2\sin\theta-b\dot\theta-f_p\,\mathrm{sgn}(\dot\theta)-c\sin\theta\,\dot\theta v$$

| Hasil | Arti |
|---|---|
| $c>0$ dan selisih dari $\omega^2/g$ ≤ 10% | Tanda dan skala saling cocok |
| $c>0$, selisih > 10% | Cek skala, klem saat uji ayun, dan selip |
| **$c\le0$** | **Tanda x dan θ tidak cocok. Ulangi menu 1, jangan lanjut ke balancing** |

Jadi tanda θ dicek **dua kali**: dengan dorongan tangan dan dengan gerakan motor.

### 4.9 Hitungan encoder yang hilang — menu 10
Setelah uji motor, **matikan daya motor**, lalu dorong cart lagi ke ujung A dengan cara yang sama. Hasilnya harus berada di dalam sebaran `nol_ulang` dari menu 2. Jika tidak, encoder mungkin kehilangan hitungan atau sabuk selip. Perhatikan juga angka **transisi ilegal** setelah setiap uji; seharusnya 0. Angka 0 saja **belum membuktikan** tidak ada hitungan yang hilang, jadi menu 10 tetap diperlukan.

### 4.10 Ukuran fisik M, m, L, l — menu 11
**Dicari:** besaran untuk model dua arah ([docs/model_dinamika.md](model_dinamika.md)). Tanpa keempatnya, MATLAB menolak merancang pengendali.

- **M**: lepas batang, timbang cart beserta semua yang ikut bergerak lurus dengannya. Sabuk dan rotor motor tidak ditimbang; pengaruhnya diuji lewat variasi parameter.
- **m**: timbang batang beserta poros/baut yang ikut berputar.
- **L**: panjang batang dari sumbu poros ke ujung bawah.
- **l**: letakkan batang di tepi tajam sampai seimbang; ukur dari titik seimbang ke sumbu poros. Jangan memakai L/2 kecuali batang benar-benar seragam.

Setiap besaran diukur 3 kali; program memperingatkan jika sebarannya lebih dari 5%. Hasil masuk ke `konfig.json` dan `titik_fisik.csv`. Pemeriksa silang di MATLAB: $J_p = mgl/\omega^2$ dari ayunan dibandingkan dengan $mL^2/3$, dan $ml/J_p$ dibandingkan dengan `c_ukur`.

## 5. Mengolah data di MATLAB

Buka folder `matlab` di repo ini dengan MATLAB:

```matlab
P = identifikasi('../data/2026-12-02_alat1');
```

Hasilnya ada di `data/<sesi>/hasil/`: `parameter.json`, `ayun.png`, `deadzone.png`, `motor.png`, dan `kopling.png`. **Periksa setiap grafik dan peringatan merah.** Parameter yang belum punya data akan muncul di `BELUM DIUKUR`, tidak diisi otomatis.

Setelah lengkap:

```matlab
simulasi_swingup('../data/2026-12-02_alat1/hasil/parameter.json');
```

Untuk belajar sebelum ada data (semua angkanya **karangan**):

```matlab
simulasi_swingup('contoh');         % rel contoh
simulasi_swingup('contoh', 0.058);  % setengah rel 58 mm
```

Simulasi bisa memakan waktu beberapa menit. Programnya:
1. Merancang C1 (DLQR + EMA) dan C2 (DLQR + observer), lalu mengecek pole **sistem lengkap**.
2. Menguji balancing dari dekat posisi tegak dengan gangguan dari kedua arah.
3. Mencari parameter swing-up yang berhasil untuk C1 **dan** C2, lalu mengujinya dengan 9 variasi parameter (ω ±3%, kecepatan peta ±10%, deadzone peta ±10%, redaman 2×, T peta 1,3×, massa cart 1,15×).
4. Menampilkan waktu menangkap batang, jarak cart, dan duty.

Duty dibatasi sampai **nilai tertinggi yang teruji di kedua arah**. Simulasi juga memakai batas jarak berhenti (TSTOP) dan batas energi seperti di firmware. Pengaman lain tidak disimulasikan.

Swing-up memakai target posisi cart:

$$x_r=A\,\mathrm{sat}(-3E_n)\,\mathrm{sgn}(\dot\theta_p\cos\theta_p),\qquad u_1=k_p(x_r-x)$$

$x$ diukur dari tengah rel, dan $\theta_p,\dot\theta_p$ adalah prediksi sesaat ke depan. $u_1$ adalah kecepatan tunak yang diminta (m/s); duty dihitung dari invers peta motor, dan $\tau_{sw}$ = $T$ peta motor pada duty teruji. Pindah ke balancing terjadi jika $|\phi|$ kecil, posisi cart aman, dan:

$$\left|\phi+\frac{\dot\phi}\omega-\frac{c\,v}{\omega(1+\omega\tau_{sw})}\right|<0{,}7\,\frac{c\,v_{maks}}{\omega(1+\omega\tau_{sw})}$$

**Batas simulasi:** peta motor diukur dengan batang menggantung dan di bagian rel tempat step dimulai (deadzone yang bergantung posisi tidak dimodelkan), dan efek delay motor, sabuk lentur, serta noise selain kuantisasi belum dimodelkan. Delay dari identifikasi juga belum dipakai. Berhasil di simulasi adalah **syarat untuk mulai mencoba**, bukan jaminan di alat.

## 6. Rencana sesi lab

| Waktu | Pekerjaan | Boleh lanjut jika |
|---|---|---|
| **Rabu, 2 Des** | Foto label dan wiring, cek kelistrikan, menu 1–5, lalu `identifikasi` | Skala, rel, dan ayunan layak |
| **Rabu, jika semua syarat terpenuhi** | Menu 6 | Kedua arah benar |
| **Kamis, 3 Des** | Menu 7–10, lalu `identifikasi` | $c>0$ dan sesuai, validasi motor layak, jarak berhenti aman |
| **Setelah data lengkap** | `simulasi_swingup` dengan parameter terukur | C1 dan C2 berhasil dan tahan terhadap variasi |
| **Sabtu–Minggu, 5–6 Des** | Ulangi data yang lemah; uji firmware kendali dengan motor mati, lalu balancing | Pemeriksaan sebelumnya lulus |

## 7. Catatan untuk laporan

Simpan untuk setiap parameter: metode, jumlah ulangan, rata-rata ± simpangan baku, grafik model vs data, RMSE fitting, dan RMSE validasi. Simpan juga data yang gagal beserta alasannya. Rubrik meminta pengujian tiap komponen, data CSV, dan alasan teknis dari hasil uji:

| Komponen | Bukti |
|---|---|
| Encoder cart | Menu 1, 3, dan 10 |
| Encoder sudut | Menu 1, 4, dan 5 |
| Motor + driver | Menu 6, 7, dan 8 |
| Catu daya | Tegangan tanpa beban dan saat motor bergerak (bagian 3.2) |
| Sistem cart + batang | Hasil $c$ (bagian 4.8) |
