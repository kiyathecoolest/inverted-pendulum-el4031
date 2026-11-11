# ESP32 Pendulum LQR - versi awal berdasarkan GitHub

## Apa yang sudah dikerjakan
Paket ini mengimplementasikan LQR diskrit dan observer pada ESP32. Berbeda
sama sekali dari starter MOCK sebelumnya: u dihitung dari state dan gain,
dan mode SIM menggerakkan model nonlinear berdasarkan u yang tersaturasi.
Ini baseline pengembangan, bukan controller hardware yang sudah tervalidasi.

Sumber: model_inverted_pendulum_lab.m dari ZIP inverted-pendulum-el4031-main.
Tidak menggunakan modelling.slx karena snapshot itu masih mempunyai kesalahan
persamaan/wiring. Tidak mencampurkan model input gaya dengan model input PWM.
Massa cart 0.32 kg dan batang 0.175 kg belum memengaruhi model motor orde satu
ini. Tidak ada klaim bahwa perubahan massa otomatis meningkatkan akurasinya.

## Konsep
State s=[x, v, theta, omega]. x dalam meter, v m/s, theta radian dari tegak,
omega rad/s. Target semua state nol: cart di tengah, batang tegak dan diam.
Model nonlinear asal:
  x_dot = v
  v_dot = (Kv*u-v)/tau
  theta_dot = omega
  omega_dot = (3g/(2L))*sin(theta) - (3/(2L))*v_dot*cos(theta) - b*omega
u adalah PWM signed ternormalisasi [-1,1], bukan gaya newton.
Kv=0.03787 m/s, tau=0.05 s, L=0.32 m, b=0.05 /s, g=9.81 m/s^2.
tau dan b MASIH ASUMSI; b bukan gesekan cart dari params_pendulum.m.
Model menyederhanakan pengaruh balik pendulum pada cart. Validasi motor
berbeban tetap diperlukan. Kv dianggap kecepatan steady-state input penuh
sesuai komentar script, tetapi kondisi pengukurannya perlu dikonfirmasi.

Linearisasi di posisi tegak -> diskretisasi ZOH Ts=0.01 s -> DARE/dlqr.
Bobot sama secara numerik dengan GitHub:
 Q=diag([1/(0.275/2)^2,0,1/(5*pi/180)^2,0]), R=1.
Ini desain discrete LQR dengan bobot tersebut, bukan sekadar menyalin gain
continuous lqr. Gain awal:
 K=[-6.78545136,-53.44259712,-103.84983736,-15.17684538].
 u_requested = -K*s_est; u_applied = saturasi/kuantisasi driver.
Gain negatif konsisten dengan konvensi model; jangan mengganti tanda tanpa
memeriksa arah fisik sensor dan motor.

Observer predictor:
 s_est(k+1)=Ad*s_est(k)+Bd*u_applied(k)+Lobs*(y(k)-C*s_est(k)).
Pengukuran y=[x,theta]; kecepatan diestimasi. Observer memakai input setelah
saturasi. Pole observer dipilih exp([-12,-14,-16,-18]*Ts), masih perlu evaluasi
noise, resolusi encoder dan mismatch. Tidak ada LQI/integrator pada versi ini.

## Isi paket
- PendulumLQR/PendulumLQR.ino: state machine, loop 100 Hz, arm/stop, CSV.
- Config.h: pilihan SIM/REAL, pin dan skala hardware, batas operasi.
- ModelGains.h: Ad, Bd, K dan observer yang dihitung, bukan gain tebakan.
- Control.h: LQR, observer dan simulator nonlinear RK4.
- Hardware.h: backend opsional dua encoder quadrature + driver PWM/DIR/ENABLE.
- monitor.py: logger komputer + heartbeat, tidak auto-arm.
- design/design_and_test.py: regenerasi gain dan pengujian numerik; NumPy/SciPy.
- design/verify_in_matlab.m: periksa model dan gain di MATLAB.
- validation.json: hasil uji numerik offline, bukan data eksperimen.

## Coba sekarang tanpa plant
1. Ekstrak ZIP. Buka PendulumLQR/PendulumLQR.ino. Semua .h harus tetap dalam
   folder yang sama dengan .ino.
2. Arduino IDE: pasang paket esp32 by Espressif Systems versi 3.x. Pilih board
   berdasarkan label modul sebenarnya, bukan berdasarkan foto mekanik.
3. Biarkan REAL_HARDWARE=0. Tidak ada GPIO motor/sensor diakses pada mode ini.
   Gunakan USB board saja; supply motor terlepas. Upload kemudian buka Serial
   Monitor 115200 baud. Kode belum di-build memakai toolchain ESP32 di sini.
4. Saat awal STOP, simulasi berada pada x=0, theta=0.5 derajat. Kirim a.
   CSV source=SIM, mode=LQR. Sudut berkurang menuju nol dan cart kembali.
5. Kirim s untuk berhenti. r mereset simulasi; o memilih observer, f memilih
   state asli simulator sebagai pembanding. Ganti pilihan ketika STOP, lalu a.
6. +/- memberi pulsa terbatas 0.10 selama 250 ms; setelah pulsa selesai STOP.
   Mode ini untuk memeriksa jalur u, bukan data identifikasi hardware.
SIM sengaja membeku saat STOP. Ini memudahkan start pengujian, bukan simulasi
fisika yang terus berjalan. Tidak ada sinus data tiruan dari starter lama.
Simulasi hanya maju satu langkah Ts per tick; overrun menghentikan run.

## Logging komputer
Pasang Python dan jalankan:
  python -m pip install pyserial
  python monitor.py COM5 --output hasil.csv
Ganti COM5 sesuai port. Tutup Serial Monitor terlebih dahulu. Monitor mengirim
heartbeat h tiap 100 ms, tetapi tidak arm otomatis. Ketik a Enter untuk arm,
s Enter stop, q Enter keluar. Saat keluar monitor mengirim stop.
Jika header CSV tidak terlihat, reset board sesudah membuka monitor.
Logging 10 Hz, loop kendali 100 Hz. Data SIM harus dilabel sebagai simulasi.
Timestamp adalah waktu firmware; SIM membeku ketika STOP. dropped_logs
mencatat data yang tidak dikirim karena buffer TX kurang. dt_us untuk melihat
jitter sampling. u_applied adalah perintah yang diberikan, bukan pengukuran
tegangan/gaya aktual. v_est dan omega_est bukan pembacaan sensor langsung.

## Menyesuaikan dengan hardware lab
Backend nyata disediakan untuk asumsi berikut SAJA:
- dua encoder quadrature A/B (posisi cart dan poros pendulum), decode x4;
- driver dengan satu PWM, DIR, dan ENABLE;
- input tombol stop normally-closed ke GND, INPUT_PULLUP: HIGH berarti stop.
Jika driver/sensor berbeda (potensiometer, SPI, dua PWM, IN1/IN2 dll), ubah
Hardware.h. Pin saja tidak cukup. ESP32 tidak boleh langsung memberi daya motor.

Sebelum REAL: identifikasi board/driver/sensor, skala, tegangan logika 3.3 V,
pin yang valid, arah putaran, fungsi coast/brake, PWM/dead time driver, travel
aktual cart serta penghentian fisik. Pastikan driver disabled saat boot/reset
melalui hardware, bukan hanya program. Software stop bukan emergency stop
independen: loop hang dan encoder terlepas yang tampak diam belum terdeteksi.

Isi Config.h:
 CART_A/B, ANGLE_A/B, PWM, DIR, ENABLE, ESTOP (semua unik dan sesuai board).
 METERS_PER_COUNT = perpindahan cart terukur / perubahan hitungan x4.
 RADIANS_PER_COUNT = 2*pi / hitungan x4 per putaran pada poros pendulum.
Kedua skala signed; sesuaikan tanda agar sama dengan model.
Konfirmasi PWM_HZ/BITS, ENABLE_ACTIVE_HIGH, POSITIVE_DIR_HIGH, X_LIMIT.
Set REVIEWED=true hanya setelah memeriksa hal di atas; REAL_HARDWARE=1
mengaktifkan backend. Static assert mencegah skala kosong/konfigurasi belum
ditinjau. Ini tidak membuktikan wiring benar. Pin input mode INPUT memerlukan
pull-up eksternal bila jenis encoder membutuhkannya.

Tahap lab:
1. Motor power OFF, koneksi USB. Periksa nilai sensor dan arah. Jangan arm.
2. Posisikan cart tepat di tengah dan batang TEGAK, tahan diam. Kirim z untuk
   menetapkan keduanya nol. z bukan homing otomatis dan harus diulang sesudah
   reset. Jangan zero saat batang menggantung lalu mencoba balancing.
3. Uji arah dengan pulsa +/- secara terkendali setelah driver diverifikasi.
   Pulsa berakhir 250 ms, stop jika batas posisi tercapai. Jangan menggerakkan
   motor sebelum nol posisi valid. Gunakan fixture/penanganan batang yang sesuai.
4. Uji respons motor dan bandingkan model, verifikasi sensor dan tanda kopling.
   Jika berbeda, perbarui model dan regenerate seluruh matriks.
5. Dengan monitor.py aktif, dekatkan batang ke tegak dan diam, cart dekat tengah.
   Kirim a; diterima jika |theta|<=1 derajat dan |x|<X_LIMIT. Ini syarat start,
   bukan jaminan pemulihan. Jangan lakukan swing-up dengan firmware ini.
6. Stop saat |x|>=0.10 m, |theta|>=10 derajat, data nonfinite/transisi encoder
   tidak valid, heartbeat terputus >500 ms, atau tick aktif terlambat >15 ms.
   Batas tersebut sementara; sesuaikan dengan jarak fisik dan margin alat.
   Setelah fault tidak restart otomatis: perbaiki kondisi dan arm kembali.
Observer direset dengan posisi/sudut saat arm dan asumsi kecepatan nol.
Karena itu batang/cart harus diam ketika mulai. Mode f hanya untuk SIM:
perbandingan hardware tanpa observer butuh metode pengukuran kecepatan sendiri.

## Hasil uji dan batas kesimpulan
Model nonlinear nominal diuji 10 detik, ZOH 10 ms, input +/-1, full-state dan
observer, posisi awal cart/kecepatan nol. 0.5 dan 1 derajat pulih; 1.5, 2, 3
melewati batas 10 derajat. Lihat validation.json. Ini bukan bukti robustness
terhadap noise, delay, gesekan aktual, backlash atau variasi parameter.
Max magnitudo pole closed-loop linear sekitar 0.997249 (<1), tetapi saturasi
membuat daerah pemulihan kecil. Jangan mengklaim plant stabil global.
Lintasan diberi stop threshold dalam firmware; bukan model tumbukan ujung rel.
Asumsi motor lambat dalam model merupakan hal utama yang perlu diperiksa.

## Mengubah desain
Jalankan design_and_test.py setelah mengubah parameter desain; ModelGains.h
akan ditulis ulang. Ts, Ad, Bd, K dan OBS harus berubah bersama. Ts 10 ms adalah
pilihan pengembangan awal, belum hasil identifikasi hardware. MATLAB script
untuk cross-check; hasil pole placement multi-output dapat berbeda numerik
meski pole sama. Perhitungan controller tetap dilakukan offline, ESP hanya
perkalian matriks dan pembacaan sensor. LQI bisa ditambahkan nanti setelah
baseline ini diperiksa, beserta anti-windup; bukan sekadar ganti gain K.

Referensi API resmi:
https://docs.espressif.com/projects/arduino-esp32/en/latest/api/ledc.html
https://docs.espressif.com/projects/arduino-esp32/en/latest/api/gpio.html
https://docs.espressif.com/projects/arduino-esp32/en/latest/api/serial.html

## Pemeriksaan implementasi yang sudah dijalankan
Kompilasi C++ host dengan stub API Arduino, untuk cabang SIM dan REAL.
Tes SIM: convergence 0.5 deg, full-state/observer, stop, reset, timing overrun,
pulse timeout, batas posisi. Tes REAL dengan mock GPIO: arm ditolak sebelum
zero, heartbeat timeout, dan stop input menonaktifkan enable.
Ini bukan kompilasi toolchain ESP32 atau pengujian electrical/hardware.
Arduino IDE Verify dan pengujian board tetap diperlukan.
