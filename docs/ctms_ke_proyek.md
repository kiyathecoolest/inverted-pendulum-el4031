# Dari CTMS ke Proyek Ini

Acuan: *Control Tutorials for MATLAB and Simulink, Inverted Pendulum: Digital Controller Design* (CTMS). CTMS berhenti di simulasi linear MATLAB. Proyek ini memakai urutan desain yang sama, lalu meneruskannya ke ESP32 dan data eksperimen.

Skrip yang menjalankan semua langkah CTMS dengan model dan gain proyek:

```matlab
kontrol_digital('contoh')                 % angka karangan, untuk belajar
kontrol_digital('../data/<sesi>')         % rancangan yang sama dengan yang diekspor
```

Gambar tersimpan di `data/<sesi>/hasil/kontrol_digital/`.

## Peta langkah

| Langkah CTMS | Perintah CTMS | File proyek | Berjalan di | Siapa |
|---|---|---|---|---|
| Parameter sistem | `M, m, b, l, I` | `matlab/lab_kalibrasi.m` → `data/<sesi>/` → `identifikasi.m` → `hasil/parameter.json` | ESP32 + MATLAB | A |
| Model kontinu | `ss(A,B,C,D)` | `+pendulum/model_linear.m` | MATLAB | A |
| Model diskrit | `c2d(sys,1/100,'zoh')` | `model_linear.m` (`expm`, sama dengan `c2d`) | MATLAB | A |
| Controllability / observability | `rank(ctrb)`, `rank(obsv)` | `kontrol_digital.m` bagian 3, `analisis_observer.m` bagian 1 | MATLAB | A |
| Kriteria desain | ts < 5 s, tr < 0.5 s, \|φ\| < 20°, ess < 2% | Task 5, `docs/design_specs.md` | — | B |
| LQR | `dlqr(A,B,Q,R)`, `Q = C'*C` lalu dituning | `+pendulum/rancang.m` (Q, R aturan Bryson) | MATLAB | B |
| Precompensator | `Nbar` (coba-coba) | Hanya analisis di `kontrol_digital.m`; di alat $x_{\text{ref}}$ = tengah rel, r = 0 | MATLAB | B |
| Observer | `eig(A-B*K)`, `place(A',C',P)'` | `+pendulum/rancang_observer.m` | MATLAB | C |
| Sistem gabungan | `Ace = [A-BK BK; 0 A-LC]`, `lsim` | `+pendulum/matriks_loop.m`, `kontrol_digital.m` bagian 8 | MATLAB | C |
| *(tidak ada di CTMS)* simulasi nonlinear | — | `+pendulum/simulasi.m`, `simulasi_swingup.m`, `analisis_observer.m`, `uji_ketahanan.m` | MATLAB | A plant, B C1/swing-up, C C2 |
| *(tidak ada)* ekspor gain | — | `simulasi_swingup.m` → `hasil/rancangan.json` → `ekspor_parameter.m` → `firmware/kendali/parameter.h` | MATLAB | C (Task 10) |
| *(tidak ada)* kendali real-time | — | `firmware/kendali/inti.h`: `balancing()` dan `terapkan()` | ESP32 | C (Task 10) |
| *(tidak ada)* log eksperimen | — | `matlab/lab_kendali.m` → `data/<sesi>/kendali/*.csv` | MATLAB | C (Task 12) |
| *(tidak ada)* simulasi vs eksperimen | — | `analisis_eksperimen.m` | MATLAB | C (Task 12) |

## Rumus CTMS di firmware

CTMS menulis observer sebagai matriks `Ace`. Di ESP32 (`inti.h`, `balancing(2, ...)`) rumus yang sama dijalankan setiap $T_s$ = 10 ms dengan `float`:

```
um   = -K * xh                                  // CTMS: u = Nbar*r - K*xh, di alat r = 0
duty = terapkan(um)                             // saturasi + kompensasi deadzone -> umEff
xh   = AD*xh + BD*umEff + L*([x; phi] - [xh0; xh2])
```

`kontrol_digital.m` bagian 9 menjalankan loop ini dengan `single` (float32 seperti ESP32) dan membandingkannya dengan `Ace`. Selisihnya harus sekitar 1e-6, yaitu hanya pembulatan. Jika `parameter.h` sudah diekspor, bagian ini juga mengecek bahwa K, AD, BD, dan L di file itu sama dengan rancangan.

## Perbedaan yang disengaja

| CTMS | Proyek ini | Alasan |
|---|---|---|
| Input gaya F (N) | Duty ternormalisasi `u_model` | Motor diatur dengan duty; deadzone dikompensasi di `terapkan()`, sehingga model linear tetap berlaku |
| Parameter dari rumus fisik | Parameter dari identifikasi data alat | Tidak ada nilai yang diasumsikan |
| Step posisi 0.2 m | Step 30% setengah rel (analisis saja) | Rel terlalu pendek untuk 0.2 m |
| `Nbar` coba-coba | `Nbar` dihitung dari kondisi tunak, dan tidak dipakai di alat | Target cart selalu tengah rel |
| `Q(1,1)=5000, Q(3,3)=100` | Bryson di `rancang.m` | Bobot mengikuti batas rel dan duty alat |
| Pole observer 4–10× (z = −0.2 … −0.23) | `rancang_observer.m`, dipilih dari tabel kompromi `analisis_observer.m` | Noise kuantisasi encoder (W13: 2–4×) |
| `plotyy` | `yyaxis` | `plotyy` sudah usang |
| Hanya linear, observer mulai benar | Ditambah simulasi nonlinear, kuantisasi, noise, dan observer mulai salah | Kondisi alat nyata |
