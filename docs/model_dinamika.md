# Model Dinamika: Cart–Pendulum Dua Arah

Keputusan 5 Des 2026: proyek memakai model Lagrange dua arah dari dokumen *Penurunan Model Inverted Pendulum Cart* (rev). Model lama menganggap batang tidak memengaruhi cart (satu arah). Kode: `matlab/+pendulum/fisik.m`, `model_linear.m`, `simulasi.m`.

Rujukan dokumen itu: Saco 2019 (IFAC-PapersOnLine 52(11), model nonlinear yang sama, sudut dari atas), CTMS Michigan *Inverted Pendulum: System Modeling* dan *State-Space Methods* (model linear yang sama untuk input gaya), Siradjuddin dkk. 2017 (IJMME-IJENS 17(1), motor DC + belt → $k_u$, $b_{em}$), Christensen & Christiansen 2017 (tesis Aalborg §4.3, gesekan Coulomb dihaluskan dengan tanh).

## 1. Model nonlinear

Konvensi proyek: $\theta=0$ menggantung, $\pm\pi$ tegak; $x$ positif ke B; $u$ = duty $-1..1$.

$$
\begin{bmatrix} M_p & ml\cos\theta \\ ml\cos\theta & J_p \end{bmatrix}
\begin{bmatrix} \ddot x \\ \ddot\theta \end{bmatrix}
=
\begin{bmatrix} F_m + ml\sin\theta\,\dot\theta^2 \\ -b_\theta\dot\theta - T_k\tanh(\dot\theta/0.02) - b_2\dot\theta|\dot\theta| - mgl\sin\theta \end{bmatrix}
$$

- Motor menyala (peta tak linear, sejak 9 Des 2026): $F_m = M_p\,(V(u) - \dot x)/T(u)$, dengan $V(u)$ = kecepatan tunak dan $T(u)$ = konstanta waktu dari tabel per arah (`pendulum.peta_motor`). Gesekan saat motor menyala sudah termasuk di $V$. Motor dilepas (duty 0): $F_m = -b_x\dot x - F_{f,lepas}\,\mathrm{sign}(\dot x)$.
- Cart diam dan $|u| < u_b$: gesekan statik menahan cart ($\ddot x = 0$).
- $\Delta(\theta) = M_pJ_p - (ml\cos\theta)^2 > 0$.

Firmware memakai PWM 1 kHz dengan kompensasi deadzone, **bukan** PDM 100 Hz seperti di dokumen rujukan.

## 2. Dari data ke parameter fisik (tanpa tebakan)

| Parameter | Rumus | Data |
|---|---|---|
| $M$, $m$, $L$, $l$ | timbang / ukur, 3 kali | `lab_kalibrasi` menu 11 |
| $M_p$ | $M+m$ | — ($J_m/r^2$ tidak terpisah; diuji lewat variasi `M_cart ×1.15`) |
| $J_p$ | $mgl/\omega^2$ | ayunan bebas, cart diklem (menu 5) |
| $b_\theta$, $T_k$, $b_2$ | $b_{\theta,id}J_p$, $f_{p}J_p$, $b_{2,id}J_p$ | redaman ayunan pada beberapa amplitudo; $b_2=0$ kecuali AIC mendukung |
| $V(u)$, $T(u)$ | fit setiap step, rata-rata per duty; titik nol $d_0$ diekstrapolasi | step motor (menu 8) |
| $u_b$ | duty saat cart mulai bergerak | deadzone (menu 7) |
| $b_x$, $F_{f,lepas}$ | $M_pf_{v}$, $M_pf_{c}$ | step diakhiri coast (menu 8) |

Persamaan cart saja dengan motor menyala adalah $\dot v = (V(u)-v)/T(u)$, persis bentuk yang difit pada setiap step. Model lama $\dot v = (K(u-u_c)-v)/\tau$ dengan satu set $K$, $u_c$, $\tau$ ditinggalkan pada 9 Des 2026: pada alat2_04 kecepatan tunak tidak linear terhadap duty (arah −: 0,09 / 0,13 / 0,26 / 0,55 m/s di duty 0,50 / 0,65 / 0,82 / 1) dan $T$ naik dari sekitar 20 ms ke 65 ms, sehingga fit gabungan memberi $\tau$ = 4,8 ms yang tidak cocok dengan data mana pun. Persamaan batang sama dengan $\ddot\theta = -\omega^2\sin\theta - b\dot\theta - f_p\,\mathrm{sign}\dot\theta - c\cos\theta\,\ddot x$ dengan $c = ml/J_p = \omega^2/g$; `c_ukur` dari data menjadi pemeriksa.

Batasan: peta motor diukur dengan batang menggantung, jadi reaksi batang kecil ikut di data step. Gesekan yang berubah sepanjang rel (temuan 29 Nov) **tidak** diselesaikan oleh model ini; itu masalah mekanik/data.

## 3. Linearisasi

Tegak, $\theta=\pi+\phi$: $\sin\theta\approx-\phi$, $\cos\theta\approx-1$, $ml\sin\theta\,\dot\theta^2\approx0$; Coulomb dan tanh dibuang. State proyek $[x,\ v,\ \phi,\ \dot\phi]$ (dokumen rujukan: $[x,\phi,\dot x,\dot\phi]$), $\Delta = M_pJ_p-(ml)^2$:

$$
A=\begin{bmatrix}0&1&0&0\\0&-\frac{J_pb_{eq}}{\Delta}&\frac{m^2gl^2}{\Delta}&-\frac{mlb_\theta}{\Delta}\\0&0&0&1\\0&-\frac{mlb_{eq}}{\Delta}&\frac{M_pmgl}{\Delta}&-\frac{M_pb_\theta}{\Delta}\end{bmatrix},\quad
B=\begin{bmatrix}0\\ \frac{J_pk_u}{\Delta}\\0\\ \frac{mlk_u}{\Delta}\end{bmatrix},\quad
C=\begin{bmatrix}1&0&0&0\\0&0&1&0\end{bmatrix}
$$

Menggantung ($\cos\theta\approx1$): tanda suku kopling dan gravitasi berbalik (`M.A_gantung`). Diskrit: ZOH, $T_s=10$ ms.

Input model linear adalah **kecepatan tunak yang diminta** $w$ (m/s), sehingga $k_u = b_{eq} = M_p/\tau_{bal}$. $\tau_{bal}$ = rata-rata $T$ kedua arah pada tingkat duty terendah yang diukur (titik kerja balancing; pilihan desain). Firmware mengubah $w$ menjadi duty lewat invers peta $V$ (`pendulum.duty_peta`, `inti::dutyPeta`); di bawah $w_{halus}$ = 0,02 m/s duty dinaikkan halus dari 0, dan saat cart diam ditambah $u_b - d_0$ untuk melewati gesekan statik.

## 4. Pemeriksaan yang sudah dilakukan (5 Des 2026)

- Dengan parameter CTMS ($M$=0,5, $m$=0,2, $l$=0,3, $I$=0,006, $b$=0,1, $b_\theta$=0, input gaya) `model_linear` menghasilkan A dan B CTMS (selisih < $10^{-4}$).
- Simulator nonlinear vs model linear dari $\phi_0=0{,}5^\circ$ tanpa gesekan: selisih 0,04° setelah 0,6 s.
- Cart tanpa gesekan: momentum horizontal kekal (0,6%), cart bergeser $-(ml/M_p)\sin\theta$ sesuai teori; energi bergeser 1,25% dalam 3 s (error integrasi).
- `simulasi_swingup`, `kontrol_digital`, `analisis_observer`, `uji_ketahanan` berjalan (mode contoh). Balancing C1/C2 lulus semua variasi.

## 5. Swing-up untuk model dua arah (dirancang ulang 5 Des 2026)

**Masalah.** Dengan hukum lama (servo posisi biasa), energi berhenti di sekitar amplitudo 107° lalu cart mengenai batas prediksi (angka contoh). Penyebabnya fisik: pada sudut besar, gaya reaksi batang ke cart
$R = ml\sin\theta\,\dot\theta^2 + ml\cos\theta\,(b_\theta\dot\theta + mgl\sin\theta)/J_p$
sebanding dengan gaya motor dan gesekan, sehingga percepatan cart yang dibutuhkan untuk memompa energi tidak tercapai. Model satu arah menyembunyikan efek ini.

**Hukum baru** (`matlab/+pendulum/swingup.m`, sama persis dengan `inti::Kendali::swingup` di `firmware/kendali/inti.h`):

1. Energi ternormalisasi $E = \dot\theta^2/(2\omega^2) - \cos\theta - 1$ (−2 menggantung diam, 0 tegak diam). Karena $\dot E = -\dot\theta\cos\theta\,\ddot x/g$, energi naik jika cart bergerak searah $\mathrm{sign}(\dot\theta\cos\theta)$ (fase diprediksi `lead` detik ke depan untuk menutup jeda motor):
   $x_r = A\,\mathrm{sat}(-3E)\,\mathrm{sign}(\dot\theta_p\cos\theta_p)$; di dalam **zona luncur** $|\phi| <$ `zona`, $x_r = 0$.
2. Servo posisi menentukan percepatan cart yang diminta, seperti pada model satu arah: $u_1 = \mathrm{sat}(k_p(x_r - x))$, $a = (u_1 - v)/\tau_{sw}$ ($u_1$ dalam m/s; $\tau_{sw}$ = $T$ peta pada duty teruji, karena swing-up bekerja di kecepatan tinggi).
3. Input motor yang benar-benar menghasilkan $a$ pada model dua arah (gesekan sudah termasuk di peta motor; duty dari invers peta):
   $u_m = \tau_{sw}(1 - \mu c\cos^2\theta)\,a + v - \tau_{sw}\mu(\sin\theta\,\dot\theta^2 + \cos\theta(b_\theta\dot\theta + \omega^2\sin\theta))$,
   dengan $\mu = ml/M_p$ dan $c = ml/J_p$. Langkah ini mengompensasi gaya reaksi batang.

Zona luncur dibutuhkan karena tanpa zona, pembalikan cart di dekat puncak mendorong batang turun lagi sekitar 19° sebelum sudut tangkap (terlihat pada variasi $\omega\times1{,}03$).

Parameter baru di `parameter.h`: `MU`, `B_THETA`, `SW_ZONA`. Parameter tetap dicari otomatis oleh `simulasi_swingup` (kisi `A`, `kp`, `lead`, sudut tangkap, zona) dan swing-up tetap **dikunci** oleh `ekspor_parameter` jika tidak berhasil pada model nominal dan semua variasi, untuk C1 dan C2.

**Hasil (angka contoh/karangan, bukan alat):**

| Hukum | Terbaik (nominal + 9 variasi, C1 + C2) |
|---|---|
| Lama, tanpa kompensasi reaksi | 0/20 (nominal pun gagal) |
| + kompensasi reaksi | 18/20 (selalu satu variasi $\omega$ gagal) |
| + kompensasi reaksi + zona luncur 25°–35° | **20/20** (A = 45 mm, $k_p$ = 14, lead = 0,12 s, tangkap 18°) |

Kekokohannya masih sempit: setelan tetangga sering hanya 18/20. Dengan parameter terukur, kisi harus dijalankan ulang; hasilnya bisa berbeda.

**Pemeriksaan firmware:** `inti.h` dikompilasi g++ di PC dan dibandingkan dengan `pendulum.swingup` pada 500 keadaan acak (termasuk dorongan awal dan zona luncur): selisih input motor maks $3\times10^{-7}$. Kompilasi ESP32 lolos. Uji kering dengan alat tiruan dan uji di alat asli **belum** dilakukan untuk hukum ini.
