# Peta Referensi Lokal — Inverted Pendulum on Cart

Hasil penelusuran folder `D:\Educations\ITB\Semester_7\EL4031_Multivariable-Control-System` (9 Des 2026).
Path di bawah relatif terhadap folder kuliah itu. "hlm" = nomor halaman PDF.

## 0. Apa saja yang ada (dan yang tidak ada)

| Jenis | File | Isi yang relevan |
|---|---|---|
| Slide kuliah (resmi) | `1756786046167_02_mathmod_ss.pdf` | hlm 5 linearisasi Taylor; **hlm 8–13 contoh inverted pendulum** (Ogata p. 69): FBD, persamaan nonlinear, linearisasi sudut kecil, state-space |
| Slide kuliah | `1758184135594_06a_designofservosystems.pdf` | **hlm 18–23 contoh inverted pendulum**: A, B, C; uji controllability; servo tipe-1 + integrator; `acker`; kode MATLAB step response |
| Slide kuliah | `1758184187860_07a_stateobservers_full.pdf` | Full-order observer, dualitas, Ackermann untuk L (hlm 3–16); separation principle (hlm 17–20); **hlm 23–28 contoh observer-controller untuk plant pendulum** A=[0 1; 20.6 0] |
| Slide kuliah | `1758184200263_07b_stateobservers_minorder.pdf` | Minimum-order observer (ukur x dan θ → estimasi hanya ẋ, θ̇) |
| Slide kuliah | `1764203987582_13_estimator-observer-DT.pdf` | Observer diskrit (prediksi), error dynamics, pemilihan L (hlm 9), reduced-order DT (hlm 19–27) — **persamaan yang dipakai di ESP32** |
| Slide kuliah | `1758184089461_05a_controllability_observability.pdf` | rank ctrb/obsv, dualitas |
| Slide kuliah | `1758184101823_05b_designSS_poleplacement.pdf` | Pole placement, hlm 5 contoh pendulum sederhana |
| Slide kuliah | `1763598862711_09_…ztrans.pdf`, `1763598881738_10_sampling…pdf`, `1763598900998_11-12_DTcontrolsys…pdf`, `1789529301483_04b_matrix_exponential-CT.pdf` | Diskritisasi ZOH (e^{AT}), pemetaan pole z=e^{sT}, kestabilan diskrit |
| Catatan tangan | `1757846121060_MathModel.pdf` hlm 1 | Derivasi Newton cart–pole + linearisasi di tegak (θ=0 **tegak**, beda dengan konvensi proyek θ=0 menggantung). Hlm 2 = drone, tidak relevan |
| Tutorial web (PDF) | `Control Tutorials for MATLAB and Simulink - Inverted Pendulum_ Digital Controller Design.pdf` (CTMS, U. Michigan) | `c2d` ZOH, `ctrb`/`obsv`, `dlqr`, tuning Q, precompensator N̄, **full-order observer diskrit** |
| Dokumen proyek | `Tubes/inverted-pendulum-el4031/docs/penjelasan/01…08_*.pdf` (+ `sumber/*.tex`) | Penjelasan per topik sesuai daftar permintaan Anda, lengkap dengan daftar pustaka |
| Catatan proyek | `Tubes/literature-and-deadzone.md`, `docs/model_dinamika.md`, `docs/ctms_ke_proyek.md` | Daftar textbook/video/query paper; deadzone bergantung posisi pada belt drive |

**Tidak ada di folder:** PDF paper jurnal asli (Åström–Furuta 2000, Spong 1995, Saco 2019, Siradjuddin 2017, Chatterjee 2002, Olsson 1998, Luenberger 1971) dan textbook (Ogata, Franklin, dll). Semuanya hanya **dikutip** di `docs/penjelasan/sumber/*.tex` dan `report/main.tex`; `report/references/` masih kosong. Tidak ada referensi lokal khusus cart **kabel/belt** selain `literature-and-deadzone.md` (bagian B) dan Olsson 1998 (gesekan).

`Efficient Processing of Deep Neural Networks.pdf` — tidak relevan (kata "energy"/"nonlinear" di sana soal DNN).

## 1. Pemodelan nonlinear
- Slide **W2 mathmod_ss hlm 9–11**: koordinat cog (x+l sinθ, l cosθ), gaya H dan V, momen terhadap cog, gerak cart M ẍ = u − H.
- `MathModel.pdf` hlm 1 (versi tulisan tangan, notasi sama).
- Proyek: `docs/penjelasan/01_model_nonlinear.pdf` — model dua arah (reaksi batang ke cart), input duty lewat motor + belt. Rujukan: CTMS "System Modeling"; Saco 2019 (IFAC-PapersOnLine 52(11):244–249, doi 10.1016/j.ifacol.2019.09.148); Siradjuddin dkk. 2017 (IJMME-IJENS 17(1)); Khalil, *Nonlinear Systems* §2.3; Olsson dkk. 1998 (gesekan).

## 2. Linearisasi
- Slide **W2 hlm 5** (deret Taylor) dan **hlm 12–13** (sinθ≈θ, cosθ≈1, θ̇²≈0 → state-space x=[θ θ̇ x ẋ]).
- Slide **W6a hlm 18–19**: angka contoh (M=2, m=0.1, l=0.5) → A, B.
- Proyek: `02_linearisasi.pdf` — Jacobian di titik tegak (θ=±π pada konvensi proyek), lalu ZOH `c2d`. Rujukan: Ogata *MCE* §3–4; Franklin–Powell–Workman *Digital Control* §4.3.

## 3. Modelling / identifikasi parameter
- Proyek: `03_pengukuran_parameter.pdf` (+ `docs/panduan_kalibrasi.md`) — ayunan bebas, deadzone, motor, kopling. Rujukan: Ljung *System Identification*; Olsson 1998; Lagarias 1998 (Nelder–Mead); Saco 2019.

## 4. Simulasi open loop
- Slide W6a hlm 21 (rank ctrb) dan W5a (observability).
- CTMS PDF: pole open loop, ctrb/obsv diskrit.
- Proyek: `04_open_loop.pdf` — pole tidak stabil, zero non-minimum phase pada x, respons impuls. Rujukan: Franklin–Powell–Emami-Naeini *FCDS* §2, §6; Åström–Wittenmark *Computer-Controlled Systems* §2–3; Skogestad–Postlethwaite §5.9.

## 5. Balancing dengan x dan θ dari encoder (tanpa observer)
- Slide **W6a hlm 20–23**: state feedback + integrator, `acker`, kode MATLAB lengkap.
- Slide W5b: pole placement.
- CTMS PDF: `dlqr`, Q=CᵀC lalu tuning, precompensator N̄.
- Proyek: `05_balancing_c1.pdf` — DLQR (bobot Bryson), kecepatan dari turunan encoder + EMA. Rujukan: Anderson–Moore *Optimal Control*; Bryson–Ho §5.4; Franklin–Powell–Workman §9; Åström–Wittenmark §7.

## 6. Balancing dengan observer
- Slide **W7a hlm 7–16** (desain L), **hlm 17–20** (separation principle), **hlm 23–28** (contoh pendulum, pole observer −8).
- Slide **W13 DT** (observer prediksi diskrit, hlm 2–13; reduced-order hlm 19–27) dan W7b (minimum-order).
- CTMS PDF bagian observer.
- Proyek: `06_c2_observer.pdf` — observer prediksi x̂ₖ₊₁ = Ad x̂ₖ + Bd u_eff + L(yₖ − C x̂ₖ), dengan y = [x, θ]; θ saja tidak observable (rank 3/4). Rujukan: Luenberger 1971; Franklin–Powell–Workman §8.2–8.3; Ogata *Discrete-Time* §6.5–6.7; Anderson–Moore *Optimal Filtering*; Doyle 1978 (margin LQG).

## 7. Swing-up (dari bawah ke atas)
- Tidak ada di slide kuliah.
- Proyek: `07_swingup.pdf` — energi ternormalisasi E, dorongan searah θ̇ cosθ, target posisi cart (rel pendek), prediksi fase. Rujukan: **Åström & Furuta 2000**, *Automatica* 36(2):287–295, doi 10.1016/S0005-1098(99)00140-5; **Spong 1995**, *IEEE CSM* 15(1):49–55; Christensen & Christiansen 2017 (tesis Aalborg, §4.3); **Chatterjee dkk. 2002**, *Syst. Control Lett.* 47(4):355–364 (swing-up dengan rel terbatas — paling cocok dengan alat).

## 8. Bertahan setelah swing-up + perpindahan mode
- Tidak ada di slide kuliah.
- Proyek: `08_switch_otomatis.pdf` — syarat tangkap dari mode tidak stabil (|θ̃|<θ_tangkap, batas kecepatan 0.7 v_max, |x|<0.9X), mesin keadaan SWING→BAL→jatuh→SWING, pengaman. Rujukan: Åström–Furuta 2000; Spong 1995; Hu & Lin, *Control Systems with Actuator Saturation* §2 (null-controllable region).

## Yang perlu diunduh agar referensi bisa dibaca langsung
Prioritas: Åström–Furuta 2000, Chatterjee 2002, Saco 2019, Siradjuddin 2017, Spong 1995. Simpan di `report/references/`.
