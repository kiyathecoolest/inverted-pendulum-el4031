#pragma once
// ============================================================================
// INTI KENDALI - tanpa kode Arduino, urutannya sama dengan matlab/+pendulum/simulasi.m
//
// theta = 0 menggantung, +/-pi tegak. phi = wrap(theta - pi) untuk balancing.
// x = posisi cart dari tengah daerah aman (x - x_ref).
// Jika rumus di sini diubah, ubah juga +pendulum/simulasi.m (swing-up: +pendulum/swingup.m),
// lalu uji keduanya.
// ============================================================================
#include <math.h>
#include "parameter.h"

namespace inti {

constexpr float PI_F = 3.14159265358979f;

inline float jepit(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
inline float tanda(float v) { return v > 0 ? 1.0f : (v < 0 ? -1.0f : 0.0f); }
inline float bungkus(float a) {
  a = fmodf(a + PI_F, 2 * PI_F);
  if (a < 0) a += 2 * PI_F;
  return a - PI_F;
}

// Duty fisik ESP32 = n / DUTY_LEVEL. Driver mengubah n = LEVEL-1 menjadi 100%, jadi nilai itu
// dihindari. Hasilnya tidak pernah melebihi cap.
inline int tingkatDuty(float duty, float cap) {
  if (cap > par::DUTY_TERUJI) cap = par::DUTY_TERUJI;
  int n = (int)lroundf(fabsf(duty) * par::DUTY_LEVEL);
  const int batas = (int)floorf(cap * par::DUTY_LEVEL + 1e-3f);
  if (n > batas) n = batas;
  return n == par::DUTY_LEVEL - 1 ? n - 1 : n;
}
inline float kuantDuty(float duty, float cap) {
  return copysignf((float)tingkatDuty(duty, cap) / par::DUTY_LEVEL, duty);
}

// Peta motor (sama dengan matlab/+pendulum/peta_motor.m dan duty_peta.m):
// kecepatan tunak V (m/s) dari |duty|, interpolasi linear; di bawah titik nol V = 0,
// di atas duty terakhir nilai terakhir dipakai.
inline float interpTabel(const float* x, const float* y, int n, float d) {
  if (d <= x[0]) return y[0];
  if (d >= x[n - 1]) return y[n - 1];
  int i = 0;
  while (d > x[i + 1]) i++;
  return y[i] + (d - x[i]) * (y[i + 1] - y[i]) / (x[i + 1] - x[i]);
}
// V bertanda untuk duty bertanda.
inline float petaV(float u) {
  if (u >= 0) return interpTabel(par::MOTOR_D_PLUS, par::MOTOR_V_PLUS, par::MOTOR_N_PLUS, u);
  return -interpTabel(par::MOTOR_D_MINUS, par::MOTOR_V_MINUS, par::MOTOR_N_MINUS, -u);
}
// Invers: duty bertanda (belum dibulatkan) yang memberi kecepatan tunak w.
inline float dutyPeta(float w) {
  const bool plus = w >= 0;
  const float* D = plus ? par::MOTOR_D_PLUS : par::MOTOR_D_MINUS;
  const float* V = plus ? par::MOTOR_V_PLUS : par::MOTOR_V_MINUS;
  const int n = plus ? par::MOTOR_N_PLUS : par::MOTOR_N_MINUS;
  const float s = plus ? 1.0f : -1.0f;
  const float a = fabsf(w);
  if (a <= 0) return 0;
  if (a >= V[n - 1]) return s * D[n - 1];
  int i = 0;
  while (a > V[i + 1]) i++;
  return s * (D[i] + (a - V[i]) * (D[i + 1] - D[i]) / (V[i + 1] - V[i]));
}

struct Kendali {
  float x, theta;            // pengukuran terbaru
  float vf, wf;              // kecepatan dari turunan encoder + filter EMA
  float xh[4];               // estimasi observer: x, v, phi, dphi
  float phi, energi;         // energi: -2 diam di bawah, 0 diam di atas
  float um, umEff;           // input model sebelum dan sesudah pembatasan duty
  float duty;                // duty timer -1..1 (sudah dibulatkan dan dibatasi)
  float xSetengah = par::X_SETENGAH;  // setengah rel aman (bisa dipersempit lewat REL)
  float xLalu, thetaLalu;

  void mulai(float x0, float theta0) {
    xLalu = x = x0;
    thetaLalu = theta = theta0;
    vf = wf = um = umEff = 0;
    duty = 0;
    phi = bungkus(theta - PI_F);
    energi = -cosf(theta) - 1.0f;
    isiObserver();
  }

  // Langkah 1: pengukuran dan kecepatan terfilter (dipakai C1 dan swing-up).
  void ukur(float xBaru, float thetaBaru) {
    x = xBaru;
    theta = thetaBaru;
    vf = par::ALPHA * (x - xLalu) / par::TS + (1 - par::ALPHA) * vf;
    wf = par::ALPHA * (theta - thetaLalu) / par::TS + (1 - par::ALPHA) * wf;
    xLalu = x;
    thetaLalu = theta;
    phi = bungkus(theta - PI_F);
    energi = wf * wf / (2 * par::OMEGA * par::OMEGA) - cosf(theta) - 1.0f;
  }

  // Observer diisi dari pengukuran tepat sebelum mulai balancing.
  void isiObserver() {
    xh[0] = x; xh[1] = vf; xh[2] = phi; xh[3] = wf;
  }

  // Syarat tangkap memakai sudut, kecepatan sudut, kecepatan cart, dan posisi.
  bool bisaDitangkap(float batasSudut) const {
    float kap = par::C_KOPLING / (par::OMEGA * (1 + par::OMEGA * par::TAU_SW));
    float xi = phi + wf / par::OMEGA;  // mode yang membuat batang jatuh
    return fabsf(phi) < batasSudut && fabsf(xi - kap * vf) < 0.7f * kap * par::V_MAKS &&
           fabsf(x) < 0.9f * xSetengah;
  }

  // Langkah 2a: balancing. jenis 1 = C1 (EMA), 2 = C2 (observer).
  void balancing(int jenis, float dutyCap) {
    const float ema[4] = {x, vf, phi, wf};
    const float* s = (jenis == 2) ? xh : ema;
    um = 0;
    for (int i = 0; i < 4; i++) um -= par::K[i] * s[i];
    terapkan(s[1], dutyCap);

    // Observer selalu diperbarui (untuk log), tetapi hanya dipakai oleh C2.
    const float e0 = x - xh[0];
    const float e1 = phi - xh[2];
    float n[4];
    for (int i = 0; i < 4; i++) {
      n[i] = par::BD[i] * umEff + par::L[i][0] * e0 + par::L[i][1] * e1;
      for (int j = 0; j < 4; j++) n[i] += par::AD[i][j] * xh[j];
    }
    for (int i = 0; i < 4; i++) xh[i] = n[i];
  }

  // Langkah 2b: swing-up (sama dengan matlab/+pendulum/swingup.m).
  // t = waktu sejak uji dimulai, skala = 0..1 untuk uji bertahap.
  // Target posisi dari energi -> percepatan cart yang diminta -> input motor yang
  // menghasilkan percepatan itu pada model dua arah (gaya reaksi batang dikompensasi).
  void swingup(float t, float skala, float dutyCap) {
    const float A = par::SW_A * skala;
    float xr;
    if (t < 0.2f) {
      xr = A;  // dorongan awal, karena batang masih diam
    } else {
      float tp = theta, wp = wf;
      for (int j = 0; j < 4; j++) {  // prediksi fase singkat ke depan
        wp -= par::OMEGA * par::OMEGA * sinf(tp) * par::SW_LEAD / 4;
        tp += wp * par::SW_LEAD / 4;
      }
      xr = A * jepit(-3 * energi, -1, 1) * tanda(wp * cosf(tp));
      if (fabsf(phi) < par::SW_ZONA) xr = 0;  // zona luncur dekat tegak
    }
    // um, u1 = kecepatan tunak yang diminta (m/s); TAU_SW = T peta motor di duty teruji.
    const float u1 = jepit(par::SW_KP * (xr - x), -par::UM_MAKS, par::UM_MAKS);
    const float a = (u1 - vf) / par::TAU_SW;
    const float st = sinf(theta), ct = cosf(theta);
    const float R = par::MU * (st * wf * wf + ct * (par::B_THETA * wf + par::OMEGA * par::OMEGA * st));
    um = par::TAU_SW * (1 - par::MU * par::C_KOPLING * ct * ct) * a + vf - par::TAU_SW * R;
    terapkan(vf, dutyCap);
  }

  // Home: gerakkan cart pelan ke x = 0. Bukan bagian dari controller yang dibandingkan,
  // jadi tidak ada padanannya di simulasi. vMaks dan kp adalah pilihan desain.
  void pindah(float vMaks, float kp, float dutyCap) {
    const float vRef = jepit(-kp * x, -vMaks, vMaks);
    um = vRef + (vRef - vf);  // umpan maju + koreksi kecepatan (m/s)
    terapkan(vf, dutyCap);
  }

 private:
  // Saturasi -> invers peta motor (duty) -> duty timer -> input efektif untuk observer.
  // um = kecepatan tunak yang diminta (m/s). Sama dengan kompensasi() di simulasi.m.
  void terapkan(float v, float dutyCap) {
    um = jepit(um, -par::UM_MAKS, par::UM_MAKS);
    const bool plus = um >= 0;
    const float d0 = plus ? par::MOTOR_D_PLUS[0] : par::MOTOR_D_MINUS[0];
    const float ub = plus ? par::UB_PLUS : par::UB_MINUS;
    const float s = plus ? 1.0f : -1.0f;
    // |um| < W_HALUS: duty naik halus dari 0, tidak langsung meloncat ke titik nol peta.
    const float halus = fminf(1.0f, fabsf(um) / par::W_HALUS);
    const float d = fabsf(dutyPeta(s * fmaxf(fabsf(um), par::W_HALUS))) * halus;
    // Cart diam: tambahan supaya gesekan statik (ub) terlewati.
    float tambah = 0;
    if (fabsf(v) < 0.005f && ub > d0) tambah = (ub - d0) * halus;

    duty = kuantDuty(s * (d + tambah), dutyCap);
    umEff = 0;
    if (fabsf(duty) > tambah) umEff = petaV(copysignf(fabsf(duty) - tambah, duty));
    if (fabsf(v) < 0.005f && fabsf(duty) < ub) umEff = 0;  // cart masih tertahan gesekan
  }
};

}  // namespace inti
