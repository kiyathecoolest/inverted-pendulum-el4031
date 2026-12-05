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
    float kap = par::C_KOPLING / (par::OMEGA * (1 + par::OMEGA * par::TAU));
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
    const float u1 = jepit(par::SW_KP * (xr - x) / par::K_MOTOR, -par::UM_MAKS, par::UM_MAKS);
    const float a = (par::K_MOTOR * u1 - vf) / par::TAU;
    const float st = sinf(theta), ct = cosf(theta);
    const float R = par::MU * (st * wf * wf + ct * (par::B_THETA * wf + par::OMEGA * par::OMEGA * st));
    um = (par::TAU * (1 - par::MU * par::C_KOPLING * ct * ct) * a + vf - par::TAU * R) / par::K_MOTOR;
    terapkan(vf, dutyCap);
  }

  // Home: gerakkan cart pelan ke x = 0. Bukan bagian dari controller yang dibandingkan,
  // jadi tidak ada padanannya di simulasi. vMaks dan kp adalah pilihan desain.
  void pindah(float vMaks, float kp, float dutyCap) {
    const float vRef = jepit(-kp * x, -vMaks, vMaks);
    um = (vRef + (vRef - vf)) / par::K_MOTOR;  // umpan maju + koreksi kecepatan
    terapkan(vf, dutyCap);
  }

 private:
  // Saturasi -> kompensasi deadzone (duty) -> duty timer -> input efektif untuk observer.
  void terapkan(float v, float dutyCap) {
    um = jepit(um, -par::UM_MAKS, par::UM_MAKS);
    const float uc = um >= 0 ? par::UC_PLUS : par::UC_MINUS;
    const float ub = um >= 0 ? par::UB_PLUS : par::UB_MINUS;
    const float halus = jepit(um / 0.03f, -1, 1);
    // Bagian gesekan (RHO) mengikuti arah gerak, bagian driver mengikuti arah input.
    const float arah = jepit((v + 0.2f * par::K_MOTOR * um) / 0.02f, -1, 1);
    float tambah = uc * (par::RHO * arah + (1 - par::RHO) * halus);
    if (fabsf(v) < 0.005f && ub > uc) tambah += (ub - uc) * halus;

    duty = kuantDuty(um + tambah, dutyCap);
    umEff = duty - tambah;
    if (fabsf(v) < 0.005f && fabsf(duty) < ub) umEff = 0;  // cart masih tertahan gesekan
  }
};

}  // namespace inti
