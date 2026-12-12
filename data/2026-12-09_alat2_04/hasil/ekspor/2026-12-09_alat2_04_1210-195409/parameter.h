#pragma once
// DIBUAT OTOMATIS oleh ekspor_parameter.m pada 2026-12-10 19:54:09. Jangan diubah dengan tangan.
#define PARAMETER_TERISI 1

namespace par {
constexpr char ID[] = "2026-12-09_alat2_04_1210-195409";
constexpr bool BALANCE_C1 = true, BALANCE_C2 = true, SWINGUP = false;
// Alat
constexpr int SIGN_X = 1, SIGN_T = 1, SIGN_M = -1;
constexpr float M_PER_COUNT = 4.166666667e-05f, RAD_PER_COUNT = 1.570796327e-03f;
constexpr long LIM_MIN = 249, LIM_MAX = 5049;      // count dari ujung A
constexpr float X_REF = 1.103750000e-01f, X_SETENGAH = 1.000000000e-01f;
constexpr float DUTY_TERUJI = 1.000000000e+00f;      // duty tertinggi yang diuji di kedua arah
constexpr int DUTY_LEVEL = 256;      // resolusi PWM saat kalibrasi
constexpr unsigned PWM_HZ = 1000;      // frekuensi PWM saat kalibrasi
constexpr unsigned TSTOP_MS = 80;
// Model dua arah (pendulum.fisik): Mp = 0.4950 kg, Jp = 5.838e-03 kg m^2, ml = 0.0280 kg m, ku = 69.217 N/duty, beq = 107.217 N s/m.
// Firmware memakai model ini lewat AD/BD/K/L. Swing-up: C_KOPLING = ml/Jp, MU = ml/Mp (m), B_THETA, K_MOTOR, TAU.
constexpr float OMEGA = 6.859485246e+00f, C_KOPLING = 4.796385101e+00f, K_MOTOR = 6.488873284e-01f, TAU = 4.625056490e-03f;
constexpr float MU = 5.656565657e-02f, B_THETA = 7.648273953e-02f;
constexpr float UC_PLUS = 6.132604936e-01f, UC_MINUS = 4.244424260e-01f, UB_PLUS = 6.475687500e-01f, UB_MINUS = 5.319580000e-01f;
constexpr float RHO = 4.254926839e-02f, UM_MAKS = 3.867395064e-01f, V_MAKS = 2.509503651e-01f;
// Rancangan
constexpr float TS = 1.000000000e-02f, ALPHA = 5.000000000e-01f;
constexpr float K[4] = {-3.086568342e+00f, -3.672701931e+00f, 5.470421265e+00f, 7.906914083e-01f};
constexpr float AD[4][4] = {{1.000000000e+00f, 3.191672053e-03f, 8.367850534e-05f, 1.969729733e-07f}, {0.000000000e+00f, 5.101086295e-02f, 1.167038829e-02f, 6.470857707e-05f}, {0.000000000e+00f, -3.266246282e-02f, 1.002754391e+00f, 1.000496250e-02f}, {0.000000000e+00f, -4.555334993e+00f, 5.267345532e-01f, 1.001898197e+00f}};
constexpr float BD[4] = {4.395319691e-03f, 6.126483144e-01f, 2.108622955e-02f, 2.940832720e+00f};
constexpr float L[4][2] = {{2.584941853e-01f, -2.057170722e-02f}, {3.375959411e+01f, 2.905523203e+00f}, {-2.402571916e+00f, 7.863480281e-01f}, {9.948578212e+01f, 3.350218706e+01f}};
constexpr float SW_A = 5.000000000e-02f, SW_KP = 1.700000000e+01f, SW_LEAD = 1.600000000e-01f, SW_TANGKAP = 3.141592654e-01f, SW_ZONA = 0.000000000e+00f;
}  // namespace par
