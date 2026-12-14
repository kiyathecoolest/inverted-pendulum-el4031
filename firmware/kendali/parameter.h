#pragma once
// ============================================================================
// PARAMETER KOSONG - SEMUA MODE MOTOR TERKUNCI
//
// Jangan isi file ini dengan tangan. Setelah kalibrasi dan simulasi selesai,
// jalankan di MATLAB:   ekspor_parameter('../data/<sesi>')
// File ini akan diganti otomatis dengan nilai hasil ukur dan rancangan.
// Angka 0/1 di bawah hanya supaya program bisa dikompilasi.
// ============================================================================
#define PARAMETER_TERISI 0

namespace par {
constexpr char ID[] = "KOSONG";
constexpr bool BALANCE_C1 = false, BALANCE_C2 = false, SWINGUP = false;
// Alat
constexpr int SIGN_X = 1, SIGN_T = 1, SIGN_M = 1;
constexpr float M_PER_COUNT = 1.0f, RAD_PER_COUNT = 1.0f;
constexpr long LIM_MIN = 0, LIM_MAX = 0;      // count dari ujung A
constexpr float X_REF = 0.0f, X_SETENGAH = 0.0f;
constexpr float DUTY_TERUJI = 0.0f;           // duty tertinggi yang diuji di kedua arah
constexpr int DUTY_LEVEL = 256;               // resolusi PWM saat kalibrasi
constexpr unsigned PWM_HZ = 1000;             // frekuensi PWM saat kalibrasi
constexpr unsigned TSTOP_MS = 500;
// Model (nilai identifikasi; model dua arah masuk lewat AD/BD/K/L dan MU/B_THETA untuk swing-up).
// Input model = kecepatan tunak yang diminta (m/s); duty dari invers peta motor.
constexpr float OMEGA = 1.0f, C_KOPLING = 1.0f, TAU_SW = 1.0f;
constexpr float MU = 0.0f, B_THETA = 0.0f;
constexpr float UB_PLUS = 0.0f, UB_MINUS = 0.0f;
constexpr float UM_MAKS = 0.0f, V_MAKS = 0.0f, W_HALUS = 1.0f;
// Peta motor: duty -> kecepatan tunak (m/s), per arah
constexpr int MOTOR_N_PLUS = 2, MOTOR_N_MINUS = 2;
constexpr float MOTOR_D_PLUS[2] = {0, 1}, MOTOR_V_PLUS[2] = {0, 1};
constexpr float MOTOR_D_MINUS[2] = {0, 1}, MOTOR_V_MINUS[2] = {0, 1};
// Rancangan
constexpr float TS = 0.01f, ALPHA = 1.0f;
constexpr float K[4] = {0, 0, 0, 0};
constexpr float AD[4][4] = {{0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}};
constexpr float BD[4] = {0, 0, 0, 0};
constexpr float L[4][2] = {{0, 0}, {0, 0}, {0, 0}, {0, 0}};
constexpr float SW_A = 0.0f, SW_KP = 0.0f, SW_LEAD = 0.0f, SW_TANGKAP = 0.0f, SW_ZONA = 0.0f;
}  // namespace par
