// PendulumParams.h - dibuat otomatis oleh ip_master.m (MATLAB). Jangan diedit manual,
// jalankan ulang ip_master untuk memperbarui.
// dibuat: 2026-12-05 13:19:47
#pragma once
#define IP_BUILD "2026-12-05 13:19:47"   // waktu header dibuat (dicetak sketch saat menyala)

// ---- arah ----
#define IP_DIR_CART  1
#define IP_DIR_POLE  -1
#define IP_DIR_MOTOR 1

// ---- rel & encoder ----
#define IP_TRAVEL      0.27500f
#define IP_SPAN_COUNTS 6001L
#define IP_Q_CART      4.582570e-05f
#define IP_POLE_CPR    4000.0f

// ---- motor + cart: dv/dt = -C v + B (u - VF sgn v) ----
#define IP_VSUPPLY 12.00f
#define IP_C       12.9630f
#define IP_B       0.8179f
#define IP_VF      4.8733f
#define IP_VS      4.7465f

// ---- batang: th'' = W0SQ sin(th) - (W0SQ/g) a cos(th) - DPEND th' ----
#define IP_T0    0.9624f
#define IP_W0SQ  42.6197f
#define IP_DPEND 0.00000f

// ---- kontrol ----
#define IP_TS    0.0050f
#define IP_UMAX  12.0f
#define IP_I_LIM 0.250f
// LQI: Q = diag([800   60   20    1  100]), R = 0.3
// u = -(K0 x + K1 th + K2 v + K3 w + K4 z),  z[k+1] = z[k] + Ts (0 - x)
static const float IP_K[5] = {-61.6214f, -116.0849f, -54.9462f, -17.7467f, 17.4257f};

// ---- estimator ----
#define IP_AB_CART    0.500f   // alpha-beta (Arduino 2)
#define IP_AB_POLE    0.400f
#define IP_EKF_SA     1.500f   // EKF (Arduino 3)
#define IP_EKF_SW     10.000f
#define IP_EKF_RSCALE 4.000f
