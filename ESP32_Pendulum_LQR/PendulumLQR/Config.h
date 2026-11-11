#pragma once
#define REAL_HARDWARE 0
// Backend nyata di bawah HANYA untuk dua encoder quadrature A/B dan
// driver PWM+DIR+ENABLE. Ganti Hardware.h jika perangkat berbeda.
namespace Config {
constexpr bool REVIEWED = false;
constexpr int CART_A=-1, CART_B=-1, ANGLE_A=-1, ANGLE_B=-1;
constexpr int PWM=-1, DIR=-1, ENABLE=-1, ESTOP=-1;
constexpr bool ENABLE_ACTIVE_HIGH=true, POSITIVE_DIR_HIGH=true;
// Skala signed, dihitung untuk decode x4. Nol mengunci mode hardware.
constexpr float METERS_PER_COUNT=0, RADIANS_PER_COUNT=0;
constexpr unsigned PWM_HZ=20000, PWM_BITS=10; // konfirmasi dengan driver
constexpr float X_LIMIT=0.10f; // sementara; konfirmasi travel aktual
constexpr float ANGLE_LIMIT=0.174532925f; // 10 deg: hentikan jika jatuh
constexpr float ARM_ANGLE=0.017453293f; // 1 deg, bukan batas jaminan stabil
constexpr unsigned HEARTBEAT_US=500000, LOG_US=100000;
constexpr float MANUAL_U=0.10f;
constexpr unsigned MANUAL_US=250000;
}
#if REAL_HARDWARE
static_assert(Config::REVIEWED, "Review hardware, pin, scale, polarity and limits first");
static_assert(Config::METERS_PER_COUNT != 0 && Config::RADIANS_PER_COUNT != 0,
              "Calibrate encoder scale before enabling hardware");
#endif
