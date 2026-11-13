#include <Arduino.h>
#include <math.h>

// =========================================================================
// 1. KONFIGURASI PIN PERANGKAT KERAS (SESUAI WIRING ESP32)
// =========================================================================
constexpr int ENCA1 = 33; // Encoder A (Sudut Pendulum) - Kanal A
constexpr int ENCA2 = 32; // Encoder A (Sudut Pendulum) - Kanal B
constexpr int ENCB1 = 39; // Encoder B (Posisi Cart)     - Kanal A (Input-only)
constexpr int ENCB2 = 36; // Encoder B (Posisi Cart)     - Kanal B (Input-only)

constexpr int ENA = 25; // PWM Enable Driver Motor
constexpr int IN1 = 26; // Arah Motor 1 (Polaritas sudah disesuaikan: +PWM -> +x)
constexpr int IN2 = 27; // Arah Motor 2

// =========================================================================
// 2. PARAMETER KALIBRASI SENSOR (QUADRATURE 4X) & LINTASAN
// =========================================================================
// Resolusi naik 4x dari mode 1x (1000 -> 4000 dan 600 -> 2400 counts/rev)
constexpr float PPR_A_4X = 4000.0f;           // [count/rev]
constexpr float PPR_B_4X = 2400.0f;           // [count/rev]
constexpr float CM_PER_DEG = 27.5f / 981.84f; // Faktor kalibrasi pulley [cm/deg]

constexpr float RAD_PER_COUNT_A = (2.0f * PI) / PPR_A_4X;                   // 0.0015708 rad/count (0.09 deg/count)
constexpr float M_PER_COUNT_B = ((360.0f / PPR_B_4X) * CM_PER_DEG) * 0.01f; // 0.00004201 m/count

// Batas lintasan fisik rel [meter]
constexpr float X_SAFE_MIN = 0.004f; // 0.4 cm (batas aman kiri)
constexpr float X_SAFE_MAX = 0.120f; // 12.0 cm (batas aman kanan)
constexpr float X_REF = 0.062f;      // 6.2 cm (titik tengah target keseimbangan)
constexpr float THETA_REF = PI;      // 180 deg (posisi tegak di atas)

// =========================================================================
// 3. PARAMETER KONTROLER DLQR (TAHAP 4) & PENYARING SINYAL (TAHAP 5)
// =========================================================================
constexpr float TS = 0.010f;      // Periode sampling 10 ms (100 Hz)
constexpr uint32_t TS_US = 10000; // 10.000 mikrodetik

// Gain DLQR Diskrit K_d = [k1 (x), k2 (x_dot), k3 (phi), k4 (phi_dot)]
constexpr float K1_X = -9689.75f;
constexpr float K2_XDOT = -4643.61f;
constexpr float K3_PHI = 8925.37f;
constexpr float K4_PHIDOT = 1285.71f;

// Filter Low-Pass EMA untuk turunan kecepatan (0.18 - 0.25 disarankan)
constexpr float ALPHA_LPF = 0.20f;

// Kompensasi Deadzone Sabuk Timing (ISI DENGAN HASIL MODE [2] kalibrasi_pendulum.ino)
// Bisa juga diubah langsung lewat Serial Monitor dengan mengetik: d35 (untuk PWM_dz = 35)
int pwm_deadzone = 0;
constexpr int PWM_MAX = 255;

// Ambang keamanan & jendela tangkap otomatis (Auto-Catch)
constexpr float PHI_CATCH_RAD = 5.0f * DEG_TO_RAD;   // Auto-aktif saat miring <= ±5.0 deg
constexpr float VEL_CATCH_RADS = 1.5f;               // Kecepatan sudut saat dilepas < 1.5 rad/s
constexpr float PHI_CUTOFF_RAD = 15.0f * DEG_TO_RAD; // Cutoff darurat jika miring > ±15.0 deg

// Micro-deadband di titik setimbang untuk mencegah dengung motor saat diam
constexpr float DB_PHI_RAD = 0.18f * DEG_TO_RAD; // ±2 pulsa quadrature (0.18 deg)
constexpr float DB_X_M = 0.0004f;                // ±0.4 mm

// =========================================================================
// 4. VARIABEL GLOBAL INTERRUPT & STATUS SISTEM
// =========================================================================
volatile int32_t countA = 0;
volatile int32_t countB = 0;
volatile uint8_t prevStateA = 0;
volatile uint8_t prevStateB = 0;

// Lookup table quadrature 4x (mempertahankan polaritas identik dengan mode 1x)
const int8_t QEM_TABLE[16] = {
    0, +1, -1, 0,
    -1, 0, 0, +1,
    +1, 0, 0, -1,
    0, -1, +1, 0};

enum ModeSistem
{
    MODE_IDLE,      // Motor mati, menunggu perintah 'a' (Arm)
    MODE_ARMED,     // Siaga: menunggu pendulum diangkat ke jendela 180 ± 5 deg
    MODE_BALANCING, // Aktif: kontroler DLQR 100 Hz berjalan
    MODE_FAULT      // Darurat: motor diputus karena batas rel / sudut terlewati
};

ModeSistem modeSekarang = MODE_IDLE;
String alasanFault = "-";

// Offset kalibrasi posisi cart (dalam meter)
float x_offset_m = X_SAFE_MIN; // Default: nol encoder B berada di posisi 0.4 cm (kiri)

// State filter & loop kontrol
float x_prev_m = 0.0f;
float phi_prev_rad = 0.0f;
float xdot_filt = 0.0f;
float phidot_filt = 0.0f;
uint32_t lastLoopUs = 0;
uint8_t printDiv = 0;

// =========================================================================
// 5. INTERRUPT SERVICE ROUTINE (QUADRATURE 4X)
// =========================================================================
void ARDUINO_ISR_ATTR isrEncoderA()
{
    uint8_t curr = (digitalRead(ENCA1) << 1) | digitalRead(ENCA2);
    countA += QEM_TABLE[(prevStateA << 2) | curr];
    prevStateA = curr;
}

void ARDUINO_ISR_ATTR isrEncoderB()
{
    uint8_t curr = (digitalRead(ENCB1) << 1) | digitalRead(ENCB2);
    countB += QEM_TABLE[(prevStateB << 2) | curr];
    prevStateB = curr;
}

// =========================================================================
// 6. FUNGSI AKTUATOR, KALIBRASI & UTILITAS
// =========================================================================
void setMotorPWM(int pwm)
{
    pwm = constrain(pwm, -PWM_MAX, PWM_MAX);
    if (pwm > 0)
    {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
    }
    else if (pwm < 0)
    {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
    }
    else
    {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, LOW);
    }
    analogWrite(ENA, abs(pwm));
}

// Membungkus selisih sudut agar selalu berada di rentang [-PI, +PI]
float wrapToPi(float angle)
{
    while (angle > PI)
        angle -= 2.0f * PI;
    while (angle < -PI)
        angle += 2.0f * PI;
    return angle;
}

void kalibrasiTitikNol(float posisiCartSaatIni_m)
{
    setMotorPWM(0);
    noInterrupts();
    countA = 0;
    countB = 0;
    interrupts();

    x_offset_m = posisiCartSaatIni_m;
    x_prev_m = posisiCartSaatIni_m;
    phi_prev_rad = wrapToPi(0.0f - THETA_REF);
    xdot_filt = 0.0f;
    phidot_filt = 0.0f;
    modeSekarang = MODE_IDLE;

    Serial.printf("[KALIBRASI OK] Pendulum = 0 deg (bawah), Cart = %.2f cm. Mode: IDLE.\n",
                  posisiCartSaatIni_m * 100.0f);
}

void cetakPanduan()
{
    Serial.println("\n==============================================================");
    Serial.println("   KONTROLER REAL-TIME INVERTED PENDULUM (DLQR 100 Hz)        ");
    Serial.println("==============================================================");
    Serial.println(" [z] Nol-kan sensor di KIRI (Pendulum diam bawah, Cart=0.4cm)");
    Serial.println(" [c] Nol-kan sensor di TENGAH (Pendulum diam bawah, Cart=6.2cm)");
    Serial.println(" [a] ARM / Siaga (Angkat pendulum ke 180 deg -> auto-balance)");
    Serial.println(" [s] STOP Darurat (Matikan motor & kembali ke IDLE)");
    Serial.println(" [dXX] Ubah PWM_dz langsung, contoh: d35 untuk PWM_dz = 35");
    Serial.println("==============================================================");
}

// =========================================================================
// 7. SETUP
// =========================================================================
void setup()
{
    Serial.begin(115200);

    pinMode(ENA, OUTPUT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    setMotorPWM(0);

    pinMode(ENCA1, INPUT);
    pinMode(ENCA2, INPUT);
    pinMode(ENCB1, INPUT);
    pinMode(ENCB2, INPUT);

    prevStateA = (digitalRead(ENCA1) << 1) | digitalRead(ENCA2);
    prevStateB = (digitalRead(ENCB1) << 1) | digitalRead(ENCB2);

    attachInterrupt(ENCA1, isrEncoderA, CHANGE);
    attachInterrupt(ENCA2, isrEncoderA, CHANGE);
    attachInterrupt(ENCB1, isrEncoderB, CHANGE);
    attachInterrupt(ENCB2, isrEncoderB, CHANGE);

    delay(300);
    kalibrasiTitikNol(X_SAFE_MIN);
    cetakPanduan();

    lastLoopUs = micros();
}

// =========================================================================
// 8. LOOP UTAMA REAL-TIME (100 Hz DETERMINISTIK)
// =========================================================================
void loop()
{
    // --- A. Baca Perintah Serial Monitor (Non-Blocking) ---
    if (Serial.available() > 0)
    {
        char cmd = Serial.read();
        if (cmd == 'z' || cmd == 'Z')
        {
            kalibrasiTitikNol(X_SAFE_MIN); // Titik awal di 0.4 cm
        }
        else if (cmd == 'c' || cmd == 'C')
        {
            kalibrasiTitikNol(X_REF); // Titik awal langsung di tengah 6.2 cm
        }
        else if (cmd == 'a' || cmd == 'A')
        {
            modeSekarang = MODE_ARMED;
            alasanFault = "-";
            Serial.println("[ARMED] Silakan angkat pendulum tegak ke 180 deg...");
        }
        else if (cmd == 's' || cmd == 'S')
        {
            setMotorPWM(0);
            modeSekarang = MODE_IDLE;
            Serial.println("[STOP] Motor dimatikan -> Mode IDLE.");
        }
        else if (cmd == 'd' || cmd == 'D')
        {
            int val = Serial.parseInt();
            pwm_deadzone = constrain(val, 0, 120);
            Serial.printf("[UPDATE] pwm_deadzone = %d\n", pwm_deadzone);
        }
    }

    // --- B. Eksekusi Loop Kontrol Tepat Setiap 10 ms (100 Hz) ---
    uint32_t nowUs = micros();
    if ((uint32_t)(nowUs - lastLoopUs) < TS_US)
    {
        return;
    }
    lastLoopUs += TS_US;

    // 1. Ambil pembacaan encoder secara atomik
    int32_t cA, cB;
    noInterrupts();
    cA = countA;
    cB = countB;
    interrupts();

    // 2. Konversi ke satuan fisik SI (meter & radian)
    float x_m = x_offset_m + (cB * M_PER_COUNT_B);
    float theta_rad = cA * RAD_PER_COUNT_A;
    float phi_rad = wrapToPi(theta_rad - THETA_REF); // 0 rad saat tegak 180 deg

    // 3. Hitung kecepatan & saring dengan Low-Pass EMA Filter
    float xdot_raw = (x_m - x_prev_m) / TS;
    float phidot_raw = wrapToPi(phi_rad - phi_prev_rad) / TS;

    xdot_filt = ALPHA_LPF * xdot_raw + (1.0f - ALPHA_LPF) * xdot_filt;
    phidot_filt = ALPHA_LPF * phidot_raw + (1.0f - ALPHA_LPF) * phidot_filt;

    x_prev_m = x_m;
    phi_prev_rad = phi_rad;

    // 4. Mesin Keadaan Kontroler & Pengaman Fisik
    int u_pwm = 0;

    if (modeSekarang == MODE_ARMED)
    {
        setMotorPWM(0);
        // Cek apakah posisi cart aman dan pendulum sudah berada di dalam jendela 180 ± 5 deg
        bool posisiAman = (x_m > (X_SAFE_MIN + 0.010f)) && (x_m < (X_SAFE_MAX - 0.010f));
        bool sudutMasuk = (fabs(phi_rad) <= PHI_CATCH_RAD) && (fabs(phidot_filt) <= VEL_CATCH_RADS);

        if (posisiAman && sudutMasuk)
        {
            modeSekarang = MODE_BALANCING;
            Serial.println("[BALANCING] Pendulum tertangkap! DLQR aktif.");
        }
    }
    else if (modeSekarang == MODE_BALANCING)
    {
        // Cek Pengaman Batas Rel [0.4 cm, 12.0 cm] & Batas Sudut Jatuh [±15 deg]
        if (x_m <= X_SAFE_MIN || x_m >= X_SAFE_MAX)
        {
            setMotorPWM(0);
            modeSekarang = MODE_FAULT;
            alasanFault = "BATAS REL TERCAPAI";
            Serial.printf("[FAULT] %s (x = %.2f cm) -> Motor diputus!\n", alasanFault.c_str(), x_m * 100.0f);
        }
        else if (fabs(phi_rad) > PHI_CUTOFF_RAD)
        {
            setMotorPWM(0);
            modeSekarang = MODE_FAULT;
            alasanFault = "SUDUT JATUH (>15 deg)";
            Serial.printf("[FAULT] %s (phi = %.1f deg) -> Motor diputus!\n", alasanFault.c_str(), phi_rad * RAD_TO_DEG);
        }
        else
        {
            // Hitung error 4 state
            float err_x = x_m - X_REF;
            float err_xdot = xdot_filt;
            float err_phi = phi_rad;
            float err_phidot = phidot_filt;

            // Micro-deadband di titik setimbang agar motor tidak berdengung saat diam
            if (fabs(err_phi) < DB_PHI_RAD && fabs(err_x) < DB_X_M &&
                fabs(err_phidot) < 0.05f && fabs(err_xdot) < 0.01f)
            {
                u_pwm = 0;
            }
            else
            {
                // Hukum Kontrol DLQR: u = -K_d * e
                float u_lqr = -(K1_X * err_x +
                                K2_XDOT * err_xdot +
                                K3_PHI * err_phi +
                                K4_PHIDOT * err_phidot);

                // Tambahkan Kompensasi Deadzone Sabuk Timing
                float u_cmd = 0.0f;
                if (u_lqr > 1.5f)
                {
                    u_cmd = u_lqr + pwm_deadzone;
                }
                else if (u_lqr < -1.5f)
                {
                    u_cmd = u_lqr - pwm_deadzone;
                }

                u_pwm = constrain((int)roundf(u_cmd), -PWM_MAX, PWM_MAX);
            }
            setMotorPWM(u_pwm);
        }
    }
    else
    {
        // MODE_IDLE atau MODE_FAULT
        setMotorPWM(0);
    }

    // --- C. Telemetri Ringan Setiap 50 ms (20 Hz) Agar Tidak Mengganggu Loop ---
    if (++printDiv >= 5)
    {
        printDiv = 0;
        if (modeSekarang == MODE_ARMED || modeSekarang == MODE_BALANCING)
        {
            Serial.printf("Mode:%d | x:%5.2f cm | phi:%+6.2f deg | PWM:%+4d\n",
                          (int)modeSekarang, x_m * 100.0f, phi_rad * RAD_TO_DEG, u_pwm);
        }
    }
}