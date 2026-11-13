#include <Arduino.h>
#include <math.h>

// ================= PIN ENCODER =================
constexpr int ENCB2 = 36;
constexpr int ENCB1 = 39;
constexpr int ENCA2 = 32;
constexpr int ENCA1 = 33;

constexpr float COUNT_PER_REV_A = 1000.0f;
constexpr float COUNT_PER_REV_B = 600.0f;
constexpr float CM_PER_DEG      = 27.5f / 981.84f;
constexpr float CM_PER_COUNT_B  = (360.0f / COUNT_PER_REV_B) * CM_PER_DEG; // 0.016805 cm/count

volatile int32_t posisiA = 0;
volatile int32_t posisiB = 0;

// ================= PIN MOTOR =================
constexpr int ENA = 25;
constexpr int IN1 = 26;
constexpr int IN2 = 27;

// ================= PARAMETER FISIK UNTUK PERHITUNGAN OTOMATIS =================
constexpr float MASSA_PENDULUM = 0.175f;  // m [kg]
constexpr float PANJANG_BATANG = 0.320f;  // L [m]
constexpr float L_PUSAT_MASSA  = 0.160f;  // l [m] (ganti jika sudah diukur manual)
constexpr float GRAVITASI      = 9.81f;   // g [m/s^2]

// Batas jarak aman saat kalibrasi (maks 10.5 cm dari titik 0.4 cm agar tidak menabrak)
constexpr float BATAS_GERAK_CM = 10.0f;

// ================= INTERRUPT ENCODER =================
void ARDUINO_ISR_ATTR bacaEncoderA() {
  if (digitalRead(ENCA2) == HIGH) posisiA++;
  else posisiA--;
}

void ARDUINO_ISR_ATTR bacaEncoderB() {
  if (digitalRead(ENCB2) == HIGH) posisiB++;
  else posisiB--;
}

void ambilPosisi(int32_t &a, int32_t &b) {
  noInterrupts();
  a = posisiA;
  b = posisiB;
  interrupts();
}

void resetPosisi() {
  noInterrupts();
  posisiA = 0;
  posisiB = 0;
  interrupts();
}

// ================= KONTROL MOTOR (POLARITAS SUDAH DIPERBAIKI) =================
// Catatan: IN1 & IN2 ditukar dari kode sebelumnya agar dutyInput > 0 menambah posisiB (+)
void setMotor(int dutyInput) {
  dutyInput = constrain(dutyInput, -255, 255);
  if (dutyInput > 0) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
  } else if (dutyInput < 0) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
  } else {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }
  analogWrite(ENA, abs(dutyInput));
}

void tampilkanMenu() {
  Serial.println("\n=======================================================");
  Serial.println("   ALAT KALIBRASI PARAMETER INVERTED PENDULUM (ESP32)   ");
  Serial.println("=======================================================");
  Serial.println(" [0] Reset Titik Nol (Pendulum diam di bawah, Cart di kiri)");
  Serial.println(" [1] Cek Polaritas Encoder & Arah Motor (+120 lalu -120)");
  Serial.println(" [2] Cari PWM Deadzone (PWM_dz) Otomatis");
  Serial.println(" [3] Uji Step PWM=255 -> Hitung v_max & tau (Sampling 5ms)");
  Serial.println(" [4] Uji Ayun Pendulum -> Hitung T_swing & Momen Inersia (I)");
  Serial.println(" [s] STOP Motor Darurat");
  Serial.println("=======================================================");
}

// ================= MODE 1: CEK POLARITAS =================
void ujiPolaritas() {
  Serial.println("\n[MODE 1] Menguji arah motor +120 selama 200 ms...");
  int32_t a0, b0, a1, b1;
  ambilPosisi(a0, b0);

  setMotor(120);
  delay(200);
  setMotor(0);
  delay(200);

  ambilPosisi(a1, b1);
  float dx = (b1 - b0) * CM_PER_COUNT_B;
  Serial.printf("Hasil +120 PWM -> Perubahan posisi Cart: %+.2f cm\n", dx);
  if (dx > 0.2f) {
    Serial.println("OK! Polaritas motor sudah BENAR (+PWM -> +Cart).");
  } else if (dx < -0.2f) {
    Serial.println("PERINGATAN! Arah masih terbalik. Tukar kabel motor atau pin IN1/IN2.");
  } else {
    Serial.println("Cart hampir tidak bergerak. Naikkan PWM uji atau cek kabel motor.");
  }

  Serial.println("Silakan ayunkan pendulum ke arah CCW (berlawanan jarum jam) dalam 3 detik...");
  ambilPosisi(a0, b0);
  delay(3000);
  ambilPosisi(a1, b1);
  float dtheta = (a1 - a0) * 360.0f / COUNT_PER_REV_A;
  Serial.printf("Perubahan sudut EncA: %+.1f deg (Pastikan bernilai POSITIF saat ayun CCW)\n", dtheta);
}

// ================= MODE 2: CARI PWM DEADZONE =================
void ujiDeadzone() {
  Serial.println("\n[MODE 2] Mencari PWM_dz arah MAJU (+)...");
  int32_t a0, b0, a, b;
  ambilPosisi(a0, b0);
  int dzPositif = 0;

  for (int pwm = 5; pwm <= 150; pwm += 2) {
    if (Serial.available() && Serial.read() == 's') { setMotor(0); return; }
    setMotor(pwm);
    delay(150);
    ambilPosisi(a, b);
    // Dianggap mulai bergerak jika bergeser >= 4 counts (~0.67 mm)
    if (abs(b - b0) >= 4) {
      dzPositif = pwm;
      break;
    }
  }
  setMotor(0);
  delay(500);

  Serial.println("[MODE 2] Mencari PWM_dz arah MUNDUR (-)...");
  ambilPosisi(a0, b0);
  int dzNegatif = 0;

  for (int pwm = 5; pwm <= 150; pwm += 2) {
    if (Serial.available() && Serial.read() == 's') { setMotor(0); return; }
    setMotor(-pwm);
    delay(150);
    ambilPosisi(a, b);
    if (abs(b - b0) >= 4) {
      dzNegatif = pwm;
      break;
    }
  }
  setMotor(0);

  int dzRata = (dzPositif + dzNegatif) / 2;
  Serial.println("\n--- HASIL UJI DEADZONE ---");
  Serial.printf("PWM_dz Maju   : %d\n", dzPositif);
  Serial.printf("PWM_dz Mundur : %d\n", dzNegatif);
  Serial.printf("--> Masukkan ke MATLAB: PWM_dz = %d;\n", dzRata);
}

// ================= MODE 3: UJI STEP (v_max & tau) =================
void ujiStepMotor() {
  Serial.println("\n[MODE 3] Pastikan Cart di posisi awal kiri (0.4 cm) dan pendulum diam.");
  Serial.println("Memulai Uji Step PWM = 255 dalam 2 detik...");
  delay(2000);

  resetPosisi();
  constexpr int MAX_SAMPEL = 80; // 80 * 5 ms = 400 ms maksimum
  constexpr uint32_t TS_US = 5000; // Sampling deterministik 5 ms (5000 us)

  uint32_t t_ms[MAX_SAMPEL];
  float x_cm[MAX_SAMPEL];
  float v_cms[MAX_SAMPEL];

  int jumlahSampel = 0;
  int32_t bPrev = 0;
  uint32_t tStart = micros();
  uint32_t tNext  = tStart + TS_US;

  setMotor(255);

  while (jumlahSampel < MAX_SAMPEL) {
    uint32_t now = micros();
    if ((int32_t)(now - tNext) >= 0) {
      int32_t a, b;
      ambilPosisi(a, b);

      float posCm = b * CM_PER_COUNT_B;
      float velCms = ((b - bPrev) * CM_PER_COUNT_B) / 0.005f; // cm/s

      t_ms[jumlahSampel]  = (now - tStart) / 1000;
      x_cm[jumlahSampel]  = posCm;
      v_cms[jumlahSampel] = velCms;

      bPrev = b;
      jumlahSampel++;
      tNext += TS_US;

      // Pengaman batas rel: hentikan otomatis sebelum 10 cm
      if (posCm >= BATAS_GERAK_CM) {
        break;
      }
    }
  }
  setMotor(0);

  // Cetak data log mentah (format CSV agar mudah disalin jika perlu)
  Serial.println("\n--- LOG DATA UJI STEP (5 ms) ---");
  Serial.println("t_ms, x_cm, v_cms");
  for (int i = 0; i < jumlahSampel; i++) {
    Serial.printf("%lu, %.3f, %.2f\n", t_ms[i], x_cm[i], v_cms[i]);
  }

  // Hitung rata-rata kecepatan tunak (3 sampel terakhir sebelum motor berhenti)
  if (jumlahSampel >= 6) {
    float vSteadyCms = (v_cms[jumlahSampel - 1] + v_cms[jumlahSampel - 2] + v_cms[jumlahSampel - 3]) / 3.0f;
    float target632  = 0.632f * vSteadyCms;
    float tauDetik   = 0.0f;

    for (int i = 1; i < jumlahSampel; i++) {
      if (v_cms[i] >= target632) {
        // Interpolasi linear antara sampel i-1 dan i
        float frac = (target632 - v_cms[i - 1]) / (v_cms[i] - v_cms[i - 1]);
        float tInterpMs = t_ms[i - 1] + frac * (t_ms[i] - t_ms[i - 1]);
        tauDetik = tInterpMs / 1000.0f;
        break;
      }
    }

    Serial.println("\n--- HASIL PERHITUNGAN AKTUATOR ---");
    Serial.printf("Kecepatan Tunak (v_max) : %.2f cm/s -> %.5f m/s\n", vSteadyCms, vSteadyCms * 0.01f);
    Serial.printf("Target 63.2%% v_max      : %.2f cm/s\n", target632);
    Serial.printf("Konstanta Waktu (tau)   : %.4f s\n", tauDetik);
    Serial.printf("--> Masukkan ke MATLAB: v_max = %.5f;  tau = %.4f;\n", vSteadyCms * 0.01f, tauDetik);
  }
}

// ================= MODE 4: UJI AYUN BANDUL (T_swing & I) =================
void ujiAyunPendulum() {
  Serial.println("\n[MODE 4] Pastikan EncA = 0 saat menggantung diam di bawah.");
  Serial.println("Simpangkan pendulum sekitar 15-20 derajat lalu lepaskan...");
  Serial.println("Menunggu 5 siklus ayunan penuh...");

  constexpr int TARGET_SIKLUS = 5;
  uint32_t waktuLintas[TARGET_SIKLUS + 1];
  int jumlahLintas = 0;

  int32_t aPrev, bDummy;
  ambilPosisi(aPrev, bDummy);
  uint32_t waktuTerakhir = 0;

  while (jumlahLintas <= TARGET_SIKLUS) {
    if (Serial.available() && Serial.read() == 's') return;

    int32_t aCurr;
    ambilPosisi(aCurr, bDummy);
    uint32_t nowMs = millis();

    // Deteksi zero-crossing naik (dari negatif ke >= 0) dengan debounce 350 ms
    if (aPrev < 0 && aCurr >= 0 && (nowMs - waktuTerakhir > 350)) {
      waktuLintas[jumlahLintas] = micros();
      waktuTerakhir = nowMs;
      Serial.printf("Siklus ke-%d terdeteksi...\n", jumlahLintas);
      jumlahLintas++;
    }
    aPrev = aCurr;
  }

  float totalWaktuDetik = (waktuLintas[TARGET_SIKLUS] - waktuLintas[0]) / 1000000.0f;
  float T_swing = totalWaktuDetik / TARGET_SIKLUS;

  // Hitung momen inersia pusat massa: I = (m * g * l * T^2) / (4 * pi^2) - m * l^2
  float I_aktual = (MASSA_PENDULUM * GRAVITASI * L_PUSAT_MASSA * T_swing * T_swing) / (4.0f * PI * PI)
                   - (MASSA_PENDULUM * L_PUSAT_MASSA * L_PUSAT_MASSA);

  Serial.println("\n--- HASIL UJI AYUN BANDUL ---");
  Serial.printf("Periode rata-rata (T_swing) : %.4f s\n", T_swing);
  Serial.printf("Momen Inersia Aktual (I)    : %.6f kg.m^2\n", I_aktual);
  Serial.printf("--> Masukkan ke MATLAB: I = %.6f;\n", I_aktual);
}

// ================= SETUP & LOOP =================
void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  setMotor(0);

  pinMode(ENCA1, INPUT);
  pinMode(ENCA2, INPUT);
  pinMode(ENCB1, INPUT);
  pinMode(ENCB2, INPUT);

  attachInterrupt(ENCA1, bacaEncoderA, RISING);
  attachInterrupt(ENCB1, bacaEncoderB, RISING);

  delay(500);
  tampilkanMenu();
}

void loop() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == '\n' || cmd == '\r') return;

    switch (cmd) {
      case '0':
        resetPosisi();
        Serial.println("[OK] Posisi EncA dan EncB di-reset ke 0.");
        break;
      case '1':
        ujiPolaritas();
        tampilkanMenu();
        break;
      case '2':
        ujiDeadzone();
        tampilkanMenu();
        break;
      case '3':
        ujiStepMotor();
        tampilkanMenu();
        break;
      case '4':
        ujiAyunPendulum();
        tampilkanMenu();
        break;
      case 's':
      case 'S':
        setMotor(0);
        Serial.println("[STOP] Motor dimatikan.");
        break;
      default:
        tampilkanMenu();
        break;
    }
  }
}