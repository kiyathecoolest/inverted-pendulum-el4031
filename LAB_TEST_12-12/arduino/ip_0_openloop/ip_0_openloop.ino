/*
 * ARDUINO 0 - UJI OPEN LOOP INVERTED PENDULUM (ESP32 + L298N)
 *   Motor diberi tegangan yang sudah ditentukan (TANPA umpan balik dari batang/cart),
 *   batang menggantung bebas. Dipakai untuk melihat respon asli sistem dan
 *   membandingkannya dengan model (ip_openloop_compare.m).
 *
 * Butuh library PendulumParams (dibuat ip_master.m) -> dipakai untuk skala encoder & panjang rel.
 *
 * Perintah Serial (115200) - sama dengan tombol di MATLAB ip_live_lqi('COM8'):
 *   s = uji STEP   : +V_STEP selama T_STEP, lalu -V_STEP selama T_STEP (doublet, cart kembali ke dekat tengah)
 *                    CONTINUOUS 1: gelombang kotak +-V_STEP terus-menerus sampai x ditekan
 *   b = uji SINUS  : u = V_SIN sin(2 pi f t) - K_DRIFT x selama N_SIN periode (f = frekuensi alami batang)
 *                    K_DRIFT kecil hanya menahan cart supaya tidak hanyut ke satu sisi (gesek kiri/kanan beda);
 *                    tegangan yang benar-benar diberikan tetap direkam di kolom u, jadi perbandingan model tetap sah
 *                    CONTINUOUS 1: sinus terus-menerus sampai x ditekan
 *   i = uji IMPULS : +V_IMP selama T_IMP saja
 *   x = stop: saat input jalan -> input berhenti, rekam ayunan bebas, lalu kembali ke tengah;
 *             x sekali lagi -> motor langsung mati
 *   c = cari tengah lagi       l = telemetri on/off
 * Setelah tiap uji: motor 0 selama T_REKAM (rekam ayunan bebas), lalu cart dibawa kembali ke tengah.
 *
 * Telemetri 50 Hz (format sama dengan Arduino 2): D,t_ms,mode,x,th,v,w,u,x_ukur,th_ukur
 *   mode: 0 diam, 1 cari tengah, 2 input open loop jalan, 3 rekam bebas (u = 0), 5 kembali ke tengah
 *   th = pi saat batang menggantung (sama dengan Arduino 2), tampil di grafik sebagai +-pi
 */
#include <Arduino.h>
#include <math.h>
#include <PendulumParams.h>

// ===================== PIN =====================
#define PIN_CART_A 19
#define PIN_CART_B 35
#define PIN_PEND_A 33
#define PIN_PEND_B 34
#define PIN_ENB    25
#define PIN_IN3    26
#define PIN_IN4    27
#define PWM_FREQ 1000
#define PWM_BITS 10

// ===================== SETTING UJI =====================
#define DT      0.005f      // 200 Hz
#define UMAX    12.0f
#define GUARD   0.015f      // motor dimatikan kalau cart sejauh ini dari stopper [m]

#define V_STEP  9.0f        // tegangan uji step [V] (harus > tegangan mulai bergerak, rig ini ~5 V)
#define T_STEP  0.30f       // lama tiap setengah doublet [s]
#define V_SIN   8.0f        // amplitudo uji sinus [V]
#define N_SIN   4           // jumlah periode sinus
#define K_DRIFT 25.0f       // penahan hanyut saat sinus [V/m] (0 = open loop murni)
#define X_SOFT  0.08f       // input dihentikan lebih awal kalau cart sejauh ini dari tengah [m]
#define V_IMP   11.0f       // tegangan impuls [V]
#define T_IMP   0.10f       // lama impuls [s]
#define T_REKAM 6.0f        // rekam ayunan bebas setelah input [s]
#define CONTINUOUS 1        // 1 = step (gelombang kotak) dan sinus jalan terus sampai x ditekan; 0 = durasi tetap

// ===================== MODE =====================
#define MODE_IDLE   0
#define MODE_HOME   1
#define MODE_INPUT  2
#define MODE_FREE   3
#define MODE_BACK   5

#define TEST_STEP 1
#define TEST_SIN  2
#define TEST_IMP  3

int mode = MODE_IDLE, stepNo = 0, test = 0;
float tMode = 0;
unsigned long cycle = 0;
bool logOn = true, homed = false;

// ===================== ENCODER =====================
volatile long cartCount = 0, poleCount = 0;
void IRAM_ATTR isrCartA() { cartCount += (digitalRead(PIN_CART_A) == digitalRead(PIN_CART_B)) ? 1 : -1; }
void IRAM_ATTR isrCartB() { cartCount += (digitalRead(PIN_CART_A) != digitalRead(PIN_CART_B)) ? 1 : -1; }
void IRAM_ATTR isrPendA() { poleCount += (digitalRead(PIN_PEND_A) == digitalRead(PIN_PEND_B)) ? 1 : -1; }
void IRAM_ATTR isrPendB() { poleCount += (digitalRead(PIN_PEND_A) != digitalRead(PIN_PEND_B)) ? 1 : -1; }

long cartMid = 0, poleZero = 0;
float xHalt = 0.5f * IP_TRAVEL - GUARD;
float xPos = 0, xVel = 0, theta = PI, omega = 0, uNow = 0;

// ===================== DASAR =====================
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float sgnf(float v) { return (v > 0) - (v < 0); }
float wrapPi(float a) { a = fmodf(a + PI, 2.0f * PI); if (a < 0) a += 2.0f * PI; return a - PI; }
long readCart() { noInterrupts(); long c = cartCount; interrupts(); return c; }
long readPole() { noInterrupts(); long c = poleCount; interrupts(); return c; }
float measX()  { return IP_DIR_CART * (readCart() - cartMid) * IP_Q_CART; }
float measTh() { return PI + IP_DIR_POLE * (readPole() - poleZero) * (2.0f * PI / IP_POLE_CPR); }

void pwmWrite(uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(PIN_ENB, duty);
#else
  ledcWrite(0, duty);
#endif
}
void motor(float u) {   // volt (duty = |u| / VSUPPLY), sama dengan identifikasi
  u = clampf(u, -UMAX, UMAX) * IP_DIR_MOTOR;
  uint32_t duty = (uint32_t)(fabsf(u) / IP_VSUPPLY * 1023.0f + 0.5f);
  if (duty == 0)  { digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, LOW); }
  else if (u > 0) { digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW); }
  else            { digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH); }
  pwmWrite(duty);
}
void setMode(int m) { mode = m; tMode = 0; stepNo = 0; }

// ===================== PENGUKURAN =====================
// kecepatan = selisih posisi dalam jendela 40 ms (tanpa model -> murni hasil ukur)
#define NWIN 8
float xBuf[NWIN], tBuf[NWIN]; int iBuf = 0;
void senseReset() {
  xPos = measX(); theta = measTh(); xVel = 0; omega = 0;
  for (int i = 0; i < NWIN; i++) { xBuf[i] = xPos; tBuf[i] = theta; }
}
void sense() {
  float x = measX(), th = measTh();
  float vx = (x - xBuf[iBuf]) / (NWIN * DT), vt = (th - tBuf[iBuf]) / (NWIN * DT);
  xBuf[iBuf] = x; tBuf[iBuf] = th; iBuf = (iBuf + 1) % NWIN;
  xVel += 0.5f * (vx - xVel); omega += 0.5f * (vt - omega);
  xPos = x; theta = th;
}

// ===================== GERAK KE TENGAH =====================
float mvPush = 0, mvOk = 0;
bool moveTo(float xs, float& u, float tol) {
  float e = xs - xPos;
  if (fabsf(e) < tol && fabsf(xVel) < 0.01f) { mvOk += DT; u = 0; return mvOk > 0.25f; }
  mvOk = 0;
  float ev = clampf(1.5f * e, -0.08f, 0.08f) - xVel;
  mvPush = clampf(mvPush + 25.0f * ev * DT, -UMAX, UMAX);
  float ff = (fabsf(e) > tol) ? 0.8f * IP_VF * tanhf(ev / 0.01f) : 0.0f;
  u = clampf(mvPush + 40.0f * ev + ff, -UMAX, UMAX);
  return false;
}
void nextStep(int s) { stepNo = s; tMode = 0; mvPush = 0; mvOk = 0; }

// cari tengah: batang diam -> nol sudut, ke kiri sampai mentok, lalu ke tengah
long pzRef = 0; float pzStill = 0, hmU = 0, hmStill = 0; bool hmMoving = false;
float homing() {
  float u = 0;
  switch (stepNo) {
    case 0:
      if (tMode < DT) { pzRef = readPole(); pzStill = 0; Serial.println("# menunggu batang diam..."); }
      if (labs(readPole() - pzRef) > 2) { pzRef = readPole(); pzStill = 0; } else pzStill += DT;
      if (pzStill > 1.0f || tMode > 15.0f) { poleZero = readPole(); senseReset(); hmU = 0.8f; hmMoving = false; hmStill = 0; nextStep(1); }
      break;
    case 1:
      u = -hmU;
      if (!hmMoving) {
        hmU += 2.0f * DT;
        if (fabsf(xVel) > 0.01f) { hmMoving = true; hmU = fminf(hmU + 0.6f, UMAX); }
        else if (hmU > UMAX && tMode > 7.0f) { hmMoving = true; hmStill = 1.0f; hmU = UMAX; }
      } else {
        if (fabsf(xVel) < 0.03f) hmU = fminf(hmU + 3.0f * DT, UMAX);
        else if (fabsf(xVel) > 0.08f) hmU = fmaxf(hmU - 1.5f * DT, 0.5f);
        if (fabsf(xVel) < 0.004f && hmU >= UMAX - 0.5f) hmStill += DT; else hmStill = 0;
        if (hmStill > 0.25f) {
          cartMid = readCart() + IP_DIR_CART * (IP_SPAN_COUNTS / 2);
          Serial.printf("# limiter kiri di count %ld -> tengah di count %ld\n", readCart(), cartMid);
          senseReset(); u = 0; nextStep(2);
        }
      }
      if (tMode > 20.0f) { Serial.println("# !! limiter kiri tidak ketemu"); setMode(MODE_IDLE); }
      break;
    case 2:
      if (moveTo(0, u, 0.004f) || tMode > 8.0f) {
        homed = true; setMode(MODE_IDLE);
        Serial.println("# SIAP: s = step, b = sinus, i = impuls (batang harus menggantung diam)");
      }
      break;
  }
  return u;
}

// ===================== INPUT OPEN LOOP =====================
float wSin = 0;
// tegangan uji pada waktu t sejak mulai; return false kalau input sudah selesai
bool inputAt(float t, float& u) {
  switch (test) {
    case TEST_STEP:
      if (CONTINUOUS) {   // gelombang kotak: +V T_STEP, -V 2 T_STEP, +V 2 T_STEP, ... (rata-rata posisi tetap di tengah)
        float ph = (t < T_STEP) ? 0.0f : fmodf(t - T_STEP, 4.0f * T_STEP);
        u = ((t < T_STEP) || ph >= 2.0f * T_STEP ? V_STEP : -V_STEP) - K_DRIFT * xPos;
        return true;
      }
      if (t < T_STEP) { u = V_STEP; return true; }
      if (t < 2 * T_STEP) { u = -V_STEP; return true; }
      return false;
    case TEST_SIN:
      if (CONTINUOUS || t < N_SIN * 2.0f * PI / wSin) { u = V_SIN * sinf(wSin * t) - K_DRIFT * xPos; return true; }
      return false;
    case TEST_IMP:
      if (t < T_IMP) { u = V_IMP; return true; }
      return false;
  }
  return false;
}

void startTest(int k, const char* name) {
  test = k;
  setMode(MODE_INPUT);
  Serial.printf("# >> UJI %s (open loop)%s\n", name, (CONTINUOUS && k != TEST_IMP) ? " - jalan terus, tekan Stop untuk berhenti" : "");
}

// ===================== PERINTAH =====================
void command(char c) {
  if (c == 'l') { logOn = !logOn; return; }
  if (c == 'x' && mode == MODE_INPUT) {   // hentikan input, tetap rekam ayunan bebas lalu kembali ke tengah
    setMode(MODE_FREE); Serial.println("# input dihentikan, rekam ayunan bebas... (x lagi = mati total)"); return;
  }
  if (c == 'x') { setMode(MODE_IDLE); motor(0); Serial.println("# STOP"); return; }
  if (mode != MODE_IDLE) { Serial.println("# sedang jalan, kirim x dulu"); return; }
  if (c == 'c') { setMode(MODE_HOME); return; }
  if (!homed) { Serial.println("# belum cari tengah, kirim c"); return; }
  if (fabsf(wrapPi(theta)) < 3.0f || fabsf(omega) > 0.2f) { Serial.println("# batang belum menggantung diam, tunggu dulu"); return; }
  if (c == 's') startTest(TEST_STEP, "STEP");
  if (c == 'b') startTest(TEST_SIN, "SINUS");
  if (c == 'i') startTest(TEST_IMP, "IMPULS");
}

void controlStep() {
  cycle++;
  sense();
  float u = 0;
  switch (mode) {
    case MODE_HOME: u = homing(); break;
    case MODE_INPUT:
      if (!inputAt(tMode, u)) { u = 0; setMode(MODE_FREE); Serial.println("# input selesai, rekam ayunan bebas..."); }
      else if (fabsf(xPos) > X_SOFT) {   // cart sudah jauh dari tengah -> hentikan input sebelum kena stopper
        u = 0; setMode(MODE_FREE);
        Serial.printf("# input dihentikan lebih awal: cart di %.3f m (kecilkan V_STEP / V_SIN kalau sering terjadi)\n", xPos);
      }
      break;
    case MODE_FREE:
      u = 0;
      if (tMode > T_REKAM) { setMode(MODE_BACK); Serial.println("# kembali ke tengah"); }
      break;
    case MODE_BACK:
      if (moveTo(0, u, 0.005f) || tMode > 8.0f) { u = 0; setMode(MODE_IDLE); Serial.printf("# SIAP lagi (cart di x = %.1f cm)\n", xPos * 100.0f); }
      break;
    default: u = 0; break;
  }
  // pengaman rel (berlaku untuk semua mode kecuali cari tengah)
  if (mode != MODE_HOME && mode != MODE_IDLE && fabsf(xPos) > xHalt) {
    Serial.printf("# !! STOP: cart di %.3f m, terlalu dekat stopper (kecilkan V_STEP / V_SIN)\n", xPos);
    setMode(MODE_IDLE); u = 0;
  }
  uNow = u;
  motor(u);
  tMode += DT;

  if (logOn && cycle % 4 == 0)   // 50 Hz
    Serial.printf("D,%lu,%d,%.4f,%.4f,%.3f,%.3f,%.2f,%.4f,%.4f\n",
                  (unsigned long)(cycle * 5), mode, xPos, wrapPi(theta), xVel, omega, u, xPos, wrapPi(theta));
}

// ===================== SETUP & LOOP =====================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_CART_A, INPUT_PULLUP); pinMode(PIN_CART_B, INPUT);
  pinMode(PIN_PEND_A, INPUT_PULLUP); pinMode(PIN_PEND_B, INPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_ENB, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(0, PWM_FREQ, PWM_BITS); ledcAttachPin(PIN_ENB, 0);
#endif
  motor(0);
  attachInterrupt(digitalPinToInterrupt(PIN_CART_A), isrCartA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_CART_B), isrCartB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_PEND_A), isrPendA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_PEND_B), isrPendB, CHANGE);
  wSin = sqrtf(IP_W0SQ);   // sinus di frekuensi alami batang -> ayunan paling besar
  poleZero = readPole();
  senseReset();
  Serial.println("# ARDUINO 0: UJI OPEN LOOP. s step, b sinus, i impuls, x stop, c cari tengah, l telemetri");
#ifdef IP_BUILD
  Serial.printf("# header PendulumParams dibuat %s: rel %.1f cm = %ld count, DIR_CART %d, DIR_POLE %d\n",
                IP_BUILD, IP_TRAVEL * 100.0f, (long)IP_SPAN_COUNTS, IP_DIR_CART, IP_DIR_POLE);
#else
  Serial.println("# !! header PendulumParams LAMA (tanpa IP_BUILD): jalankan ip_master lalu upload ulang");
#endif
  setMode(MODE_HOME);
}

unsigned long tLast = 0;
void loop() {
  while (Serial.available()) { char c = Serial.read(); if (c > ' ') command(c); }
  unsigned long now = micros();
  if (now - tLast >= 5000) {
    if (now - tLast > 50000) tLast = now; else tLast += 5000;
    controlStep();
  }
}