/*
 * ARDUINO 2 - INVERTED PENDULUM: LQI (ESP32 + L298N)
 *   estimator : alpha-beta (turunan encoder terfilter + model), TANPA Kalman
 *   swing-up  : kendali energi
 *   balance   : LQI, gain dari MATLAB (PendulumParams.h)
 *
 * Butuh library PendulumParams (dibuat ip_master.m) di Documents/Arduino/libraries/PendulumParams/
 *
 * Perintah Serial (115200): c = cari tengah lagi, b = balance (angkat batang), s = swing-up,
 *                           x = stop, l = telemetri on/off
 * Telemetri 50 Hz: D,t_ms,mode,x,th,v,w,u,x_ukur,th_ukur
 * Saat menyala: batang menggantung diam, cart bebas -> otomatis cari tengah.
 */
#include <Arduino.h>
#include <math.h>
#include "PendulumParams.h"

// ===================== PIN =====================
// ===================== PIN =====================
#define PIN_CART_A 32
#define PIN_CART_B 33
#define PIN_PEND_A 25
#define PIN_PEND_B 26
#define PIN_ENB    18
#define PIN_IN3    19
#define PIN_IN4    21
#define PWM_FREQ 1000
#define PWM_BITS 10

// ===================== SETTING =====================
#define DT    IP_TS
#define GRAV  9.81f
#define GUARD 0.015f          // motor mati darurat sejauh ini sebelum stopper [m]
#define UMAX  IP_UMAX

// swing-up
#define X_SW    0.08f
#define W_SW    1.2f
#define K_EN    4.0f
#define EN_AIM  0.05f        // target energi sedikit di atas 0 (melawan redaman)
#define T_LEAD  0.20f
#define KP_SV   220.0f
#define KD_SV   28.0f
#define X_START 0.04f
#define A_BRAKE 8.0f
#define CATCH_ANG 0.30f
#define CATCH_EN  -0.25f
#define CATCH_U   IP_CATCH_U
#define FALL_ANG  0.60f
#define AUTO_REPUMP true
#define PUMP_TIMEOUT 45.0f
#define FRIC_K  0.7f        // seberapa besar gesek dikompensasi saat balance (0..1)
#define FRIC_V  IP_FRIC_V       // kehalusan kompensasi [m/s]; makin besar makin halus


// ===================== MODE =====================
#define MODE_IDLE   0
#define MODE_HOME   1
#define MODE_SWING  2
#define MODE_CENTER 3
#define MODE_BAL    4
#define MODE_HALT   5

int mode = MODE_IDLE, stepNo = 0;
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
float xWall = 0.5f * IP_TRAVEL - GUARD - 0.01f;   // batas lunak: balance dianggap gagal kalau cart akan melewati ini
float w2 = IP_W0SQ;
float xInt = 0;

// state estimasi
float xPos = 0, xVel = 0, theta = PI, omega = 0, uNow = 0;
float zX = 0, zTh = PI;    // pengukuran terakhir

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
void motor(float u) {   // volt, sama seperti saat identifikasi (duty = |u| / VSUPPLY)
  u = clampf(u, -UMAX, UMAX) * IP_DIR_MOTOR;
  uint32_t duty = (uint32_t)(fabsf(u) / IP_VSUPPLY * 1023.0f + 0.5f);
  if (duty == 0)  { digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, LOW); }
  else if (u > 0) { digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW); }
  else            { digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH); }
  pwmWrite(duty);
}
void setMode(int m) { mode = m; tMode = 0; stepNo = 0; }

// ===================== ESTIMATOR ALPHA-BETA =====================
// prediksi pakai model (percepatan), lalu koreksi dengan gain tetap alpha, beta = alpha^2/(2-alpha)
float abXp = 0, abXv = 0, abTp = PI, abTv = 0;
void abOut() { xPos = abXp; xVel = abXv; theta = abTp; omega = abTv; }
void estReset() { abXp = measX(); abXv = 0; abTp = measTh(); abTv = 0; abOut(); }
void abTrack(float& p, float& v, float z, float acc, float alpha) {
  float beta = alpha * alpha / (2.0f - alpha);
  float pp = p + DT * v + 0.5f * DT * DT * acc;
  float vp = v + DT * acc;
  float r = z - pp;
  p = pp + alpha * r;
  v = vp + (beta / DT) * r;
}
void estUpdate(float u, bool useModel, float zx, float zth) {
  float aCart = 0, aPole = 0;
  if (useModel) {
    aCart = -IP_C * abXv + IP_B * (u - IP_VF * tanhf(abXv / 0.01f));
    aPole = w2 * sinf(abTp) - (w2 / GRAV) * aCart * cosf(abTp) - IP_DPEND * abTv;
  }
  abTrack(abXp, abXv, zx, aCart, IP_AB_CART);
  abTrack(abTp, abTv, zth, aPole, IP_AB_POLE);
  abOut();
}

// ===================== KONTROL =====================
float poleEnergy() { return omega * omega / (2.0f * w2) + cosf(theta) - 1.0f; }

float accelToVolt(float aCmd) {
  float u = (aCmd + IP_C * xVel) / IP_B;
  float fr = (fabsf(xVel) < 0.01f) ? IP_VS : IP_VF;   // cart diam -> lawan gesek statis
  u += fr * tanhf((xVel + 0.04f * aCmd) / 0.01f);
  return clampf(u, -UMAX, UMAX);
}

float mvPush = 0, mvOk = 0;
bool moveTo(float xs, float& u, float tol) {
  float e = xs - xPos;
  if (fabsf(e) < tol && fabsf(xVel) < 0.01f) { mvOk += DT; u = 0; return mvOk > 0.25f; }
  mvOk = 0;
  float ev = clampf(1.5f * e, -0.08f, 0.08f) - xVel;
  mvPush = clampf(mvPush + 25.0f * ev * DT, -UMAX, UMAX);
  // feedforward gesek: motor lemah / gesek besar (VF tinggi) tetap bisa menggeser cart
  float ff = (fabsf(e) > tol) ? 0.8f * IP_VF * tanhf(ev / 0.01f) : 0.0f;   // hanya saat masih jauh dari target
  u = clampf(mvPush + 40.0f * ev + ff, -UMAX, UMAX);
  return false;
}
void nextStep(int s) { stepNo = s; tMode = 0; mvPush = 0; mvOk = 0; }

// cari tengah: batang diam -> nol sudut, jalan ke kiri sampai mentok, lalu ke tengah
long pzRef = 0; float pzStill = 0, hmU = 0, hmStill = 0; bool hmMoving = false;
float homing() {
  float u = 0;
  switch (stepNo) {
    case 0:
      if (tMode < DT) { pzRef = readPole(); pzStill = 0; Serial.println("# menunggu batang diam..."); }
      if (labs(readPole() - pzRef) > 2) { pzRef = readPole(); pzStill = 0; } else pzStill += DT;
      if (pzStill > 1.0f || tMode > 15.0f) { poleZero = readPole(); estReset(); hmU = 0.8f; hmMoving = false; hmStill = 0; nextStep(1); }
      break;
    case 1:   // ke kiri pelan sampai mentok
      u = -hmU;
      if (!hmMoving) {
        hmU += 2.0f * DT;
        if (fabsf(xVel) > 0.01f) { hmMoving = true; hmU = fminf(hmU + 0.6f, UMAX); }
        else if (hmU > UMAX && tMode > 7.0f) { hmMoving = true; hmStill = 1.0f; hmU = UMAX; }   // sudah mentok dari awal
      }
      else {
        if (fabsf(xVel) < 0.03f) hmU = fminf(hmU + 3.0f * DT, UMAX);
        else if (fabsf(xVel) > 0.08f) hmU = fmaxf(hmU - 1.5f * DT, 0.5f);
        // baru dianggap mentok kalau tetap diam walau didorong hampir penuh (bukan sekadar seret)
        if (fabsf(xVel) < 0.004f && hmU >= UMAX - 0.5f) hmStill += DT; else hmStill = 0;
        if (hmStill > 0.25f) {
          cartMid = readCart() + IP_DIR_CART * (IP_SPAN_COUNTS / 2);
          Serial.printf("# limiter kiri di count %ld -> tengah di count %ld\n", readCart(), cartMid);
          estReset(); u = 0; nextStep(2);
        }
      }
      if (tMode > 20.0f) { Serial.println("# !! limiter kiri tidak ketemu"); setMode(MODE_HALT); }
      break;
    case 2:   // ke tengah
      if (moveTo(0, u, 0.004f) || tMode > 8.0f) {
        homed = true; setMode(MODE_IDLE);
        Serial.println("# SIAP: kirim s (swing-up) atau b (balance, angkat batang)");
      }
      break;
  }
  return u;
}

bool swStart = true, wantRepump = false; float swClock = 0, swPrev = 0, swDs = 0;
uint8_t catchCount = 0;
void startBalance() { xInt = 0; setMode(MODE_BAL); Serial.println("# >> BALANCE"); }

float swingUp() {
  float en = poleEnergy();
  if (en < -1.995f) swStart = true; else if (en > -1.99f) swStart = false;   // goyang awal hanya saat batang hampir diam
  float xRef;
  if (swStart) {
    swClock += DT;
    xRef = X_START * sinf(sqrtf(w2) * swClock);
    swPrev = omega * cosf(theta);
  } else {
    float s = omega * cosf(theta);
    float ds = (s - swPrev) / DT;
    swPrev = s;
    swDs += 0.2f * (ds - swDs);
    float gain = clampf(K_EN * (EN_AIM - en), -0.5f, 1.0f);
    xRef = X_SW * gain * tanhf((s + T_LEAD * swDs) / W_SW);
  }
  float a = KP_SV * (xRef - xPos) - KD_SV * xVel;
  float room = xWall - fabsf(xPos);
  if (xPos * xVel > 0 && room < xVel * xVel / (2 * A_BRAKE) + 0.005f) a = -sgnf(xVel) * A_BRAKE;
  float thw = wrapPi(theta);
  float uLqi = -(IP_K[0] * xPos + IP_K[1] * thw + IP_K[2] * xVel + IP_K[3] * omega);
  if (fabsf(thw) < CATCH_ANG && en > CATCH_EN && fabsf(uLqi) < CATCH_U * UMAX && fabsf(xPos) < xWall - 0.035f) {
    startBalance(); return 0;
  }
  if (tMode > PUMP_TIMEOUT) { Serial.println("# >> swing-up timeout"); setMode(MODE_IDLE); return 0; }
  return accelToVolt(a);
}

float balance() {
  float thw = wrapPi(theta);
  float stopDist = xVel * xVel / (2.0f * (IP_B * UMAX + IP_C * fabsf(xVel)));
  bool railEnd = xPos * xVel > 0 && fabsf(xPos) + 1.5f * stopDist + 0.005f > xWall;
  if (fabsf(thw) > FALL_ANG || railEnd) {
    Serial.printf("# >> batang jatuh (%.2f rad)\n", thw);
    if (wantRepump && AUTO_REPUMP) setMode(MODE_CENTER); else setMode(MODE_IDLE);
    return 0;
  }
  float u = -(IP_K[0] * xPos + IP_K[1] * thw + IP_K[2] * xVel + IP_K[3] * omega + IP_K[4] * xInt);
  if (fabsf(u) < UMAX) xInt = clampf(xInt + DT * (0.0f - xPos), -IP_I_LIM, IP_I_LIM);   // anti-windup
  float aPred = -IP_C * xVel + IP_B * u;
  u += FRIC_K * IP_VF * tanhf((xVel + 0.03f * aPred) / FRIC_V);   // kompensasi gesek (halus, supaya tidak bergetar)
  return clampf(u, -UMAX, UMAX);
}

// ===================== PERINTAH =====================
void command(char c) {
  if (c == 'l') { logOn = !logOn; return; }
  if (c == 'x') { setMode(MODE_IDLE); motor(0); Serial.println("# STOP"); return; }
  if (mode == MODE_HOME || mode == MODE_SWING || mode == MODE_CENTER || mode == MODE_BAL) {
    Serial.println("# sedang jalan, kirim x dulu"); return;
  }
  if (c == 'c') { setMode(MODE_HOME); return; }
  if (!homed) { Serial.println("# belum cari tengah, kirim c"); return; }
  if (c == 's') { wantRepump = true; swStart = true; swClock = 0; swDs = 0; setMode(MODE_SWING); Serial.println("# >> SWING-UP"); }
  if (c == 'b') { wantRepump = false; setMode(MODE_IDLE); stepNo = 1; catchCount = 0; Serial.println("# angkat batang pelan-pelan ke atas..."); }
}

long stallRef = 0; float stallT = 0;

void controlStep() {
  cycle++;
  zX = measX(); zTh = measTh();
  bool useModel = (mode == MODE_SWING || mode == MODE_BAL);   // saat cari tengah (CENTER) tanpa model: gesek statis besar membuat model meleset
  estUpdate(uNow, useModel, zX, zTh);

  float u = 0;
  switch (mode) {
    case MODE_IDLE:
      if (stepNo == 1) {   // mode b: tangkap saat batang dekat tegak
        bool nearTop = fabsf(wrapPi(theta)) < 0.08f && fabsf(omega) < 1.5f && fabsf(xPos) < xWall;
        catchCount = nearTop ? catchCount + 1 : 0;
        if (catchCount >= 4) startBalance();
      }
      break;
    case MODE_HOME:  u = homing(); break;
    case MODE_SWING: u = swingUp(); break;
    case MODE_BAL:   u = balance(); break;
    case MODE_CENTER:
      if (fabsf(xVel) > 0.05f && tMode < 1.0f) { u = -sgnf(xVel) * UMAX; mvPush = 0; }
      else if (moveTo(0, u, 0.01f)) { swStart = true; swClock = 0; swDs = 0; setMode(MODE_SWING); }
      break;
    default: u = 0; break;
  }

  bool active = (mode == MODE_SWING || mode == MODE_BAL || mode == MODE_CENTER);
  if (active && fabsf(xPos) > xHalt) {
    Serial.printf("# !! HALT: cart di %.3f m, terlalu dekat stopper\n", xPos);
    setMode(MODE_HALT); u = 0;
  }
  if (active && fabsf(u) > 0.75f * UMAX) {   // tegangan besar terus-menerus
    long cc = readCart();
    if (labs(cc - stallRef) < 3) stallT += DT; else { stallT = 0; stallRef = cc; }
    if (stallT > 1.5f) { Serial.println("# !! HALT: motor jalan tapi encoder cart diam"); setMode(MODE_HALT); u = 0; }
  } else { stallT = 0; stallRef = readCart(); }

  uNow = u;
  motor(u);
  tMode += DT;

  if (logOn && cycle % 4 == 0)   // 50 Hz
    Serial.printf("D,%lu,%d,%.4f,%.4f,%.3f,%.3f,%.2f,%.4f,%.4f\n",
                  (unsigned long)(cycle * 5), mode, xPos, wrapPi(theta), xVel, omega, u, zX, wrapPi(zTh));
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
  poleZero = readPole();
  estReset();
  Serial.println("# LQI AB tuned (parameter tangkap dan gesek dari header). c cari tengah, s swing-up, b balance, x stop, l telemetri");
  Serial.printf("# K = %.2f %.2f %.2f %.2f %.2f\n", IP_K[0], IP_K[1], IP_K[2], IP_K[3], IP_K[4]);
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
