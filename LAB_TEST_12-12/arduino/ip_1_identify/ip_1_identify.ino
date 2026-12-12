/*
 * ARDUINO 1 - IDENTIFIKASI PARAMETER HARDWARE INVERTED PENDULUM (ESP32 + L298N)
 *
 * Yang diukur:
 *   1. arah encoder cart & batang (otomatis)
 *   2. limiter kiri/kanan -> meter per count, titik tengah
 *   3. tegangan/PWM minimum agar cart mulai bergerak (gesek statis), kanan & kiri
 *   4. respon step motor di beberapa tegangan -> model dv/dt = -C v + B (u - VF sgn v)
 *      (C = gesek viskos, B = gain motor, VF = gesek Coulomb dalam volt)
 *   5. ayunan bebas batang -> periode, w0^2, panjang ekuivalen, redaman
 *
 * Cara pakai:
 *   - batang menggantung diam, cart bebas di rel
 *   - kirim 'r' dari Serial Monitor (115200) ATAU jalankan ip_master.m di MATLAB
 *   - hasil dikirim sebagai baris "P,NAMA,nilai" (dibaca MATLAB)
 *   Perintah lain: e = lihat encoder, p = lihat level pin A/B encoder,
 *                  m = tes motor +/-8V, f = tes motor tenaga penuh
 */
#include <Arduino.h>
#include <math.h>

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
#define DT        0.005f    // 200 Hz
#define TRAVEL    0.275f    // jarak tempuh cart mentok-ke-mentok [m] (ukur pakai penggaris)
#define VSUPPLY   12.0f     // tegangan adaptor [V]
#define POLE_CPR  4000.0f   // 1000 ppr x 4
#define DIR_POLE_GUESS -1   // tebakan awal tanda sudut, dicek otomatis
#define DIR_MOTOR 1         // biarkan 1: arah x positif = arah cart saat tegangan +

float stepV[8];   // tegangan uji step, diisi otomatis dari tegangan mulai bergerak

// ===================== VARIABEL =====================
volatile long cartCount = 0, poleCount = 0;
void IRAM_ATTR isrCartA() { cartCount += (digitalRead(PIN_CART_A) == digitalRead(PIN_CART_B)) ? 1 : -1; }
void IRAM_ATTR isrCartB() { cartCount += (digitalRead(PIN_CART_A) != digitalRead(PIN_CART_B)) ? 1 : -1; }
void IRAM_ATTR isrPendA() { poleCount += (digitalRead(PIN_PEND_A) == digitalRead(PIN_PEND_B)) ? 1 : -1; }
void IRAM_ATTR isrPendB() { poleCount += (digitalRead(PIN_PEND_A) != digitalRead(PIN_PEND_B)) ? 1 : -1; }

int dirCart = 1, dirPole = DIR_POLE_GUESS;
float qCart = 3.0e-5f;      // m/count (tebakan sebelum limiter diukur)
long cartMid = 0, poleZero = 0, spanCounts = 0;
float xPos = 0, xVel = 0, phi = 0, omega = 0;   // phi = simpangan batang dari posisi menggantung
unsigned long tNext = 0;
bool failed = false;
float vFric = 0;            // perkiraan tegangan gesek (dari langkah [1]), dipakai moveTo

// hasil
float vsPos = 0, vsNeg = 0;          // tegangan mulai bergerak
float mC = 0, mB = 0, mVF = 0;       // model motor
float vss[8];                        // kecepatan tunak tiap step
float tPeriod = 0, T0raw = 0, w0sq = 0, zeta = 0, dPend = 0, ampMean = 0;

// ===================== DASAR =====================
long readCart() { noInterrupts(); long c = cartCount; interrupts(); return c; }
long readPole() { noInterrupts(); long c = poleCount; interrupts(); return c; }
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float sgnf(float v) { return (v > 0) - (v < 0); }

void pwmWrite(uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(PIN_ENB, duty);
#else
  ledcWrite(0, duty);
#endif
}

// u dalam volt (duty = |u| / VSUPPLY), u = 0 -> motor lepas (coast)
void motor(float u) {
  u = clampf(u, -VSUPPLY, VSUPPLY) * DIR_MOTOR;
  uint32_t duty = (uint32_t)(fabsf(u) / VSUPPLY * 1023.0f + 0.5f);
  if (duty == 0)  { digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, LOW); }
  else if (u > 0) { digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW); }
  else            { digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH); }
  pwmWrite(duty);
}

// rem motor (IN3 = IN4, EN penuh) -> cart terkunci
void motorBrake() { digitalWrite(PIN_IN3, LOW); digitalWrite(PIN_IN4, LOW); pwmWrite(1023); }

// tunggu sampai 5 ms berikutnya
void tick() {
  tNext += 5000;
  while ((long)(micros() - tNext) < 0) { }
}
void tickReset() { tNext = micros(); }

// baca encoder + kecepatan terfilter
// kecepatan = selisih posisi dalam jendela 40 ms (bukan per 5 ms), supaya encoder
// beresolusi kasar (rig dengan count sedikit) tidak membuat kecepatan loncat-loncat
// -> motor tidak bergetar
#define NWIN 8
float xBuf[NWIN], pBuf[NWIN]; int iBuf = 0;
void sense() {
  float x = dirCart * (readCart() - cartMid) * qCart;
  float p = dirPole * (readPole() - poleZero) * (2.0f * PI / POLE_CPR);
  float vx = (x - xBuf[iBuf]) / (NWIN * DT);     // xBuf[iBuf] = posisi 40 ms lalu
  float vp = (p - pBuf[iBuf]) / (NWIN * DT);
  xBuf[iBuf] = x; pBuf[iBuf] = p; iBuf = (iBuf + 1) % NWIN;
  xVel += 0.5f * (vx - xVel);
  omega += 0.5f * (vp - omega);
  xPos = x; phi = p;
}
void senseReset() {
  float x = dirCart * (readCart() - cartMid) * qCart;
  float p = dirPole * (readPole() - poleZero) * (2.0f * PI / POLE_CPR);
  for (int i = 0; i < NWIN; i++) { xBuf[i] = x; pBuf[i] = p; }
  xPos = x; phi = p; xVel = 0; omega = 0;
}

void fail(const char* msg) {
  motor(0);
  Serial.print("# !! GAGAL: "); Serial.println(msg);
  Serial.println("P,FAIL,1");
  failed = true;
}

// ===================== GERAK =====================
// tunggu batang diam (1 s), maksimal tmax detik
bool waitPoleStill(float tmax) {
  long ref = readPole(); float still = 0, t = 0;
  tickReset();
  while (t < tmax) {
    tick(); t += DT;
    long c = readPole();
    if (labs(c - ref) > 2) { ref = c; still = 0; } else still += DT;
    if (still >= 1.0f) return true;
  }
  return false;
}

// rem aktif sampai cart berhenti
void stopCart() {
  tickReset();
  for (int i = 0; i < 100; i++) {
    tick(); sense();
    if (fabsf(xVel) < 0.02f) break;
    motor(-sgnf(xVel) * 8.0f);
  }
  motor(0);
  for (int i = 0; i < 40; i++) { tick(); sense(); }
}

// pindah ke posisi xs (kontrol kecepatan + integral, tidak butuh model)
bool moveTo(float xs, float tol, float tmax) {
  float push = 0, ok = 0, t = 0;
  tickReset(); senseReset();
  while (t < tmax) {
    tick(); sense(); t += DT;
    float e = xs - xPos;
    if (fabsf(e) < tol && fabsf(xVel) < 0.01f) {
      motor(0); ok += DT;
      if (ok > 0.25f) return true;
      continue;
    }
    ok = 0;
    float ev = clampf(1.5f * e, -0.08f, 0.08f) - xVel;
    push = clampf(push + 25.0f * ev * DT, -10.0f, 10.0f);
    motor(clampf(push + 40.0f * ev + vFric * tanhf(ev / 0.01f), -11.0f, 11.0f));
  }
  motor(0);
  return false;
}

// jalan pelan ke satu arah sampai mentok, return count encoder di limiter
long homeTo(int dir) {
  float u = 0.8f, still = 0, t = 0; bool moving = false;
  // baru dianggap limiter kalau tetap diam walau didorong hampir penuh (bukan sekadar seret)
  const float uMax = 12.0f, uLim = 11.5f;
  tickReset(); senseReset();
  while (t < 20.0f) {
    tick(); sense(); t += DT;
    motor(dir * u);
    if (!moving) {
      u += 2.0f * DT;
      if (fabsf(xVel) > 0.01f) { moving = true; u = fminf(u + 0.6f, uMax); }
      else if (u > uMax && t > 7.0f) {   // tidak bisa bergerak ke arah ini -> cart sudah di limiter
        motor(0);                         // (langkah [1] sudah membuktikan motor & encoder jalan)
        Serial.printf("#   cart sudah di limiter %s (tidak bisa bergerak ke arah ini)\n", dir > 0 ? "kanan" : "kiri");
        return readCart();
      }
    } else {
      if (fabsf(xVel) < 0.03f) u = fminf(u + 3.0f * DT, uMax);
      else if (fabsf(xVel) > 0.08f) u = fmaxf(u - 1.5f * DT, 0.5f);
      // mentok baru dianggap limiter kalau motor sudah mendorong cukup kuat
      // (kalau cuma tersendat gesekan / pantulan per stopper, tegangan dinaikkan dulu)
      if (fabsf(xVel) < 0.004f && u >= uLim) still += DT; else still = 0;
      if (still > 0.25f) { motor(0); Serial.printf("#   limiter %s ketemu (count %ld)\n", dir > 0 ? "+" : "-", readCart()); return readCart(); }
    }
  }
  fail("limiter tidak ketemu");
  return 0;
}

// ===================== LANGKAH IDENTIFIKASI =====================
// dorong ke satu arah dengan tegangan naik pelan, berhenti begitu cart bergerak; return perubahan count
long pushTest(int dir, float& uOut) {
  long c0 = readCart();
  float u = 0;
  tickReset();
  while (u < 12.0f) {                      // naikkan 0 -> 12 V dalam 2,4 s, berhenti begitu cart bergerak ~1 mm
    tick(); u += 5.0f * DT; motor(dir * u);
    if (labs(readCart() - c0) > 30) break;
  }
  motor(0);
  for (int i = 0; i < 60; i++) tick();
  uOut = u;
  return readCart() - c0;
}

void stepDirections() {
  Serial.println("# [1] cek arah encoder cart");
  waitPoleStill(10);
  poleZero = readPole();
  float u1, u2;
  long d1 = pushTest(+1, u1);
  long d2 = pushTest(-1, u2);
  Serial.printf("# dorong + : %.1f V -> count %+ld | dorong - : %.1f V -> count %+ld\n", u1, d1, u2, d2);
  if (labs(d1) < 15 && labs(d2) < 15) { fail("cart tidak bergerak ke dua arah sampai 12 V (cek adaptor 12V, ENA/IN1/IN2, coupler motor, cart nyangkut)"); return; }
  // pakai arah yang geraknya jelas; kalau dua-duanya bergerak, tandanya harus berlawanan
  long dc;
  if (labs(d1) >= 15 && labs(d2) >= 15) {
    if ((d1 > 0) == (d2 > 0)) { fail("arah count tidak konsisten (cek kabel encoder cart A/B)"); return; }
    dc = d1;
  } else if (labs(d1) >= 15) dc = d1;
  else dc = -d2;                             // hanya arah - yang bergerak (cart mentok di satu sisi)
  dirCart = dc > 0 ? 1 : -1;
  vFric = 0.8f * fminf(u1, u2);
  Serial.printf("# tegangan + -> count cart %s, DIR_CART = %d\n", dc > 0 ? "naik" : "turun", dirCart);
}

void stepLimits() {
  Serial.println("# [2] cari limiter kiri dan kanan");
  long left = homeTo(-1);  if (failed) return;
  for (int i = 0; i < 60; i++) tick();
  long right = homeTo(+1); if (failed) return;
  spanCounts = labs(right - left);
  Serial.printf("# limiter: count %ld dan %ld (selisih %ld)\n", left, right, spanCounts);
  if (spanCounts < 200) { fail("jarak limiter terlalu kecil, cek encoder cart"); return; }
  qCart = TRAVEL / spanCounts;
  cartMid = (left + right) / 2;
  Serial.printf("# span %ld count -> %.3f um/count\n", spanCounts, qCart * 1e6f);
  if (!moveTo(0, 0.005f, 12) && fabsf(xPos) > 0.03f) { fail("cart tidak bisa kembali ke tengah dari limiter (cek cart nyangkut di stopper, coupler slip, L298N panas)"); return; }
}

// naikkan tegangan pelan-pelan sampai cart bergerak 1 mm
float breakaway(int dir) {
  if (!moveTo(-dir * 0.02f, 0.005f, 10) && fabsf(xPos + dir * 0.02f) > 0.03f) {
    fail("cart tidak bisa dipindah ke posisi uji (cek cart nyangkut / coupler slip / L298N panas)");
    return 11.0f;
  }
  waitPoleStill(5);
  senseReset();
  float x0 = xPos, u = 0;
  tickReset();
  while (u < 11.0f) {
    tick(); sense();
    u += 1.0f * DT;                       // 1 V per detik
    motor(dir * u);
    if (fabsf(xPos - x0) > 0.001f) break;
  }
  motor(0);
  Serial.printf("#   arah %s: mulai bergerak di %.2f V\n", dir > 0 ? "kanan" : "kiri", u);
  stopCart();
  return u;
}

void stepStatic() {
  Serial.println("# [3] tegangan minimum agar cart mulai bergerak");
  float p = 0, n = 0;
  for (int k = 0; k < 2; k++) { p += breakaway(+1); if (failed) return; n += breakaway(-1); if (failed) return; }
  vsPos = p / 2; vsNeg = n / 2;
  Serial.printf("# mulai bergerak: kanan %.2f V (duty %.1f%%), kiri %.2f V (duty %.1f%%)\n",
                vsPos, vsPos / VSUPPLY * 100, vsNeg, vsNeg / VSUPPLY * 100);
  if (vsPos >= 10.9f || vsNeg >= 10.9f) fail("cart tidak bergerak sampai 11 V");
}

// model motor dicocokkan ke POSISI (bukan kecepatan): posisi encoder tidak berisik
// walaupun resolusinya kasar, jadi C, B, VF tetap benar di rig mana pun.
//   v' = -C v + B (V - VF sgn V), v(0) = 0  ->  x(t) - x0 = vinf (t - (1 - e^-Ct)/C)
#define NPOS 200
float posT[8][NPOS], posX[8][NPOS]; int posN[8];

// untuk C tertentu: total error kuadrat semua run, vinf terbaik tiap run disimpan di vinf[]
double fitErr(double C, float* vinf) {
  double err = 0;
  for (int r = 0; r < 8; r++) {
    double sgg = 0, sgx = 0, sxx = 0;
    for (int i = 0; i < posN[r]; i++) {
      double t = posT[r][i], g = t - (1.0 - exp(-C * t)) / C, dx = posX[r][i];
      sgg += g * g; sgx += g * dx; sxx += dx * dx;
    }
    if (sgg <= 0) { vinf[r] = 0; continue; }
    vinf[r] = (float)(sgx / sgg);
    err += sxx - sgx * sgx / sgg;
  }
  return err;
}

void stepMotorModel() {
  Serial.println("# [4] respon step motor (model C, B, VF)");
  float vb = fmaxf(vsPos, vsNeg);
  for (int i = 0; i < 4; i++) {
    float lv = fminf(vb + 1.0f + (11.5f - vb - 1.0f) * i / 3.0f, 11.5f);   // 4 tegangan berbeda sampai 11.5 V
    stepV[2 * i] = lv; stepV[2 * i + 1] = -lv;
  }
  for (int run = 0; run < 8; run++) {
    float V = stepV[run], d = sgnf(V);
    moveTo(-d * 0.08f, 0.01f, 8);
    if (run == 0) waitPoleStill(5);
    for (int i = 0; i < 60; i++) tick();
    senseReset();
    float phi0 = phi, x0 = xPos; bool poleChecked = (run != 0);
    long prev = readCart();
    float t = 0; int div = 0;
    posN[run] = 0;
    tickReset();
    while (true) {
      tick(); sense(); t += DT;
      motor(V);
      if (!poleChecked && t >= 0.25f) {   // cart dipercepat ke kanan -> batang (bawah) harus ke phi positif
        poleChecked = true;
        float dphi = phi - phi0;
        if (fabsf(dphi) > 0.004f && dphi < 0) { dirPole = -dirPole; Serial.println("# tanda sudut batang dibalik"); }
        Serial.printf("# DIR_POLE = %d (dphi %.3f rad)\n", dirPole, fabsf(dphi));
      }
      if (posN[run] < NPOS) { posT[run][posN[run]] = t; posX[run][posN[run]] = xPos - x0; posN[run]++; }
      if (++div >= 2) {   // kirim sampel kecepatan tiap 10 ms (untuk grafik MATLAB)
        div = 0;
        long c = readCart();
        float v = dirCart * (c - prev) * qCart / (2 * DT);
        prev = c;
        Serial.printf("S,%d,%.2f,%d,%.4f\n", run, V, (int)(t * 1000), xVel);
        (void)v;
      }
      if (d * xPos > 0.06f || t > 1.0f) break;
    }
    motor(0);
    stopCart();
    Serial.printf("# step %+.1f V -> %d sampel posisi\n", V, posN[run]);
  }
  // cari C (grid log 2..150 1/s, lalu diperhalus)
  float vinf[8];
  double bestC = 2, bestE = 1e30;
  for (int k = 0; k <= 120; k++) {
    double C = 2.0 * pow(75.0, k / 120.0);
    double e = fitErr(C, vinf);
    if (e < bestE) { bestE = e; bestC = C; }
  }
  for (int k = -20; k <= 20; k++) {
    double C = bestC * pow(1.04, k / 20.0);
    double e = fitErr(C, vinf);
    if (e < bestE) { bestE = e; bestC = C; }
  }
  fitErr(bestC, vinf);
  // vinf = K V + c sgn V  -> K = B/C, VF = -c/K  (least squares 2x2)
  double a = 0, b = 0, dd = 0, r1 = 0, r2 = 0;
  for (int r = 0; r < 8; r++) {
    double V = stepV[r], sg = sgnf(stepV[r]);
    a += V * V; b += V * sg; dd += sg * sg; r1 += V * vinf[r]; r2 += sg * vinf[r];
    vss[r] = vinf[r];
  }
  double det = a * dd - b * b;
  if (fabs(det) < 1e-9) { fail("data step tidak cukup"); return; }
  double K = (r1 * dd - b * r2) / det, cc = (a * r2 - b * r1) / det;
  if (K <= 0 || bestC <= 2.01 || bestC >= 149) { fail("hasil fit motor tidak wajar (cek cart bergerak lancar saat step)"); return; }
  mC = (float)bestC;
  mB = (float)(K * bestC);
  mVF = (float)fmax(0.0, -cc / K);
  for (int r = 0; r < 8; r++) Serial.printf("# step %+.1f V -> kecepatan tunak %.3f m/s\n", stepV[r], vss[r]);
  Serial.printf("# C = %.2f 1/s (konstanta waktu %.0f ms), B = %.3f m/s^2/V, VF = %.2f V\n", mC, 1000 / mC, mB, mVF);
  Serial.printf("# kecepatan tunak = %.4f m/s per volt\n", mB / mC);
}

void stepPendulum() {
  Serial.println("# [5] ayunan bebas batang");
  moveTo(0, 0.003f, 8);
  waitPoleStill(10);
  poleZero = readPole();
  senseReset();
  // pompa ayunan: cart mengikuti posisi acuan yang searah kecepatan batang (resonansi),
  // servo kecepatan + kompensasi gesek -> tetap jalan di rig yang gesekannya besar
  float t = 0;
  tickReset();
  while (t < 15.0f) {
    tick(); sense(); t += DT;
    if (fabsf(phi) > 0.30f) break;
    float xr = (t < 0.3f) ? 0.04f : 0.07f * tanhf(omega / 0.15f);
    float ev = 20.0f * (xr - xPos) - xVel;
    motor(clampf(30.0f * ev + 1.25f * vFric * tanhf(ev / 0.02f), -12.0f, 12.0f));
  }
  motor(0);
  stopCart();
  motorBrake();              // kunci cart -> batang jadi pendulum sederhana
  if (fabsf(phi) < 0.12f) {  // pompa kurang kuat -> minta diayun manual
    Serial.println("# pompa motor kurang kuat. AYUNKAN BATANG PAKAI TANGAN sekitar 30 derajat lalu LEPAS (tunggu 30 s)");
    float tw = 0;
    senseReset(); tickReset();
    while (tw < 30.0f && fabsf(phi) < 0.25f) { tick(); sense(); tw += DT; }
    if (fabsf(phi) < 0.25f) { fail("batang tidak diayun (cek encoder batang)"); return; }
    for (int i = 0; i < 200; i++) tick();   // beri waktu 1 s untuk melepas
    Serial.println("# merekam ayunan...");
  }
  // rekam 10 s, catat puncak (simpangan terjauh kiri & kanan)
  float pkT[40], pkV[40]; int npk = 0;
  float prevW = 0; t = 0; int div = 0;
  senseReset();
  tickReset();
  while (t < 10.0f) {
    tick(); sense(); t += DT;
    if (++div >= 2) { div = 0; Serial.printf("W,%d,%.4f\n", (int)(t * 1000), phi); }
    bool turn = (prevW > 0 && omega <= 0) || (prevW < 0 && omega >= 0);
    if (t > 0.2f && npk < 40 && turn && (npk == 0 || fabsf(phi - pkV[npk - 1]) > 0.03f)) {
      pkT[npk] = t; pkV[npk] = phi; npk++;
    }
    prevW = omega;
  }
  motor(0);
  if (npk < 6) { fail("ayunan batang tidak terdeteksi (cek encoder batang)"); return; }
  // periode: jarak antar puncak = setengah periode
  T0raw = 2.0f * (pkT[npk - 1] - pkT[1]) / (npk - 2);
  // amplitudo = setengah jarak puncak ke puncak (tidak terpengaruh offset nol)
  // redaman: regresi ln(amplitudo) vs waktu
  double sx = 0, sy = 0, sxx = 0, sxy = 0, sa = 0; int n = 0;
  for (int i = 1; i < npk; i++) {
    double A = 0.5 * fabs(pkV[i] - pkV[i - 1]);
    double x = 0.5 * (pkT[i] + pkT[i - 1]), y = log(A);
    sx += x; sy += y; sxx += x * x; sxy += x * y; sa += A; n++;
  }
  double slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);   // = -zeta*w0
  ampMean = (float)(sa / n);
  float a2 = ampMean * ampMean;   // koreksi ayunan besar -> periode ayunan kecil
  tPeriod = T0raw / (1.0f + a2 / 16.0f + 11.0f * a2 * a2 / 3072.0f);
  float w0 = 2 * PI / tPeriod;
  w0sq = w0 * w0;
  zeta = (float)fmax(0.0, -slope / w0);
  dPend = 2 * zeta * w0;
  Serial.printf("# %d puncak, periode %.3f s (terukur %.3f s, simpangan rata %.0f deg)\n", npk, tPeriod, T0raw, ampMean * 57.3f);
  Serial.printf("# w0^2 = %.2f, panjang ekuivalen = %.3f m, zeta = %.4f\n", w0sq, 9.81f / w0sq, zeta);
}

void printResults() {
  Serial.println("# ===== HASIL =====");
  Serial.printf("P,DIR_CART,%d\n", dirCart);
  Serial.printf("P,DIR_POLE,%d\n", dirPole);
  Serial.printf("P,DIR_MOTOR,%d\n", DIR_MOTOR);
  Serial.printf("P,TRAVEL,%.4f\n", TRAVEL);
  Serial.printf("P,SPAN_COUNTS,%ld\n", spanCounts);
  Serial.printf("P,Q_CART,%.6e\n", qCart);
  Serial.printf("P,POLE_CPR,%.0f\n", POLE_CPR);
  Serial.printf("P,VSUPPLY,%.2f\n", VSUPPLY);
  Serial.printf("P,VS_POS,%.3f\n", vsPos);
  Serial.printf("P,VS_NEG,%.3f\n", vsNeg);
  Serial.printf("P,C,%.4f\n", mC);
  Serial.printf("P,B,%.4f\n", mB);
  Serial.printf("P,VF,%.4f\n", mVF);
  for (int i = 0; i < 8; i++) Serial.printf("P,VSS_%d,%.2f,%.4f\n", i, stepV[i], vss[i]);
  Serial.printf("P,T0,%.4f\n", tPeriod);
  Serial.printf("P,W0SQ,%.4f\n", w0sq);
  Serial.printf("P,ZETA,%.5f\n", zeta);
  Serial.printf("P,DPEND,%.5f\n", dPend);
  Serial.println("P,DONE,1");
}

void runAll() {
  failed = false;
  Serial.println("# ===== IDENTIFIKASI MULAI (tekan RESET di ESP32 untuk batal) =====");
  stepDirections(); if (failed) return;
  stepLimits();     if (failed) return;
  stepStatic();     if (failed) return;
  stepMotorModel(); if (failed) return;
  stepPendulum();   if (failed) return;
  moveTo(0, 0.005f, 8);
  motor(0);
  printResults();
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
  Serial.println("# ARDUINO 1: identifikasi parameter. Kirim r untuk mulai, e lihat encoder, p level pin encoder, m tes motor 8V, f tes motor penuh");
}

void loop() {
  if (!Serial.available()) { delay(5); return; }
  char c = Serial.read();
  if (c == 'r') runAll();
  else if (c == 'e') {
    for (int i = 0; i < 50; i++) { Serial.printf("# ENC cart=%ld pole=%ld\n", readCart(), readPole()); delay(100); }
  } else if (c == 'p') {   // level pin mentah: geser cart / putar batang pelan, A dan B harus bergantian 0/1
    for (int i = 0; i < 100; i++) {
      Serial.printf("# CART A=%d B=%d cnt=%ld | POLE A=%d B=%d cnt=%ld\n",
                    digitalRead(PIN_CART_A), digitalRead(PIN_CART_B), readCart(),
                    digitalRead(PIN_PEND_A), digitalRead(PIN_PEND_B), readPole());
      delay(50);
    }
  } else if (c == 'm') {
    long c0 = readCart(); motor(8); delay(250); motor(0); delay(400);
    long c1 = readCart(); motor(-8); delay(250); motor(0); delay(400);
    Serial.printf("# +8V: %+ld count, -8V: %+ld count (harus beda tanda dan tidak 0)\n", c1 - c0, readCart() - c1);
  } else if (c == 'f') {   // tenaga penuh 100% PWM
    long c0 = readCart(); motor(12); delay(300); motor(0); delay(400);
    long c1 = readCart(); motor(-12); delay(300); motor(0); delay(400);
    Serial.printf("# FULL +12V: %+ld count, -12V: %+ld count\n", c1 - c0, readCart() - c1);
  }
}
