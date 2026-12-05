// ============================================================================
// KALIBRASI PENDULUM - ESP32 + L298N + 2 encoder quadrature
//
// Program ini hanya menjalankan uji dan mengirim DATA MENTAH (count, duty, waktu).
// Semua perhitungan parameter dilakukan di MATLAB. Jalankan lewat matlab/lab_kalibrasi.m,
// bukan Serial Monitor: uji motor butuh detak (heartbeat) dari laptop.
//
// KONVENSI
//   x     : 0 di ujung A, positif ke arah ujung B (ujung A dipilih & ditandai tim)
//   theta : 0 menggantung, positif jika ujung bawah batang didorong ke arah +x
//   duty  : -1..1, positif HARUS membuat x bertambah (dibuktikan dengan uji DIR).
//           Duty di log = duty timer sebenarnya (setelah pembulatan).
//           Nilai hitungan timer hanya dipakai di fungsi motor().
//
// FORMAT SERIAL: setiap baris "isi*HH", HH = XOR semua karakter isi (heksadesimal)
//   D,seq,t_us,fase,cx,ct,duty,ilegal     data uji
//   E,alasan,n,lewat_batas,drop           akhir uji
//   P,cx,ct,ilegalX,ilegalT               jawaban GET
//   I,level,hz                            jawaban INFO (resolusi dan frekuensi PWM)
//   S,boot,ref,lim,dir,min,max,cap,tstop,sx,st,sm   jawaban STAT
//   O,... berhasil   R,... ditolak
// ============================================================================
#include <Arduino.h>

// Harus di atas fungsi pertama: Arduino IDE menyisipkan prototipe fungsi di sana.
enum Mode { IDLE, REC, DIRT, DZ, STEP };
enum Fase { PRA = 0, GERAK = 1, PASCA = 2 };

// ---------------- Pin (sama dengan program lama) ----------------
constexpr int ENCA1 = 33, ENCA2 = 32;        // encoder sudut batang
constexpr int ENCB1 = 39, ENCB2 = 36;        // encoder cart (tanpa pull-up internal)
constexpr int ENA = 25, IN1 = 26, IN2 = 27;  // L298N

// ---------------- Pengaturan uji ----------------
constexpr uint32_t BAUD = 921600;
constexpr uint32_t TS_US = 2000;             // sampling 500 Hz
// Samakan dengan firmware kendali nanti: deadzone bisa berubah jika PWM_HZ berubah.
constexpr uint32_t PWM_HZ = 1000;
constexpr uint8_t PWM_BITS = 8;
constexpr int DUTY_LEVEL = 1 << PWM_BITS;    // jumlah tingkat duty

constexpr uint32_t HEARTBEAT_MS = 300;       // laptop diam selama ini -> motor berhenti
constexpr uint32_t TELAT_US = 20000;         // loop terlambat selama ini -> motor berhenti
constexpr int DIR_COUNT = 40;                // gerak minimum untuk memastikan arah
constexpr int DZ_COUNT = 60;                 // gerak saat uji deadzone selesai
constexpr int SALAH_ARAH_COUNT = 20;
constexpr int MACET_COUNT = 10;
constexpr uint32_t MACET_MS = 150;           // motor menyala tapi count diam -> berhenti
constexpr float DIR_RAMP = 0.20f;            // kenaikan duty per detik
constexpr float DZ_RAMP = 0.13f;             // kenaikan duty per detik
constexpr uint32_t PRA_MS = 100;             // rekam sebelum motor menyala
constexpr uint32_t PASCA_MS = 800;           // rekam sesudah motor dihentikan
constexpr int NV = 10;                       // jendela kecepatan: 10 sampel = 20 ms

// ---------------- Encoder quadrature 4x ----------------
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t rawA = 0, rawB = 0;
volatile uint32_t ilegalA = 0, ilegalB = 0;  // dua kanal berubah bersamaan = ada hitungan hilang
volatile uint8_t prevA = 0, prevB = 0;
const int8_t QEM[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};

void ARDUINO_ISR_ATTR isrA() {
  portENTER_CRITICAL_ISR(&mux);
  uint8_t s = (digitalRead(ENCA1) << 1) | digitalRead(ENCA2);
  if ((s ^ prevA) == 3) ilegalA = ilegalA + 1;
  rawA = rawA + QEM[(prevA << 2) | s];
  prevA = s;
  portEXIT_CRITICAL_ISR(&mux);
}

void ARDUINO_ISR_ATTR isrB() {
  portENTER_CRITICAL_ISR(&mux);
  uint8_t s = (digitalRead(ENCB1) << 1) | digitalRead(ENCB2);
  if ((s ^ prevB) == 3) ilegalB = ilegalB + 1;
  rawB = rawB + QEM[(prevB << 2) | s];
  prevB = s;
  portEXIT_CRITICAL_ISR(&mux);
}

// ---------------- Keadaan program ----------------
Mode mode = IDLE;
Fase fase = PRA;
int signX = 1, signT = 1, signM = 1;
int32_t nolX = 0, nolT = 0;
bool refOK = false, limOK = false, dirPlus = false, dirMinus = false;
int32_t limMin = 0, limMax = 0;
float dutyCap = 0.47f;     // dinaikkan secara sadar dari laptop (perintah CAP)
uint32_t tStopMs = 150;    // perkiraan awal yang hati-hati, diganti hasil ukur (TSTOP)
uint32_t bootId = 0;

int32_t cx = 0, ct = 0, x0 = 0, riwayat[NV];
uint32_t ilX = 0, ilT = 0, il0 = 0;
int arah = 0;
float target = 0, dutyNow = 0, batasUji = 0;
bool stopBrake = true, lewat = false;
uint32_t durasiMs = 0, seq = 0, dropN = 0;
int32_t cxAcuan = 0;       // posisi acuan untuk mendeteksi cart/encoder macet
uint32_t tAcuanUs = 0;
uint32_t tMulaiUs = 0, tFaseUs = 0, nextUs = 0, hbMs = 0;
const char* alasan = "";
char baris[64];
uint8_t nBaris = 0;
bool barisPanjang = false;

// ---------------- Serial ----------------
bool kirim(const char* isi, bool wajib) {
  uint8_t c = 0;
  for (const char* p = isi; *p; ++p) c ^= (uint8_t)*p;
  char buf[160];
  int n = snprintf(buf, sizeof(buf), "%s*%02X\n", isi, c);
  if (n <= 0 || n >= (int)sizeof(buf)) return false;
  // Data uji tidak boleh menahan loop. Jika buffer penuh, sampel dihitung hilang.
  if (!wajib && Serial.availableForWrite() < n) return false;
  Serial.write((const uint8_t*)buf, n);
  return true;
}
void ok(const char* s) { char b[96]; snprintf(b, sizeof(b), "O,%s", s); kirim(b, true); }
void tolak(const char* s) { char b[96]; snprintf(b, sizeof(b), "R,%s", s); kirim(b, true); }

// ---------------- Motor ----------------
void pwmMulai() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(ENA, PWM_HZ, PWM_BITS);
#else
  ledcSetup(0, PWM_HZ, PWM_BITS);
  ledcAttachPin(ENA, 0);
#endif
}
void pwmTulis(uint32_t d) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(ENA, d);
#else
  ledcWrite(0, d);
#endif
}
void motorLepas() {  // ENA = 0: motor dilepas (coast)
  pwmTulis(0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  dutyNow = 0;
}
void motorRem() {    // IN1 = IN2 dan ENA aktif: motor direm
  pwmTulis(0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  pwmTulis(DUTY_LEVEL);
  dutyNow = 0;
}
// Duty fisik ESP32 = n / DUTY_LEVEL. Driver mengubah n = LEVEL-1 menjadi 100%, jadi nilai itu
// dihindari. Hasilnya tidak pernah melebihi cap.
int tingkatDuty(float duty, float cap) {
  int n = min((int)lroundf(fabsf(duty) * DUTY_LEVEL), (int)floorf(cap * DUTY_LEVEL + 1e-3f));
  return n == DUTY_LEVEL - 1 ? n - 1 : n;
}
void motor(float duty) {  // arah logis: positif = +x
  int n = tingkatDuty(duty, dutyCap);
  if (n == 0) { motorLepas(); return; }
  bool maju = (duty * signM) > 0;
  digitalWrite(IN1, maju ? LOW : HIGH);
  digitalWrite(IN2, maju ? HIGH : LOW);
  pwmTulis(n);
  dutyNow = copysignf((float)n / DUTY_LEVEL, duty);
}

// ---------------- Pembacaan ----------------
void baca() {
  int32_t a, b;
  portENTER_CRITICAL(&mux);
  a = rawA; b = rawB; ilT = ilegalA; ilX = ilegalB;
  portEXIT_CRITICAL(&mux);
  ct = signT * (a - nolT);
  cx = signX * (b - nolX);
}

// ---------------- Alur uji ----------------
void selesai() {
  motorLepas();
  char b[96];
  snprintf(b, sizeof(b), "E,%s,%lu,%d,%lu", alasan, (unsigned long)seq, lewat ? 1 : 0,
           (unsigned long)dropN);
  kirim(b, true);
  mode = IDLE;
}

void mulai(Mode m) {
  baca();
  mode = m;
  fase = PRA;
  seq = dropN = 0;
  lewat = false;
  alasan = "SELESAI";
  x0 = cx;
  il0 = ilX + ilT;
  for (int i = 0; i < NV; i++) riwayat[i] = cx;
  motorLepas();
  tMulaiUs = tFaseUs = micros();
  nextUs = tMulaiUs + TS_US;
}

void akhiriGerak(const char* a, bool rem) {
  alasan = a;
  if (rem) motorRem(); else motorLepas();
  fase = PASCA;
  tFaseUs = micros();
}

void henti(const char* a) {  // berhenti karena pengaman atau perintah STOP
  if (mode == IDLE) { motorLepas(); return; }
  if (mode == REC) { alasan = a; selesai(); return; }
  if (fase == PASCA) { alasan = a; return; }  // motor sudah berhenti
  akhiriGerak(a, true);
}

bool bolehMotor(bool perluArah) {
  if (mode != IDLE) { tolak("SEDANG_UJI"); return false; }
  if (!refOK) { tolak("BELUM_REFX"); return false; }
  if (!limOK) { tolak("BELUM_LIM"); return false; }
  if (perluArah && !(dirPlus && dirMinus)) { tolak("ARAH_BELUM_TERBUKTI"); return false; }
  if (millis() - hbMs > HEARTBEAT_MS) { tolak("TANPA_HEARTBEAT"); return false; }
  baca();
  if (cx <= limMin || cx >= limMax) { tolak("DI_LUAR_BATAS"); return false; }
  return true;
}

void langkahUji(uint32_t now) {
  int32_t v20 = cx - riwayat[seq % NV];  // perpindahan selama NV sampel terakhir
  riwayat[seq % NV] = cx;
  uint32_t msFase = (now - tFaseUs) / 1000;

  if (mode == REC) {
    if (msFase >= durasiMs) selesai();
    return;
  }
  if (cx < limMin || cx > limMax) lewat = true;

  if (fase == PRA) {
    if (msFase < PRA_MS) return;
    fase = GERAK;
    tFaseUs = now;
    x0 = cxAcuan = cx;
    tAcuanUs = now;
    if (mode == STEP) motor(target);
    return;
  }
  if (fase == PASCA) {
    if (msFase >= PASCA_MS) selesai();
    return;
  }

  // ----- Fase GERAK: pengaman diperiksa tiap 2 ms -----
  int32_t geser = cx - x0;
  if (millis() - hbMs > HEARTBEAT_MS) { henti("HEARTBEAT_PUTUS"); return; }
  if (lewat) { henti("BATAS_TERLEWATI"); return; }
  // Prediksi posisi setelah jarak berhenti, untuk KEDUA sisi rel.
  int32_t maju = (int32_t)((int64_t)v20 * (int32_t)tStopMs * 1000 / (int32_t)(NV * TS_US));
  if ((maju > 0 && cx + maju >= limMax) || (maju < 0 && cx + maju <= limMin)) {
    akhiriGerak("BATAS_PREDIKSI", true);
    return;
  }

  if (mode == DIRT) {
    if (abs(geser) >= DIR_COUNT) {
      bool benar = (geser > 0) == (arah > 0);
      if (arah > 0) dirPlus = benar; else dirMinus = benar;
      akhiriGerak(benar ? "ARAH_BENAR" : "ARAH_SALAH", true);
      return;
    }
  } else if (geser * arah <= -SALAH_ARAH_COUNT) {
    dirPlus = dirMinus = false;
    henti("ARAH_SALAH");
    return;
  }

  if (mode == DIRT || mode == DZ) {
    if (mode == DZ && geser * arah >= DZ_COUNT) { akhiriGerak("BERGERAK", true); return; }
    float duty = msFase * 1e-3f * (mode == DZ ? DZ_RAMP : DIR_RAMP);
    if (duty > batasUji) { akhiriGerak("TIDAK_BERGERAK", true); return; }
    motor(arah * duty);
  } else {
    if (abs(cx - cxAcuan) >= MACET_COUNT) { cxAcuan = cx; tAcuanUs = now; }
    if (now - tAcuanUs >= MACET_MS * 1000) { henti("MACET"); return; }
    if (msFase >= durasiMs) akhiriGerak("WAKTU_HABIS", stopBrake);
  }
}

// ---------------- Perintah dari laptop ----------------
void perintah(char* s) {
  if (!strcmp(s, "H")) { hbMs = millis(); return; }
  if (!strcmp(s, "STOP")) { henti("STOP_PENGGUNA"); ok("STOP"); return; }
  if (!strcmp(s, "STAT")) {
    char b[140];
    snprintf(b, sizeof(b), "S,%08lX,%d,%d,%d,%ld,%ld,%.4f,%lu,%d,%d,%d", (unsigned long)bootId,
             refOK, limOK, dirPlus && dirMinus, (long)limMin, (long)limMax, dutyCap,
             (unsigned long)tStopMs, signX, signT, signM);
    kirim(b, true);
    return;
  }
  if (mode != IDLE) { tolak("SEDANG_UJI"); return; }

  if (!strcmp(s, "GET")) {
    baca();
    char b[96];
    snprintf(b, sizeof(b), "P,%ld,%ld,%lu,%lu", (long)cx, (long)ct, (unsigned long)ilX,
             (unsigned long)ilT);
    kirim(b, true);
    return;
  }

  if (!strcmp(s, "INFO")) {
    char b[48];
    snprintf(b, sizeof(b), "I,%d,%lu", DUTY_LEVEL, (unsigned long)PWM_HZ);
    kirim(b, true);
    return;
  }

  long a = 0, b2 = 0;
  char c = 0;
  if (sscanf(s, "SIGN %c %ld", &c, &a) == 2 && (a == 1 || a == -1)) {
    if (c == 'X') { signX = a; refOK = limOK = dirPlus = dirMinus = false; }
    else if (c == 'T') signT = a;
    else if (c == 'M') { signM = a; dirPlus = dirMinus = false; }
    else { tolak("SIGN"); return; }
    ok("SIGN");
  } else if (!strcmp(s, "REFX")) {
    portENTER_CRITICAL(&mux); nolX = rawB; portEXIT_CRITICAL(&mux);
    refOK = true;
    limOK = false;
    ok("REFX");
  } else if (!strcmp(s, "ZEROT")) {
    portENTER_CRITICAL(&mux); nolT = rawA; portEXIT_CRITICAL(&mux);
    ok("ZEROT");
  } else if (sscanf(s, "LIM %ld %ld", &a, &b2) == 2) {
    if (!refOK) { tolak("BELUM_REFX"); return; }
    if (a < 0 || b2 - a < 4 * DIR_COUNT) { tolak("LIM"); return; }
    limMin = a; limMax = b2; limOK = true;
    ok("LIM");
  } else if (!strncmp(s, "CAP ", 4)) {
    char* akhir;
    float cap = strtof(s + 4, &akhir);
    if (akhir == s + 4 || *akhir || !(cap >= 0.04f && cap <= 1.0f)) { tolak("CAP_0.04_SAMPAI_1"); return; }
    dutyCap = cap; ok("CAP");
  } else if (sscanf(s, "TSTOP %ld", &a) == 1 && a >= 30 && a <= 500) {
    tStopMs = a; ok("TSTOP");
  } else if (sscanf(s, "REC %ld", &a) == 1 && a >= 100 && a <= 120000) {
    durasiMs = a; ok("REC"); mulai(REC);
  } else if (sscanf(s, "DIR %ld", &a) == 1 && (a == 1 || a == -1)) {
    if (!bolehMotor(false)) return;
    int32_t tepi = (limMax - limMin) / 4;  // uji arah hanya di bagian tengah rel
    if (cx < limMin + tepi || cx > limMax - tepi) { tolak("HARUS_DI_TENGAH"); return; }
    arah = a; batasUji = dutyCap; ok("DIR"); mulai(DIRT);
  } else if (sscanf(s, "DZ %ld", &a) == 1 && (a == 1 || a == -1)) {
    if (!bolehMotor(true)) return;
    arah = a; batasUji = dutyCap; ok("DZ"); mulai(DZ);
  } else if (!strncmp(s, "STEP ", 5)) {  // STEP <duty -1..1> <ms> <R=direm | L=dilepas>
    char* sisa;
    char st = 0, lebih = 0;
    float duty = strtof(s + 5, &sisa);
    if (sisa == s + 5 || sscanf(sisa, " %ld %c%c", &a, &st, &lebih) != 2 ||
        !(fabsf(duty) >= 0.04f && fabsf(duty) <= 1.0f) || a < 50 || a > 1500 ||
        (st != 'R' && st != 'L')) {
      tolak("STEP");
      return;
    }
    if (fabsf(duty) > dutyCap + 1e-4f) { tolak("MELEBIHI_CAP"); return; }
    if (!bolehMotor(true)) return;
    target = duty; arah = duty > 0 ? 1 : -1; durasiMs = a; stopBrake = (st == 'R');
    ok("STEP"); mulai(STEP);
  } else {
    tolak("PERINTAH_SALAH");
  }
}

void bacaSerial() {
  for (int i = 0; i < 64 && Serial.available() > 0; i++) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      baris[nBaris] = 0;
      if (barisPanjang) tolak("PERINTAH_PANJANG");
      else if (nBaris) perintah(baris);
      nBaris = 0;
      barisPanjang = false;
    } else if (nBaris < sizeof(baris) - 1) {
      baris[nBaris++] = c;
    } else {
      barisPanjang = true;
    }
  }
}

// ---------------- Program utama ----------------
void setup() {
  // Motor dimatikan lebih dulu sebelum hal lain.
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  pinMode(ENA, OUTPUT);
  digitalWrite(ENA, LOW);
  pwmMulai();
  motorLepas();

  pinMode(ENCA1, INPUT);
  pinMode(ENCA2, INPUT);
  pinMode(ENCB1, INPUT);
  pinMode(ENCB2, INPUT);

  Serial.setTxBufferSize(8192);
  Serial.begin(BAUD);

  prevA = (digitalRead(ENCA1) << 1) | digitalRead(ENCA2);
  prevB = (digitalRead(ENCB1) << 1) | digitalRead(ENCB2);
  attachInterrupt(digitalPinToInterrupt(ENCA1), isrA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCA2), isrA, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCB1), isrB, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCB2), isrB, CHANGE);

  bootId = esp_random();  // berubah tiap reset, supaya laptop tahu titik nol hilang
  nextUs = micros() + TS_US;
  ok("SIAP");
}

void loop() {
  bacaSerial();
  uint32_t now = micros();
  int32_t telat = (int32_t)(now - nextUs);
  if (telat < 0) return;
  nextUs += TS_US;
  if (telat > (int32_t)TS_US) nextUs = now + TS_US;
  if (mode == IDLE) return;

  if (telat > (int32_t)TELAT_US && mode != REC) henti("LOOP_TERLAMBAT");
  baca();

  char b[120];
  snprintf(b, sizeof(b), "D,%lu,%lu,%d,%ld,%ld,%.4f,%lu", (unsigned long)seq,
           (unsigned long)(now - tMulaiUs), (int)fase, (long)cx, (long)ct, dutyNow,
           (unsigned long)(ilX + ilT - il0));
  if (!kirim(b, false)) dropN++;

  seq++;
  langkahUji(now);
}
