// ============================================================================
// UJI PARAMETER NONLINEAR - ESP32 + L298N + 2 encoder quadrature
//
// Firmware terpisah dari kalibrasi: TIDAK ada uji tanda, cari rel, atau skala.
// Hanya merekam DATA MENTAH untuk parameter nonlinear:
//   - deadzone/gesekan statik u_b dan gesekan saat bergerak u_c (ramp naik lalu turun)
//   - peta motor V(u), T(u) dan gesekan coast (step, diakhiri motor dilepas)
//   - redaman ayunan nonlinear (viskos, Coulomb, kuadratik) dari ayunan bebas amplitudo besar
// Jalankan lewat matlab/uji_nonlinear.m (butuh heartbeat dari laptop), bukan Serial Monitor.
//
// ACUAN
//   cx, ct : count mentah relatif terhadap posisi saat perintah NOL (cart di tengah, batang diam).
//            Tanda encoder TIDAK dikoreksi; tanda dicari saat analisis.
//   duty   : -1..1 MENTAH: positif = IN1 LOW, IN2 HIGH. Arah gerak cart untuk duty positif
//            dicari dari uji DZ pertama, lalu dikirim laptop lewat perintah ARAH.
//   batas  : |cx| < LIM (count), dihitung laptop dari setengah lebar daerah aman.
//
// FORMAT SERIAL: setiap baris "isi*HH", HH = XOR semua karakter isi (heksadesimal)
//   D,seq,t_us,fase,cx,ct,duty,ilegal          data (500 Hz)
//   E,alasan,n,lewat,drop,ub,uc,rem            akhir uji (ub/uc hanya untuk DZ, rem=1 jika
//                                              coast dihentikan rem karena mendekati batas)
//   P,cx,ct,ilegalX,ilegalT                    jawaban GET
//   I,level,hz,versi,nama                      jawaban INFO
//   O,... berhasil   R,... ditolak
//
// PERINTAH
//   H                         heartbeat (wajib tiap < 500 ms selama motor menyala)
//   STOP                      motor berhenti (direm)
//   INFO / GET
//   NOL                       cx = ct = 0 di posisi sekarang
//   LIM n                     batas aman |cx| < n count
//   ARAH s                    s = +1/-1: tanda duty mentah yang membuat cx bertambah
//   REC ms R|L                rekam tanpa menggerakkan motor; R = motor direm, L = dilepas
//   DZ s laju                 duty s*(laju*t) naik sampai cart bergeser DZ_COUNT (u_b),
//                             lalu turun dengan laju yang sama sampai cart berhenti (u_c)
//   KE tujuan ms              pindah ke cx = tujuan (duty naik sendiri sampai cart bergerak)
//   STEP duty ms ujung kick   duty mentah selama ms atau sampai cx melewati ujung, lalu motor
//                             DILEPAS (coast) PASCA_STEP_MS. kick ms pertama memakai |duty| 1
//                             untuk melepas gesekan statik (0 = tanpa kick).
// ============================================================================
#include <Arduino.h>

enum Mode { IDLE, REC, DZ, KE, STEP };
enum Fase { PRA = 0, GERAK = 1, PASCA = 2, TURUN = 3 };

// ---------------- Pin (sama dengan firmware kalibrasi) ----------------
constexpr int ENCA1 = 33, ENCA2 = 32;        // encoder sudut batang
constexpr int ENCB1 = 39, ENCB2 = 36;        // encoder cart (tanpa pull-up internal)
constexpr int ENA = 25, IN1 = 26, IN2 = 27;  // L298N

// ---------------- Pengaturan ----------------
constexpr uint32_t BAUD = 921600;
constexpr uint32_t TS_US = 2000;             // sampling 500 Hz
constexpr uint32_t PWM_HZ = 1000;            // HARUS sama dengan firmware kendali (deadzone bergantung PWM)
constexpr uint8_t PWM_BITS = 8;
constexpr int DUTY_LEVEL = 1 << PWM_BITS;
constexpr int VERSI = 1;                     // naikkan bersama VERSI_FIRMWARE di uji_nonlinear.m

constexpr uint32_t HEARTBEAT_MS = 500;
constexpr uint32_t TELAT_US = 20000;
constexpr int NV = 10;                       // jendela kecepatan 10 sampel = 20 ms
constexpr uint32_t TSTOP_MS = 150;           // perkiraan waktu berhenti saat direm (prediksi batas)
constexpr uint32_t PRA_MS = 100;
constexpr uint32_t PASCA_MS = 400;           // rekam sesudah motor berhenti (DZ, KE)
constexpr uint32_t PASCA_STEP_MS = 1500;     // coast sesudah STEP
constexpr int SALAH_ARAH_COUNT = 40;
constexpr int MACET_COUNT = 10;
constexpr uint32_t MACET_MS = 300;           // STEP: cart diam selama ini = macet
// DZ
constexpr int DZ_COUNT = 60;                 // 2,5 mm: cart dianggap mulai bergerak
constexpr int DZ_DIAM_COUNT = 2;             // TURUN: gerak < ini selama DZ_DIAM_MS = berhenti
constexpr uint32_t DZ_DIAM_MS = 200;
// KE
constexpr float KE_D0 = 0.30f;               // duty awal
constexpr float KE_LAJU = 1.0f;              // perubahan duty per detik
constexpr int KE_VMIN = 4;                   // count/20 ms (8 mm/s): di bawah ini duty dinaikkan
constexpr int KE_VMAX = 30;                  // count/20 ms (62 mm/s): di atas ini duty diturunkan

// ---------------- Encoder quadrature 4x ----------------
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile int32_t rawA = 0, rawB = 0;
volatile uint32_t ilegalA = 0, ilegalB = 0;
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

// ---------------- Keadaan ----------------
Mode mode = IDLE;
Fase fase = PRA;
bool refOK = false;
int32_t lim = 0;           // 0 = belum diatur
int arahX = 0;             // tanda duty mentah yang membuat cx bertambah (0 = belum diketahui)
int32_t nolX = 0, nolT = 0;
int32_t cx = 0, ct = 0, x0 = 0, riwayat[NV];
uint32_t ilX = 0, ilT = 0, il0 = 0;

int sDuty = 1;             // DZ/STEP: tanda duty mentah
int dirX = 1;              // KE/STEP: arah gerak cx yang diharapkan
float laju = 0, dutyNow = 0, dutyStep = 0, dKe = 0, ub = 0, uc = 0;
int32_t tujuan = 0, ujung = 0, cxAcuan = 0;
uint32_t durasiMs = 0, kickMs = 0, pascaMs = PASCA_MS, tAcuanUs = 0;
bool remAkhir = false, remBatas = false, lewat = false, motorAktif = false;
uint32_t seq = 0, dropN = 0, tMulaiUs = 0, tFaseUs = 0, nextUs = 0, hbMs = 0;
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
void motorLepas() {  // coast
  pwmTulis(0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  dutyNow = 0;
}
void motorRem() {    // IN1 = IN2, ENA aktif: motor direm
  pwmTulis(0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  pwmTulis(DUTY_LEVEL);
  dutyNow = 0;
}
// Driver mengubah n = LEVEL-1 menjadi 100%, jadi nilai itu dihindari (sama dengan kalibrasi).
void motor(float duty) {  // duty MENTAH: positif = IN1 LOW, IN2 HIGH
  int n = min((int)lroundf(fabsf(duty) * DUTY_LEVEL), DUTY_LEVEL);
  if (n == DUTY_LEVEL - 1) n--;
  if (n == 0) { motorLepas(); return; }
  bool pos = duty > 0;
  digitalWrite(IN1, pos ? LOW : HIGH);
  digitalWrite(IN2, pos ? HIGH : LOW);
  pwmTulis(n);
  dutyNow = copysignf((float)n / DUTY_LEVEL, duty);
}

// ---------------- Pembacaan ----------------
void baca() {
  int32_t a, b;
  portENTER_CRITICAL(&mux);
  a = rawA; b = rawB; ilT = ilegalA; ilX = ilegalB;
  portEXIT_CRITICAL(&mux);
  ct = a - nolT;
  cx = b - nolX;
}

// ---------------- Alur uji ----------------
void selesai() {
  motorLepas();
  char b[120];
  snprintf(b, sizeof(b), "E,%s,%lu,%d,%lu,%.4f,%.4f,%d", alasan, (unsigned long)seq, lewat ? 1 : 0,
           (unsigned long)dropN, ub, uc, remBatas ? 1 : 0);
  kirim(b, true);
  mode = IDLE;
  motorAktif = false;
}

void mulai(Mode m) {
  baca();
  mode = m;
  fase = PRA;
  seq = dropN = 0;
  lewat = remBatas = false;
  ub = uc = 0;
  alasan = "SELESAI";
  x0 = cxAcuan = cx;
  il0 = ilX + ilT;
  for (int i = 0; i < NV; i++) riwayat[i] = cx;
  if (m == REC) { if (remAkhir) motorRem(); else motorLepas(); }
  else motorLepas();
  tMulaiUs = tFaseUs = micros();
  nextUs = tMulaiUs + TS_US;
}

void keFase(Fase f, uint32_t now) { fase = f; tFaseUs = now; }

// Motor berhenti; rekam PASCA. rem = true: direm, false: dilepas (coast).
void akhiriGerak(const char* a, bool rem, uint32_t now) {
  alasan = a;
  if (rem) motorRem(); else motorLepas();
  motorAktif = false;
  keFase(PASCA, now);
}

void henti(const char* a) {
  if (mode == IDLE) { motorLepas(); return; }
  if (mode == REC) { alasan = a; selesai(); return; }
  alasan = a;
  motorRem();
  motorAktif = false;
  if (fase != PASCA) keFase(PASCA, micros());
}

bool bolehMotor(bool perluArah) {
  if (mode != IDLE) { tolak("SEDANG_UJI"); return false; }
  if (!refOK) { tolak("BELUM_NOL"); return false; }
  if (lim <= 0) { tolak("BELUM_LIM"); return false; }
  if (perluArah && arahX == 0) { tolak("ARAH_BELUM_DIKETAHUI"); return false; }
  if (millis() - hbMs > HEARTBEAT_MS) { tolak("TANPA_HEARTBEAT"); return false; }
  baca();
  if (abs(cx) >= lim) { tolak("DI_LUAR_BATAS"); return false; }
  return true;
}

void langkahUji(uint32_t now) {
  int32_t v20 = cx - riwayat[seq % NV];  // count per 20 ms
  riwayat[seq % NV] = cx;
  uint32_t msFase = (now - tFaseUs) / 1000;

  if (mode == REC) {
    if (msFase >= durasiMs) selesai();
    return;
  }
  if (lim > 0 && abs(cx) >= lim) lewat = true;
  // Posisi perkiraan setelah direm.
  int32_t maju = (int32_t)((int64_t)v20 * (int32_t)TSTOP_MS / 20);
  bool dekatBatas = (maju > 0 && cx + maju >= lim) || (maju < 0 && cx + maju <= -lim);

  if (fase == PRA) {
    if (msFase < PRA_MS) return;
    keFase(GERAK, now);
    x0 = cxAcuan = cx;
    tAcuanUs = now;
    motorAktif = true;
    if (mode == KE) dKe = KE_D0;
    return;
  }
  if (fase == PASCA) {
    // Coast sesudah STEP: direm jika akan melewati batas.
    if (mode == STEP && !remBatas && (lewat || dekatBatas)) { motorRem(); remBatas = true; }
    if (msFase >= pascaMs) selesai();
    return;
  }

  // ----- Motor menyala: pengaman tiap 2 ms -----
  if (millis() - hbMs > HEARTBEAT_MS) { henti("HEARTBEAT_PUTUS"); return; }
  if (lewat) { henti("BATAS_TERLEWATI"); return; }
  if (dekatBatas) { akhiriGerak("BATAS_PREDIKSI", true, now); return; }
  int32_t geser = cx - x0;

  if (mode == DZ) {
    if (fase == GERAK) {  // naik
      float d = msFase * 1e-3f * laju;
      if (d > 1.0f) { akhiriGerak("TIDAK_BERGERAK", true, now); return; }
      motor(sDuty * d);
      if (abs(geser) >= DZ_COUNT) {
        ub = fabsf(dutyNow);
        keFase(TURUN, now);
        cxAcuan = cx;
        tAcuanUs = now;
      }
    } else {              // TURUN
      float d = ub - msFase * 1e-3f * laju;
      if (abs(cx - cxAcuan) >= DZ_DIAM_COUNT) { cxAcuan = cx; tAcuanUs = now; }
      if (now - tAcuanUs >= DZ_DIAM_MS * 1000) {
        // Duty saat gerak terakhir terdeteksi = u_c.
        uc = ub - ((tAcuanUs - tFaseUs) * 1e-6f) * laju;
        if (uc < 0) uc = 0;
        akhiriGerak("BERHENTI", false, now);
        return;
      }
      if (d <= 0) { uc = 0; akhiriGerak("DUTY_NOL", false, now); return; }
      motor(sDuty * d);
    }
    return;
  }

  if (dirX * geser <= -SALAH_ARAH_COUNT) { henti("ARAH_SALAH"); return; }

  if (mode == KE) {
    if ((int64_t)dirX * (cx + maju - tujuan) >= 0) { akhiriGerak("SAMPAI", true, now); return; }
    int32_t v = dirX * v20;
    float dt = TS_US * 1e-6f;
    if (v < KE_VMIN) dKe += KE_LAJU * dt;
    else if (v > KE_VMAX) dKe -= KE_LAJU * dt;
    dKe = constrain(dKe, 0.05f, 1.0f);
    motor(arahX * dirX * dKe);
    if (msFase >= durasiMs) akhiriGerak("WAKTU_HABIS", true, now);
    return;
  }

  // STEP
  motor(msFase < kickMs ? (float)sDuty : dutyStep);
  if (msFase < kickMs || abs(cx - cxAcuan) >= MACET_COUNT) { cxAcuan = cx; tAcuanUs = now; }
  if (now - tAcuanUs >= MACET_MS * 1000) { akhiriGerak("MACET", false, now); pascaMs = PASCA_MS; return; }
  if ((int64_t)dirX * (cx - ujung) >= 0) { akhiriGerak("UJUNG", false, now); return; }
  if (msFase >= durasiMs) akhiriGerak("WAKTU_HABIS", false, now);
}

// ---------------- Perintah ----------------
void perintah(char* s) {
  if (!strcmp(s, "H")) { hbMs = millis(); return; }
  if (!strcmp(s, "STOP")) { henti("STOP_PENGGUNA"); ok("STOP"); return; }
  if (mode != IDLE) { tolak("SEDANG_UJI"); return; }
  pascaMs = PASCA_MS;

  long a = 0, b2 = 0;
  char c = 0;
  float f = 0;
  if (!strcmp(s, "INFO")) {
    char b[64];
    snprintf(b, sizeof(b), "I,%d,%lu,%d,NONLINEAR", DUTY_LEVEL, (unsigned long)PWM_HZ, VERSI);
    kirim(b, true);
  } else if (!strcmp(s, "GET")) {
    baca();
    char b[96];
    snprintf(b, sizeof(b), "P,%ld,%ld,%lu,%lu", (long)cx, (long)ct, (unsigned long)ilX,
             (unsigned long)ilT);
    kirim(b, true);
  } else if (!strcmp(s, "NOL")) {
    portENTER_CRITICAL(&mux); nolX = rawB; nolT = rawA; portEXIT_CRITICAL(&mux);
    refOK = true;
    ok("NOL");
  } else if (sscanf(s, "LIM %ld", &a) == 1) {
    if (a < 200 || a > 20000) { tolak("LIM_200_SAMPAI_20000"); return; }
    lim = a; ok("LIM");
  } else if (sscanf(s, "ARAH %ld", &a) == 1 && (a == 1 || a == -1)) {
    arahX = a; ok("ARAH");
  } else if (sscanf(s, "REC %ld %c", &a, &c) == 2 && a >= 100 && a <= 120000 &&
             (c == 'R' || c == 'L')) {
    durasiMs = a; remAkhir = (c == 'R');
    ok("REC"); mulai(REC);
  } else if (sscanf(s, "DZ %ld %f", &a, &f) == 2 && (a == 1 || a == -1)) {
    if (!(f >= 0.02f && f <= 0.5f)) { tolak("LAJU_0.02_SAMPAI_0.5"); return; }
    if (!bolehMotor(false)) return;
    sDuty = a; laju = f;
    ok("DZ"); mulai(DZ);
  } else if (sscanf(s, "KE %ld %ld", &a, &b2) == 2) {
    if (b2 < 300 || b2 > 20000) { tolak("KE_MS"); return; }
    if (!bolehMotor(true)) return;
    if (abs(a) >= lim) { tolak("TUJUAN_DI_LUAR_BATAS"); return; }
    tujuan = a; durasiMs = b2;
    dirX = tujuan >= cx ? 1 : -1;
    ok("KE"); mulai(KE);
  } else if (!strncmp(s, "STEP ", 5)) {
    long ms = 0, uj = 0, kick = 0;
    if (sscanf(s + 5, "%f %ld %ld %ld", &f, &ms, &uj, &kick) != 4 ||
        !(fabsf(f) >= 0.04f && fabsf(f) <= 1.0f) || ms < 50 || ms > 3000 || kick < 0 || kick > 200) {
      tolak("STEP");
      return;
    }
    if (!bolehMotor(true)) return;
    if (abs(uj) >= lim) { tolak("UJUNG_DI_LUAR_BATAS"); return; }
    dutyStep = f; sDuty = f > 0 ? 1 : -1; dirX = sDuty * arahX;
    if ((int64_t)dirX * (uj - cx) <= 0) { tolak("UJUNG_DI_BELAKANG_CART"); return; }
    durasiMs = ms; ujung = uj; kickMs = kick;
    ok("STEP"); mulai(STEP);
    pascaMs = PASCA_STEP_MS;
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

  if (telat > (int32_t)TELAT_US && motorAktif) henti("LOOP_TERLAMBAT");
  baca();

  char b[120];
  snprintf(b, sizeof(b), "D,%lu,%lu,%d,%ld,%ld,%.4f,%lu", (unsigned long)seq,
           (unsigned long)(now - tMulaiUs), (int)fase, (long)cx, (long)ct, dutyNow,
           (unsigned long)(ilX + ilT - il0));
  if (!kirim(b, false)) dropN++;

  seq++;
  langkahUji(now);
}
