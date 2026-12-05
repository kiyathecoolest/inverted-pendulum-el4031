// ============================================================================
// KENDALI PENDULUM - open-loop, balancing (C1/C2), swing-up + balancing
//
// Jalankan lewat matlab/lab_kendali.m. Motor TERKUNCI sampai:
//   1. parameter.h diisi oleh ekspor_parameter.m,
//   2. REFX, ZEROT, cek tanda theta (CEKT), dan uji arah motor (DIR) lulus.
//      Keempatnya wajib diulang setiap ESP32 reset.
//
// Pengaman diperiksa tiap 2 ms, kendali dihitung tiap 10 ms.
//
// Setiap baris serial: "isi*HH" (HH = XOR isi).
//   D,seq,t_us,mode,ctrl,cx,ct,x,theta,vf,wf,xh0,xh1,xh2,xh3,energi,um,um_eff,duty,dt_us,ilegal,tanda
//   E,alasan,n,lewat_batas,drop    P,cx,ct,ilegalX,ilegalT    O,.. / R,..
//   S,boot,ref,lim,dir,min,max,cap,tstop,sx,st,sm,nol_t,cek_t,terisi,bal1,bal2,swing,amp,id,rel_m
//
// AUTO c d: motor mati sampai keadaan batang jelas, lalu memilih sendiri:
//   batang menggantung diam 0,3 s         -> swing-up, tangkap, balancing
//   batang diangkat ke dekat tegak (<30 deg) -> tunggu dilepas, balancing
//     (jika lalu diturunkan lagi, swing-up tidak dimulai sendiri: angkat lagi atau STOP)
//   jatuh saat balancing                  -> swing-up lagi (maks 3x, jika swing-up diizinkan)
// REL m: persempit setengah rel aman dari tengah (m), tidak bisa lebih lebar dari hasil ukur.
// HOME: cart pelan ke tengah (boleh mulai dari luar batas), motor mati, lalu tunggu batang
//   diam menggantung di theta = 0. Berakhir dengan E,HOME_SELESAI.
// ============================================================================
#include <Arduino.h>

// Harus di atas fungsi pertama: Arduino IDE menyisipkan prototipe fungsi di sana.
enum Mode { IDLE = 0, OPEN = 1, KERING = 2, ANGKAT = 3, SWING = 4, BALANCE = 5, DIRT = 6, PASCA = 7, LEPAS = 8,
            TUNGGU = 9, HOMING = 10 };

#include "inti.h"

// ---------------- Pin dan PWM: sama dengan firmware kalibrasi ----------------
constexpr int ENCA1 = 33, ENCA2 = 32;        // encoder sudut batang
constexpr int ENCB1 = 39, ENCB2 = 36;        // encoder cart (tanpa pull-up internal)
constexpr int ENA = 25, IN1 = 26, IN2 = 27;  // L298N
constexpr uint32_t PWM_HZ = 1000;            // harus sama dengan kalibrasi
constexpr uint8_t PWM_BITS = 8;
constexpr int DUTY_LEVEL = 1 << PWM_BITS;
// Deadzone (duty) diukur pada frekuensi dan resolusi ini. Jika berbeda, kalibrasi ulang.
static_assert(par::PWM_HZ == PWM_HZ, "Frekuensi PWM berbeda dari kalibrasi");
static_assert(par::DUTY_LEVEL == DUTY_LEVEL, "Resolusi PWM berbeda dari kalibrasi");

constexpr uint32_t BAUD = 921600;
constexpr uint32_t CEPAT_US = 2000;          // periode pengaman
constexpr int BAGI = 5;                      // kendali tiap 5 x 2 ms = 10 ms

// ---------------- Batas pengaman (pilihan desain, bukan hasil ukur) ----------------
constexpr uint32_t HEARTBEAT_MS = 300;
constexpr uint32_t TELAT_US = 5000;          // setengah periode kendali
constexpr int NV = 10;                       // jendela kecepatan 20 ms
constexpr uint32_t MACET_MS = 150;
constexpr int MACET_COUNT = 10;
constexpr int ILEGAL_MAKS = 5;               // batas transisi encoder ilegal per uji
constexpr float JATUH_RAD = 25.0f * DEG_TO_RAD;
constexpr float ENERGI_MAKS = 1.0f;
constexpr int GAGAL_TANGKAP_MAKS = 3;
constexpr float ANGKAT_RAD = 3.0f * DEG_TO_RAD;   // syarat mulai dari angkat manual
constexpr float ANGKAT_W = 0.3f;                  // rad/s
constexpr uint32_t ANGKAT_MS = 300;
// Motor baru aktif setelah batang DILEPAS. Jika batang masih dipegang pada sudut tetap,
// gain posisi yang negatif membuat cart terus menjauh dari tengah.
constexpr float LEPAS_RAD = 0.8f * DEG_TO_RAD;    // perubahan sudut setelah dilepas
constexpr float LEPAS_W = 0.08f;                  // rad/s, menjauhi posisi tegak
constexpr float LEPAS_MAKS = 6.0f * DEG_TO_RAD;   // lebih dari ini: angkat ulang
// Mode AUTO: di bawah TEGAK_RAD dianggap sedang diangkat ke tegak, di atas TURUN_RAD
// dianggap diturunkan lagi (histeresis supaya tidak bolak-balik).
constexpr float TEGAK_RAD = 30.0f * DEG_TO_RAD;
constexpr float TURUN_RAD = 45.0f * DEG_TO_RAD;
constexpr float REL_MIN = 0.010f;                 // m, setengah rel paling sempit lewat REL
// HOME (pilihan desain, bukan hasil ukur): pelan supaya batang tidak banyak berayun.
constexpr float V_HOME = 0.04f;                   // m/s, kecepatan maksimum
constexpr float HOME_KP = 2.0f;                   // 1/s, kecepatan = -HOME_KP * x
constexpr float HOME_TOL = 0.003f;                // m, dianggap sudah di tengah
constexpr uint32_t HOME_GERAK_MS = 20000, HOME_DIAM_MS = 30000;
constexpr uint32_t REM_MS = 300, PASCA_MS = 800;
constexpr int DIR_COUNT = 40;
constexpr float DIR_RAMP = 0.20f;                 // kenaikan duty per detik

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

// ---------------- Keadaan program ----------------
inti::Kendali kd;
float phiTahan = 0;             // sudut saat batang masih dipegang
Mode mode = IDLE;
int ctrl = 1;
bool refOK = false, nolT = false, cekT = false, dirPlus = false, dirMinus = false;
bool swingAktif = false;        // jatuh saat balancing -> swing-up lagi
bool autoAktif = false;         // uji ini dimulai dengan AUTO
bool pernahDiangkat = false;    // AUTO: setelah batang pernah diangkat, swing-up tidak dimulai sendiri
bool homeDiam = false, homeBeres = false;  // HOME: sudah di tengah / batang sudah diam
// Batas rel yang dipakai (count). Awalnya hasil ukur, bisa dipersempit lewat REL.
long limMin = par::LIM_MIN, limMax = par::LIM_MAX;
int32_t nolX = 0, nolTheta = 0;
float dutyCap = 0.47f;          // batas awal, dinaikkan bertahap (maks DUTY_TERUJI)
int ampPersen = 50;             // skala gerak swing-up, dinaikkan bertahap
uint32_t bootId = 0;

int32_t cx = 0, ct = 0, riwayat[NV], v20 = 0, x0 = 0;
uint32_t ilX = 0, ilT = 0, il0 = 0;
int arahDir = 0, gagal = 0, sub = 0;
float dutyNow = 0;
bool lewat = false;
uint32_t idx = 0, seq = 0, dropN = 0, nTanda = 0;
uint32_t durasiMs = 0, tMulaiMs = 0, tPascaMs = 0, tAngkatMs = 0, nextUs = 0, hbMs = 0;
uint32_t tMulaiUs = 0, tKendaliUs = 0;
int arahDuty = 0;               // arah duty sekarang, untuk deteksi macet/salah arah
int32_t cxAcuan = 0;
uint32_t tArahMs = 0, tAcuanMs = 0;
const char* alasan = "";
char baris[64];
uint8_t nBaris = 0;
bool barisPanjang = false;

// ---------------- Serial ----------------
bool kirim(const char* isi, bool wajib) {
  uint8_t c = 0;
  for (const char* p = isi; *p; ++p) c ^= (uint8_t)*p;
  char buf[320];
  int n = snprintf(buf, sizeof(buf), "%s*%02X\n", isi, c);
  if (n <= 0 || n >= (int)sizeof(buf)) return false;
  if (!wajib && Serial.availableForWrite() < n) return false;  // log tidak boleh menahan kendali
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
void motorLepas() {
  pwmTulis(0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  dutyNow = 0;
}
void motorRem() {
  pwmTulis(0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  pwmTulis(DUTY_LEVEL);
  dutyNow = 0;
}
void motor(float duty) {  // positif = +x; hanya di sini duty diubah menjadi nilai timer
  int n = inti::tingkatDuty(duty, dutyCap);
  if (n == 0) { motorLepas(); return; }
  bool maju = (duty * par::SIGN_M) > 0;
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
  ct = par::SIGN_T * (a - nolTheta);
  cx = par::SIGN_X * (b - nolX);
}
float posisiX() { return cx * par::M_PER_COUNT - par::X_REF; }
float sudut() { return ct * par::RAD_PER_COUNT; }

// ---------------- Mulai dan berhenti ----------------
void mulai(Mode m) {
  baca();
  mode = m;
  seq = dropN = idx = nTanda = 0;
  sub = gagal = 0;
  lewat = false;
  swingAktif = (m == SWING);
  autoAktif = pernahDiangkat = homeDiam = homeBeres = false;
  alasan = "SELESAI";
  x0 = cxAcuan = cx;
  il0 = ilX + ilT;
  v20 = 0;
  arahDuty = 0;
  for (int i = 0; i < NV; i++) riwayat[i] = cx;
  kd.mulai(posisiX(), sudut());
  motorLepas();
  tMulaiMs = tArahMs = tAcuanMs = tAngkatMs = millis();
  tMulaiUs = tKendaliUs = micros();
  nextUs = tMulaiUs + CEPAT_US;
}

void selesai() {
  motorLepas();
  char b[96];
  snprintf(b, sizeof(b), "E,%s,%lu,%d,%lu", alasan, (unsigned long)seq, lewat ? 1 : 0,
           (unsigned long)dropN);
  kirim(b, true);
  mode = IDLE;
}

void henti(const char* a) {
  if (mode == IDLE) { motorLepas(); return; }
  if (mode == PASCA) return;
  alasan = a;
  if (mode == OPEN || mode == KERING) { selesai(); return; }
  motorRem();
  mode = PASCA;
  tPascaMs = millis();
}

bool siapUmum() {
  if (!PARAMETER_TERISI) { tolak("PARAMETER_KOSONG"); return false; }
  if (!refOK) { tolak("BELUM_REFX"); return false; }
  if (!nolT) { tolak("BELUM_ZEROT"); return false; }
  if (!cekT) { tolak("BELUM_CEK_THETA"); return false; }
  baca();
  return true;
}

bool siapMotor(bool perluArah) {
  if (!siapUmum()) return false;
  if (perluArah && !(dirPlus && dirMinus)) { tolak("ARAH_BELUM_TERBUKTI"); return false; }
  if (millis() - hbMs > HEARTBEAT_MS) { tolak("TANPA_HEARTBEAT"); return false; }
  if (cx <= limMin || cx >= limMax) { tolak("DI_LUAR_BATAS"); return false; }
  return true;
}

// ---------------- Pengaman, tiap 2 ms ----------------
void pengaman() {
  uint32_t ms = millis();
  if (mode == OPEN || mode == KERING) {
    if (ms - tMulaiMs >= durasiMs) selesai();
    return;
  }
  if (mode != HOMING && (cx < limMin || cx > limMax)) lewat = true;  // HOME boleh mulai dari luar
  if (mode == PASCA) {
    if (ms - tPascaMs >= REM_MS) motorLepas();
    if (ms - tPascaMs >= PASCA_MS) selesai();
    return;
  }
  // Mode TUNGGU, ANGKAT, LEPAS, SWING, BALANCE, HOMING, dan DIRT
  if (ms - hbMs > HEARTBEAT_MS) { henti("HEARTBEAT_PUTUS"); return; }
  if (lewat) { henti("BATAS_TERLEWATI"); return; }
  if (ilX + ilT - il0 > ILEGAL_MAKS) { henti("ENCODER_ILEGAL"); return; }
  if (mode == HOMING) {
    // Di luar batas rel, cart hanya boleh bergerak ke tengah.
    long tengah = (limMin + limMax) / 2;
    bool luar = cx < limMin || cx > limMax;
    if (luar && (long)(cx - tengah) * v20 > 0 && labs(v20) >= MACET_COUNT) {
      henti("ARAH_SALAH");
      return;
    }
    if (homeDiam) {  // motor mati, menunggu batang diam
      if (ms - tMulaiMs >= HOME_DIAM_MS) henti("BATANG_BELUM_DIAM");
      return;
    }
    if (ms - tMulaiMs >= HOME_GERAK_MS) { henti("HOME_TIDAK_SAMPAI"); return; }
  }
  if (mode == TUNGGU || mode == ANGKAT || mode == LEPAS) {  // motor mati
    if (ms - tMulaiMs >= 30000) henti(mode == TUNGGU ? "BATANG_TIDAK_SIAP" : "TIDAK_DIANGKAT");
    return;
  }

  int32_t maju = (int32_t)((int64_t)v20 * (int32_t)par::TSTOP_MS * 1000 /
                           (int32_t)(NV * CEPAT_US));
  if ((maju > 0 && cx + maju >= limMax) || (maju < 0 && cx + maju <= limMin)) {
    henti("BATAS_PREDIKSI");
    return;
  }

  if (mode == DIRT) {
    int32_t geser = cx - x0;
    if (abs(geser) >= DIR_COUNT) {
      bool benar = (geser > 0) == (arahDir > 0);
      if (arahDir > 0) dirPlus = benar; else dirMinus = benar;
      henti(benar ? "ARAH_BENAR" : "ARAH_SALAH");
      return;
    }
    float duty = (ms - tMulaiMs) * 1e-3f * DIR_RAMP;
    if (duty > min(dutyCap, par::DUTY_TERUJI)) { henti("TIDAK_BERGERAK"); return; }
    motor(arahDir * duty);
    return;
  }

  // Macet / salah arah: duty jelas di atas u_b dan arahnya tetap selama 150 ms.
  float ub = dutyNow >= 0 ? par::UB_PLUS : par::UB_MINUS;
  int arah = fabsf(dutyNow) > ub + 0.02f ? (dutyNow > 0 ? 1 : -1) : 0;
  if (arah != arahDuty) {
    arahDuty = arah;
    tArahMs = tAcuanMs = ms;
    cxAcuan = cx;
  }
  if (arah != 0) {
    if (abs(cx - cxAcuan) >= MACET_COUNT) { cxAcuan = cx; tAcuanMs = ms; }
    if (ms - tAcuanMs >= MACET_MS) { henti("MACET"); return; }
    if (ms - tArahMs >= MACET_MS && v20 * arah <= -MACET_COUNT) {
      dirPlus = dirMinus = false;
      henti("ARAH_SALAH");
      return;
    }
  }
  if (ms - tMulaiMs >= durasiMs) henti("SELESAI");
}

// ---------------- Kendali, tiap 10 ms ----------------
void kendali(uint32_t now) {
  uint32_t dt = now - tKendaliUs;
  tKendaliUs = now;
  uint32_t ms = millis();
  float t = (ms - tMulaiMs) * 1e-3f;
  bool aktif = false;  // true jika duty dari kd dikirim ke motor

  if (mode != DIRT) kd.ukur(posisiX(), sudut());

  if (mode == HOMING) {
    if (!homeDiam) {
      if (fabsf(kd.x) < HOME_TOL && fabsf(kd.vf) < 0.01f) {  // sampai di tengah: motor mati
        homeDiam = true;
        motorLepas();
        tMulaiMs = tAngkatMs = ms;
      }
    } else {  // batang harus diam di theta = 0 (menggantung) selama 0,3 s
      bool diam = fabsf(inti::bungkus(kd.theta)) < ANGKAT_RAD && fabsf(kd.wf) < ANGKAT_W;
      if (!diam) tAngkatMs = ms;
      if (ms - tAngkatMs >= ANGKAT_MS) homeBeres = true;
    }
  }
  if (mode == TUNGGU) {
    // AUTO: motor masih mati. Tunggu sampai jelas batang menggantung diam atau sedang diangkat.
    bool gantung = fabsf(inti::bungkus(kd.theta)) < ANGKAT_RAD && fabsf(kd.wf) < ANGKAT_W;
    if (!gantung) tAngkatMs = ms;
    if (fabsf(kd.phi) < TEGAK_RAD) {
      mode = ANGKAT;
      tMulaiMs = tAngkatMs = ms;
    } else if (par::SWINGUP && !pernahDiangkat && ms - tAngkatMs >= ANGKAT_MS && fabsf(kd.x) < 0.2f * kd.xSetengah) {
      mode = SWING;
      tMulaiMs = ms;  // dorongan awal swing-up dihitung dari sini
      t = 0;
    }
  } else if (mode == ANGKAT && autoAktif && fabsf(kd.phi) > TURUN_RAD) {
    mode = TUNGGU;  // batang diturunkan lagi; tangan mungkin masih dekat, jadi tanpa swing-up
    pernahDiangkat = true;
    tMulaiMs = tAngkatMs = ms;
  } else if (mode == ANGKAT) {
    bool siap = fabsf(kd.phi) < ANGKAT_RAD && fabsf(kd.wf) < ANGKAT_W &&
                fabsf(kd.x) < 0.3f * kd.xSetengah;
    if (!siap) tAngkatMs = ms;
    if (ms - tAngkatMs >= ANGKAT_MS) {
      phiTahan = kd.phi;
      mode = LEPAS;  // laptop menampilkan "LEPASKAN SEKARANG"
    }
  } else if (mode == LEPAS) {
    phiTahan += 0.02f * (kd.phi - phiTahan);  // ikuti gerakan tangan yang lambat
    if (!kd.bisaDitangkap(LEPAS_MAKS)) {
      mode = ANGKAT;
      tAngkatMs = ms;
    } else if (fabsf(kd.phi - phiTahan) > LEPAS_RAD && fabsf(kd.wf) > LEPAS_W &&
               kd.phi * kd.wf > 0) {
      kd.isiObserver();
      mode = BALANCE;
      tMulaiMs = ms;  // durasi dihitung sejak balancing dimulai
    }
  } else if (mode == SWING) {
    if (kd.energi > ENERGI_MAKS) { henti("ENERGI_BERLEBIH"); }
    else if (kd.bisaDitangkap(par::SW_TANGKAP)) { kd.isiObserver(); mode = BALANCE; }
  } else if (mode == BALANCE && fabsf(kd.phi) > JATUH_RAD) {
    if (!swingAktif) henti("JATUH");
    else if (++gagal > GAGAL_TANGKAP_MAKS) henti("GAGAL_TANGKAP");
    else mode = SWING;
  }

  if (mode == HOMING && !homeDiam) {
    kd.pindah(V_HOME, HOME_KP, dutyCap);
    aktif = true;
  }
  if (mode == BALANCE) {
    kd.balancing(ctrl, dutyCap);
    aktif = true;
  } else if (mode == SWING) {
    kd.swingup(t, ampPersen / 100.0f, dutyCap);
    aktif = true;
  } else if (mode == KERING) {
    // Uji kering: semua dihitung dan dicatat, tetapi motor TIDAK pernah menyala.
    if (fabsf(kd.phi) < JATUH_RAD) {
      kd.balancing(ctrl, dutyCap);
    } else {
      kd.swingup(t, ampPersen / 100.0f, dutyCap);
      kd.isiObserver();
    }
  }
  if (aktif) motor(kd.duty);

  float dutyLog = (mode == KERING) ? kd.duty : dutyNow;
  char b[300];
  snprintf(b, sizeof(b),
           "D,%lu,%lu,%d,%d,%ld,%ld,%.5f,%.5f,%.4f,%.4f,%.5f,%.4f,%.5f,%.4f,%.4f,%.4f,%.4f,%.4f,%lu,%lu,%lu",
           (unsigned long)seq, (unsigned long)(now - tMulaiUs), (int)mode, ctrl, (long)cx, (long)ct,
           posisiX(), sudut(), kd.vf, kd.wf, kd.xh[0], kd.xh[1], kd.xh[2], kd.xh[3], kd.energi,
           kd.um, kd.umEff, dutyLog, (unsigned long)dt, (unsigned long)(ilX + ilT - il0),
           (unsigned long)nTanda);
  if (!kirim(b, false)) dropN++;
  seq++;
  if (homeBeres) { alasan = "HOME_SELESAI"; selesai(); }
}

// ---------------- Perintah dari laptop ----------------
void perintah(char* s) {
  if (!strcmp(s, "H")) { hbMs = millis(); return; }
  if (!strcmp(s, "STOP")) { henti("STOP_PENGGUNA"); ok("STOP"); return; }
  if (!strcmp(s, "TANDA")) { nTanda++; return; }  // penanda gangguan di log
  if (!strcmp(s, "STAT")) {
    char b[240];
    snprintf(b, sizeof(b), "S,%08lX,%d,%d,%d,%ld,%ld,%.4f,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%s,%.4f",
             (unsigned long)bootId, refOK, PARAMETER_TERISI, dirPlus && dirMinus,
             (long)limMin, (long)limMax, dutyCap, par::TSTOP_MS, par::SIGN_X,
             par::SIGN_T, par::SIGN_M, nolT, cekT, PARAMETER_TERISI, par::BALANCE_C1,
             par::BALANCE_C2, par::SWINGUP, ampPersen, par::ID, kd.xSetengah);
    kirim(b, true);
    return;
  }
  if (mode != IDLE) { tolak("SEDANG_UJI"); return; }

  long a = 0, d = 0;
  if (!strcmp(s, "GET")) {
    baca();
    char b[96];
    snprintf(b, sizeof(b), "P,%ld,%ld,%lu,%lu", (long)cx, (long)ct, (unsigned long)ilX,
             (unsigned long)ilT);
    kirim(b, true);
  } else if (!strcmp(s, "REFX")) {        // cart didorong ke ujung A
    portENTER_CRITICAL(&mux); nolX = rawB; portEXIT_CRITICAL(&mux);
    refOK = true;
    dirPlus = dirMinus = false;
    ok("REFX");
  } else if (!strcmp(s, "ZEROT")) {       // batang diam menggantung
    portENTER_CRITICAL(&mux); nolTheta = rawA; portEXIT_CRITICAL(&mux);
    nolT = true;
    cekT = false;
    ok("ZEROT");
  } else if (!strcmp(s, "CEKT")) {        // ujung bawah batang ditahan ke arah B
    if (!PARAMETER_TERISI) { tolak("PARAMETER_KOSONG"); return; }
    if (!nolT) { tolak("BELUM_ZEROT"); return; }
    baca();
    cekT = sudut() > 10 * DEG_TO_RAD && sudut() < 60 * DEG_TO_RAD;
    if (cekT) ok("CEKT"); else tolak("TANDA_THETA_SALAH");
  } else if (!strncmp(s, "CAP ", 4)) {
    char* akhir;
    float cap = strtof(s + 4, &akhir);
    if (akhir == s + 4 || *akhir || !(cap >= 0.04f)) { tolak("CAP_MINIMUM_0.04"); return; }
    if (cap > par::DUTY_TERUJI + 1e-4f) { tolak("MELEBIHI_DUTY_TERUJI"); return; }
    dutyCap = cap;
    ok("CAP");
  } else if (sscanf(s, "AMP %ld", &a) == 1 && a >= 10 && a <= 100) {
    ampPersen = a;
    ok("AMP");
  } else if (sscanf(s, "OPEN %ld", &a) == 1 && a >= 1000 && a <= 60000) {
    if (!siapUmum()) return;
    durasiMs = a; ctrl = 0; ok("OPEN"); mulai(OPEN);
  } else if (sscanf(s, "KERING %ld %ld", &a, &d) == 2 && (a == 1 || a == 2) && d >= 1000 &&
             d <= 60000) {
    if (!siapUmum()) return;
    ctrl = a; durasiMs = d; ok("KERING"); mulai(KERING);
  } else if (sscanf(s, "DIR %ld", &a) == 1 && (a == 1 || a == -1)) {
    if (!siapMotor(false)) return;
    long tepi = (limMax - limMin) / 4;
    if (cx < limMin + tepi || cx > limMax - tepi) { tolak("HARUS_DI_TENGAH"); return; }
    arahDir = a; ctrl = 0; ok("DIR"); mulai(DIRT);
  } else if (sscanf(s, "BAL %ld %ld", &a, &d) == 2 && (a == 1 || a == 2) && d >= 1000 &&
             d <= 120000) {
    if (!siapMotor(true)) return;
    if (!(a == 1 ? par::BALANCE_C1 : par::BALANCE_C2)) { tolak("BALANCE_TIDAK_DIIZINKAN"); return; }
    ctrl = a; durasiMs = d; ok("BAL"); mulai(ANGKAT);
  } else if (sscanf(s, "SWING %ld %ld", &a, &d) == 2 && (a == 1 || a == 2) && d >= 1000 &&
             d <= 120000) {
    if (!siapMotor(true)) return;
    if (!par::SWINGUP) { tolak("SWINGUP_TIDAK_DIIZINKAN"); return; }
    if (fabsf(posisiX()) > 0.2f * kd.xSetengah) { tolak("HARUS_DI_TENGAH"); return; }
    if (fabsf(inti::bungkus(sudut())) > ANGKAT_RAD) { tolak("BATANG_HARUS_MENGGANTUNG"); return; }
    ctrl = a; durasiMs = d; ok("SWING"); mulai(SWING);
  } else if (!strcmp(s, "HOME")) {        // cart pelan ke tengah, lalu tunggu batang diam di 0
    // Boleh dimulai di luar batas rel (setelah berhenti di ujung), karena geraknya ke tengah.
    if (!siapUmum()) return;
    if (!(dirPlus && dirMinus)) { tolak("ARAH_BELUM_TERBUKTI"); return; }
    if (millis() - hbMs > HEARTBEAT_MS) { tolak("TANPA_HEARTBEAT"); return; }
    ctrl = 0; durasiMs = 60000; ok("HOME"); mulai(HOMING);
  } else if (!strncmp(s, "REL ", 4)) {    // setengah rel aman dari tengah, meter
    char* akhir;
    float rel = strtof(s + 4, &akhir);
    if (akhir == s + 4 || *akhir || !(rel >= REL_MIN)) { tolak("REL_MINIMUM_0.010"); return; }
    if (rel > par::X_SETENGAH + 1e-6f) { tolak("MELEBIHI_REL_TERUKUR"); return; }
    float a1 = (par::X_REF - rel) / par::M_PER_COUNT, a2 = (par::X_REF + rel) / par::M_PER_COUNT;
    limMin = max((long)ceilf(min(a1, a2)), (long)par::LIM_MIN);
    limMax = min((long)floorf(max(a1, a2)), (long)par::LIM_MAX);
    kd.xSetengah = rel;
    ok("REL");
  } else if (sscanf(s, "AUTO %ld %ld", &a, &d) == 2 && (a == 1 || a == 2) && d >= 1000 &&
             d <= 120000) {
    if (!siapMotor(true)) return;
    if (!(a == 1 ? par::BALANCE_C1 : par::BALANCE_C2)) { tolak("BALANCE_TIDAK_DIIZINKAN"); return; }
    if (fabsf(posisiX()) > 0.2f * kd.xSetengah) { tolak("HARUS_DI_TENGAH"); return; }
    ctrl = a; durasiMs = d; ok("AUTO"); mulai(TUNGGU);
    autoAktif = true;
    swingAktif = par::SWINGUP;  // jatuh saat balancing -> swing-up lagi hanya jika diizinkan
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

  bootId = esp_random();
  nextUs = micros() + CEPAT_US;
  ok("SIAP");
}

void loop() {
  bacaSerial();
  uint32_t now = micros();
  int32_t telat = (int32_t)(now - nextUs);
  if (telat < 0) return;
  nextUs += CEPAT_US;
  if (telat > (int32_t)CEPAT_US) nextUs = now + CEPAT_US;
  if (mode == IDLE) return;

  if (telat > (int32_t)TELAT_US) henti("LOOP_TERLAMBAT");
  if (mode == IDLE) return;  // uji tanpa motor langsung berakhir di henti()

  baca();
  v20 = cx - riwayat[idx % NV];
  riwayat[idx % NV] = cx;
  idx++;
  pengaman();
  if (mode == IDLE) return;
  if (++sub >= BAGI) {
    sub = 0;
    kendali(now);
  }
}
