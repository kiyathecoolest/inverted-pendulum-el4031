"""Menu uji dan pencatat data kalibrasi pendulum (pasangan firmware/kalibrasi).

Pakai:
    python -m pip install pyserial
    python tools/lab.py COM5 --sesi 2026-12-02_alat1

Semua data masuk ke data/<sesi>/. Jalankan SATU sesi sampai selesai: membuka ulang
port biasanya me-reset ESP32, sehingga titik nol encoder hilang dan harus diulang.

SAAT UJI MOTOR: tekan SPASI (Windows) atau Ctrl+C untuk berhenti.
Ini bukan pengganti pemutus daya motor. Siapkan pemutus fisik di dekat tangan.
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import serial

try:
    import msvcrt
except ImportError:  # bukan Windows: pakai Ctrl+C
    msvcrt = None

BAUD = 921600
AKAR = Path(__file__).resolve().parents[1]
KOLOM_LOG = ["seq", "t_us", "fase", "cx", "ct", "duty", "ilegal"]
KOLOM_INDEKS = ["berkas", "uji", "arah", "duty", "henti", "ulangan", "alasan",
                "n_harap", "n_terima", "rusak", "lewat_batas", "valid"]
# Alasan berhenti yang datanya masih layak dianalisis.
ALASAN_VALID = {
    "ayun": {"SELESAI"},
    "arah": {"ARAH_BENAR"},
    "deadzone": {"BERGERAK", "TIDAK_BERGERAK"},
    "step": {"WAKTU_HABIS", "BATAS_PREDIKSI"},
}
MAKS_HILANG = 0.01  # data dianggap tidak valid jika lebih dari 1% sampel hilang
TOL_PUTARAN = 0.05  # menu 4: batas error tiap langkah (putaran), sama dengan identifikasi.m


def angka_log(s):
    """Duty berupa pecahan, kolom lain tetap bilangan bulat."""
    return float(s) if "." in s else int(s)


class Ditolak(Exception):
    """Perintah ditolak firmware."""


class TanpaJawaban(Exception):
    """Firmware tidak menjawab."""


def periksa(baris):
    """Kembalikan isi baris jika checksum cocok, selain itu None."""
    isi, pisah, cek = baris.rpartition("*")
    if not pisah or len(cek) != 2:
        return None
    x = 0
    for b in isi.encode("latin-1"):
        x ^= b
    try:
        return isi if int(cek, 16) == x else None
    except ValueError:
        return None


class Alat:
    def __init__(self, port):
        # serial_for_url menerima "COM5" maupun alamat uji seperti "socket://...".
        self.ser = serial.serial_for_url(port, BAUD, timeout=0.01)
        self.buf = bytearray()
        self.rusak = 0
        self.boot = None
        time.sleep(1.5)  # tunggu ESP32 selesai reset
        self.ser.reset_input_buffer()

    def kirim(self, perintah):
        self.ser.write((perintah + "\n").encode("ascii"))

    def baca_baris(self):
        """Semua baris yang sudah lengkap dan lolos checksum."""
        self.buf.extend(self.ser.read(max(1, self.ser.in_waiting)))
        hasil = []
        while b"\n" in self.buf:
            mentah, _, sisa = self.buf.partition(b"\n")
            self.buf = bytearray(sisa)
            teks = mentah.decode("latin-1").strip()
            if not teks:
                continue
            isi = periksa(teks)
            if isi is None:
                self.rusak += 1
            else:
                hasil.append(isi.split(","))
        return hasil

    def tanya(self, perintah, awalan="O", batas=1.5):
        self.kirim(perintah)
        akhir = time.monotonic() + batas
        while time.monotonic() < akhir:
            for b in self.baca_baris():
                if b[0] == "R":
                    raise Ditolak(b[1])
                # Jawaban "O" harus menyebut perintah yang sama.
                if b[0] == awalan and (awalan != "O" or b[1] == perintah.split()[0]):
                    return b
        raise TanpaJawaban(f"{perintah}: tidak ada jawaban dari ESP32")

    def status(self):
        s = self.tanya("STAT", "S")
        st = dict(boot=s[1], ref=s[2] == "1", lim=s[3] == "1", arah=s[4] == "1",
                  min=int(s[5]), maks=int(s[6]), cap=float(s[7]), tstop=int(s[8]),
                  sx=int(s[9]), st=int(s[10]), sm=int(s[11]))
        if self.boot is not None and st["boot"] != self.boot:
            print("\n!!! ESP32 RESET di tengah sesi. Titik nol, batas, tanda, dan arah HILANG.")
            print("!!! Cek catu daya/kabel, lalu ulangi dari menu 1.")
        self.boot = st["boot"]
        return st

    def posisi(self):
        p = self.tanya("GET", "P")
        return int(p[1]), int(p[2])

    def uji(self, perintah, batas_s, motor, n_kolom=len(KOLOM_LOG), tipe=angka_log, tombol=None,
            saat_data=None):
        """Jalankan satu uji dan kumpulkan datanya.

        tombol: {b"g": "TANDA"} = tombol tambahan yang mengirim perintah saat uji.
        saat_data: fungsi yang dipanggil untuk setiap baris data baru.
        """
        if motor:
            self.kirim("H")
        self.rusak = 0
        rusak_awal = self.rusak
        self.tanya(perintah)
        data, akhir_uji = [], None
        t_hb = 0.0
        batas = time.monotonic() + batas_s
        stop_dikirim = False
        while akhir_uji is None and time.monotonic() < batas:
            try:
                # Heartbeat dikirim dari loop ini: jika program macet, motor ikut berhenti.
                if motor and time.monotonic() - t_hb > 0.08:
                    self.kirim("H")
                    t_hb = time.monotonic()
                if msvcrt and msvcrt.kbhit():
                    t = msvcrt.getch()
                    if t == b" ":
                        self.kirim("STOP")
                        stop_dikirim = True
                    elif tombol and t in tombol:
                        self.kirim(tombol[t])
                for b in self.baca_baris():
                    if b[0] == "D" and len(b) == n_kolom + 1:
                        data.append([tipe(v) for v in b[1:]])
                        if saat_data:
                            saat_data(data[-1])
                    elif b[0] == "E":
                        akhir_uji = b
            except KeyboardInterrupt:
                self.kirim("STOP")
                stop_dikirim = True
        if akhir_uji is None:
            self.kirim("STOP")
            return dict(alasan="TANPA_AKHIR", n=0, lewat=0, data=data,
                        rusak=self.rusak - rusak_awal, stop=True)
        return dict(alasan=akhir_uji[1], n=int(akhir_uji[2]), lewat=int(akhir_uji[3]),
                    data=data, rusak=self.rusak - rusak_awal, stop=stop_dikirim)


class Sesi:
    def __init__(self, nama):
        self.dir = AKAR / "data" / nama
        self.dir.mkdir(parents=True, exist_ok=True)
        self.indeks = self.dir / "indeks.csv"
        self.f_konfig = self.dir / "konfig.json"
        self.konfig = json.loads(self.f_konfig.read_text()) if self.f_konfig.exists() else {}

    def simpan_konfig(self, **kw):
        self.konfig.update(kw)
        self.f_konfig.write_text(json.dumps(self.konfig, indent=2))

    def titik(self, nama, kolom, baris):
        """Tambahkan titik ukur manual ke titik_<nama>.csv."""
        f = self.dir / f"titik_{nama}.csv"
        baru = not f.exists()
        with f.open("a", newline="") as h:
            w = csv.writer(h)
            if baru:
                w.writerow(kolom)
            w.writerows(baris)
        print(f"  tersimpan: {f.relative_to(AKAR)}")

    def ulangan(self, uji, arah, duty, henti):
        if not self.indeks.exists():
            return 1
        with self.indeks.open(newline="") as h:
            return 1 + sum(r["uji"] == uji and r["arah"] == str(arah) and
                           r["duty"] == f"{duty:.4f}" and r["henti"] == henti
                           for r in csv.DictReader(h))

    def simpan_uji(self, hasil, uji, arah=0, duty=0.0, henti="-"):
        """duty = besar duty yang diperintahkan; duty sebenarnya ada di log."""
        ul = self.ulangan(uji, arah, duty, henti)
        nama = f"{uji}_{time.strftime('%H%M%S')}_{arah:+d}_d{duty:.3f}_{ul}.csv"
        with (self.dir / nama).open("w", newline="") as h:
            w = csv.writer(h)
            w.writerow(KOLOM_LOG)
            w.writerows(hasil["data"])
        n, terima = hasil["n"], len(hasil["data"])
        hilang = 1 - terima / n if n else 1
        valid = hasil["alasan"] in ALASAN_VALID[uji] and hilang <= MAKS_HILANG
        baru = not self.indeks.exists()
        with self.indeks.open("a", newline="") as h:
            w = csv.writer(h)
            if baru:
                w.writerow(KOLOM_INDEKS)
            w.writerow([nama, uji, arah, f"{duty:.4f}", henti, ul, hasil["alasan"], n, terima,
                        hasil["rusak"], hasil["lewat"], int(valid)])
        ilegal = hasil["data"][-1][6] if hasil["data"] else 0
        print(f"  {nama}: {hasil['alasan']}, {terima}/{n} sampel, "
              f"transisi encoder ilegal {ilegal}, {'VALID' if valid else 'TIDAK VALID'}")
        if ilegal:
            print("  ! Encoder kehilangan hitungan. Cek kabel, pull-up, ground, dan noise motor.")
        if hasil["lewat"]:
            print("  ! Cart melewati batas. Naikkan TSTOP (menu 9) atau turunkan duty.")
        return valid


# ---------------------------------------------------------------- alat bantu menu
def angka(teks, bawaan=None, tipe=float):
    while True:
        s = input(f"{teks}{f' [{bawaan}]' if bawaan is not None else ''}: ").strip()
        if not s and bawaan is not None:
            return bawaan
        try:
            return tipe(s.replace(",", "."))
        except ValueError:
            print("  Masukkan angka.")


def ya(teks):
    return input(f"{teks} (y/t): ").strip().lower() == "y"


def siap_motor(alat):
    st = alat.status()
    print(f"\nCAP duty {st['cap']:.3f}, TSTOP {st['tstop']} ms, batas {st['min']}..{st['maks']} count")
    print("CEK: tangan & kabel jauh dari jalur, pemutus daya siap, satu orang memegang pemutus.")
    print("Berhenti: SPASI / Ctrl+C / putus daya motor.")
    return input("Ketik NYALA jika daya motor sudah menyala dan semua aman: ").strip() == "NYALA"


# ---------------------------------------------------------------- menu uji
def menu_tanda(alat, sesi):
    print("\n[1] TANDA ENCODER - DAYA MOTOR MATI")
    # Deadzone diukur pada resolusi dan frekuensi PWM ini, jadi keduanya ikut disimpan.
    info = alat.tanya("INFO", "I")
    sesi.simpan_konfig(duty_level=int(info[1]), pwm_hz=int(info[2]))
    print("Tempel label A dan B di kedua ujung rel. Arah +x selalu dari A ke B.")
    for kode, teks in (("X", "Geser cart beberapa cm ke arah B"),
                       ("T", "Batang menggantung. Dorong ujung bawahnya ke arah B "
                             "sekitar 20 derajat, lalu TAHAN")):
        alat.tanya(f"SIGN {kode} 1")
        beda = []
        for i in range(3):
            input(f"  ({i + 1}/3) Kembalikan ke posisi awal dan diamkan, lalu Enter...")
            awal = alat.posisi()
            input(f"        {teks}, lalu Enter...")
            akhir = alat.posisi()
            beda.append((akhir[0] - awal[0]) if kode == "X" else (akhir[1] - awal[1]))
            print(f"        perubahan: {beda[-1]:+d} count")
        if min(abs(b) for b in beda) < 20:
            print("  GAGAL: perubahan terlalu kecil. Cek encoder/kabel, lalu ulangi menu ini.")
            return
        if not (all(b > 0 for b in beda) or all(b < 0 for b in beda)):
            print("  GAGAL: tanda berubah-ubah. Cek kabel kanal A/B encoder, lalu ulangi.")
            return
        s = 1 if beda[0] > 0 else -1
        alat.tanya(f"SIGN {kode} {s}")
        sesi.simpan_konfig(**{"sx" if kode == "X" else "st": s})
        print(f"  Tanda {kode} = {s:+d}")
    print("  Lanjut ke menu 2 (titik nol dan batas harus diatur setelah tanda benar).")


def menu_rel(alat, sesi):
    print("\n[2] UJUNG REL & BATAS AMAN - DAYA MOTOR MATI, geser cart dengan tangan")
    print("Batas aman diambil SEBELUM daerah berat/macet, bukan di ujung fisik.")
    input("  Dorong pelan ke ujung A sampai mentok, lalu Enter (posisi ini = 0)...")
    alat.tanya("REFX")
    hasil = {"ujung_A": 0}
    for nama, teks in (("aman_A", "geser ke arah B sampai cart mulai terasa RINGAN"),
                       ("aman_B", "geser ke arah B sampai TEPAT SEBELUM mulai terasa berat"),
                       ("ujung_B", "dorong pelan sampai mentok di ujung B")):
        input(f"  {nama}: {teks}, lalu Enter...")
        hasil[nama] = alat.posisi()[0]
        print(f"     {hasil[nama]} count")
    ulang = []
    for i in range(3):
        input(f"  Cek titik nol ({i + 1}/3): geser ke tengah, dorong lagi ke ujung A, lalu Enter...")
        ulang.append(alat.posisi()[0])
        print(f"     {ulang[-1]} count (idealnya mendekati 0)")
    urut = hasil["ujung_A"] <= hasil["aman_A"] < hasil["aman_B"] <= hasil["ujung_B"]
    if not urut:
        print("  GAGAL: urutan posisi tidak masuk akal. Cek tanda x (menu 1), lalu ulangi.")
        return
    sesi.titik("rel", ["nama", "cx"],
               [[k, v] for k, v in hasil.items()] + [["nol_ulang", u] for u in ulang])
    alat.tanya(f"LIM {hasil['aman_A']} {hasil['aman_B']}")
    sesi.simpan_konfig(lim=[hasil["aman_A"], hasil["aman_B"]])
    print("  Batas aman aktif. Kedua batas berlaku untuk semua uji motor.")


def cek_skala_x(titik):
    """Cocokkan mm = k*cx + x0. Kembalikan (k, sisa terbesar dalam mm, masalah atau None).

    Pemeriksaan yang sama ada di identifikasi.m (skala_cart). Samakan jika diubah.
    """
    mm = [t[0] for t in titik]
    cx = [t[1] for t in titik]
    if len(mm) < 2 or max(mm) == min(mm):
        return None, None, "butuh minimal 2 posisi penggaris yang berbeda"
    if max(cx) == min(cx):
        return None, None, (f"count cart tidak berubah (selalu {cx[0]}). Cek apakah cart digeser, "
                            "lalu cek encoder cart dan kabelnya")
    rm, rc = sum(mm) / len(mm), sum(cx) / len(cx)
    k = sum((c - rc) * (m - rm) for m, c in titik) / sum((c - rc) ** 2 for c in cx)
    sisa = max(abs(m - rm - k * (c - rc)) for m, c in titik)
    if k <= 0:
        return k, sisa, ("count tidak bertambah saat angka penggaris membesar. "
                         "Cek salah ketik, arah penggaris (membesar ke B), dan menu 1")
    if sisa > max(1, 0.05 * (max(mm) - min(mm))):
        return k, sisa, (f"data tidak membentuk satu garis (sisa maksimum {sisa:.1f} mm). Cek angka "
                         "penggaris, selip, encoder, dan apakah penggaris atau titik nol berubah")
    return k, sisa, None


def menu_skala_x(alat, sesi):
    print("\n[3] SKALA CART - DAYA MOTOR MATI")
    print("WAJIB ada penggaris di rel. Angkanya harus membesar ke arah B.")
    print("Pilih satu garis tepi cart sebagai penunjuk. Untuk setiap titik:")
    print("  geser cart -> baca penggaris -> ketik angkanya dalam mm (BUKAN nomor titik) -> Enter")
    print("Ambil minimal 5 posisi yang tersebar, maju lalu mundur, minimal 2 putaran.")
    kolom = ["mm", "cx"]
    baris = []
    try:
        while True:
            s = input("  Angka penggaris (mm), atau kosong untuk selesai: ").strip()
            if not s:
                break
            try:
                mm = float(s.replace(",", "."))
            except ValueError:
                mm = math.nan
            if not math.isfinite(mm):
                print("  Masukkan angka.")
                continue
            cx = alat.posisi()[0]
            print(f"     {mm} mm -> {cx} count")
            # Jarak kecil tidak diperiksa di sini karena bisa tertutup backlash.
            if baris and abs(mm - baris[-1][0]) >= 5 and (mm - baris[-1][0]) * (cx - baris[-1][1]) <= 0:
                print("  ! PERIKSA: count tidak berubah sesuai arah penggaris. Pastikan cart digeser dan")
                print("    angkanya benar. Jika sudah, berhenti dan cek encoder cart sebelum uji motor.")
            baris.append([mm, cx])
    except BaseException:  # berhenti di tengah (Ctrl+C atau ESP32 tidak menjawab): data tetap dicatat
        if baris:
            sesi.titik("skala_x_gagal", kolom, baris)
        raise
    if not baris:
        return

    f = sesi.dir / "titik_skala_x.csv"
    lama = []
    if f.exists():
        with f.open(newline="") as h:
            lama = [[float(r["mm"]), int(r["cx"])] for r in csv.DictReader(h)]
    k, sisa, masalah = cek_skala_x(baris)
    saran = "Perbaiki penyebabnya, lalu ulangi menu 3."
    if not masalah and lama:  # MATLAB memakai semua titik, jadi gabungannya juga harus layak
        k, sisa, masalah = cek_skala_x(lama + baris)
        if masalah:
            masalah = "tidak cocok dengan titik yang sudah tersimpan: " + masalah
            saran = "Ulangi menu 3 di sesi baru agar data tidak tercampur."
    if masalah:
        print(f"  TIDAK LAYAK: {masalah}.")
        print(f"  Data dicatat terpisah dan TIDAK dipakai MATLAB. {saran}")
        sesi.titik("skala_x_gagal", kolom, baris)
        return
    sesi.titik("skala_x", kolom, baris)
    print(f"  Skala: {1 / k:.2f} count/mm, sisa maksimum {sisa:.2f} mm ({len(lama) + len(baris)} titik).")
    if sisa > 1:
        print("  ! PERIKSA: sisa > 1 mm. Cek baca penggaris, selip/backlash sabuk, dan titik nol.")
    n = len({t[0] for t in lama + baris})
    if n < 5:
        print(f"  ! PERIKSA: baru {n} posisi berbeda, minimal 5 yang tersebar.")


def cek_putaran(baris, n):
    """Daftar masalah pada satu percobaan skala sudut; kosong = layak.

    Pemeriksaan yang sama ada di identifikasi.m (cek_putaran). Samakan jika diubah.
    """
    if [p for p, _ in baris] != [0, n, 0, -n, 0]:
        return ["langkah belum lengkap"]
    k = (baris[1][1] - baris[3][1]) / (2 * n)  # count per putaran
    if k <= 0:
        return ["count tidak bertambah ke arah + (cek arah putar dan menu 1)"]
    if any(abs(ct - k * p) > TOL_PUTARAN * k for p, ct in baris):
        # Jangan sebut jumlah putaran: k dari percobaan yang salah juga ikut salah.
        return ["count antar langkah tidak cocok (" + ", ".join(str(ct) for _, ct in baris) +
                "). Pastikan jumlah putaran benar dan batang diputar balik di langkah 2 dan 4"]
    return []


def ambil_putaran(alat, n, baris):
    """Isi baris dengan [target, ct]. Kembalikan False jika pengguna mengulang dari awal."""
    langkah = ((0, "Posisikan batang tepat di tanda acuan. Posisi ini menjadi 0."),
               (n, f"Putar batang {n} kali ke arah +."),
               (0, f"Putar BALIK {n} kali ke arah -, sampai kembali ke posisi awal."),
               (-n, f"Putar {n} kali LAGI ke arah -."),
               (0, f"Putar BALIK {n} kali ke arah +, sampai kembali ke posisi awal."))
    for i, (target, teks) in enumerate(langkah):
        print(f"\n  Langkah {i}/4: {teks}")
        if i:
            print(f"  Posisi akhir = {target:+d} putaran dari posisi awal. Tepatkan di tanda.")
        jawab = input("  Sudah? Tekan Enter. Salah putar? Ketik u untuk ulang dari awal: ")
        if jawab.strip().lower() == "u":
            return False
        if i == 0:
            alat.tanya("ZEROT")
        ct = alat.posisi()[1]
        baris.append([target, ct])
        print(f"     {ct} count")
    return True


def menu_skala_sudut(alat, sesi):
    print("\n[4] SKALA SUDUT - DAYA MOTOR MATI, tahan cart")
    kolom = ["percobaan", "putaran", "ct"]
    f = sesi.dir / "titik_skala_sudut.csv"
    terakhir = 0
    if f.exists():
        with f.open(newline="") as h:
            r = csv.DictReader(h)
            if r.fieldnames != kolom:
                print("  Sesi ini memakai format data lama. Mulai sesi baru agar data tidak tercampur.")
                return
            terakhir = max((int(b["percobaan"]) for b in r), default=0)
    print("Gunakan tanda tetap (batang menggantung diam atau garis acuan) sebagai posisi 0.")
    print("Arah + = ujung bawah batang MULAI bergerak ke B. Arah - = sebaliknya.")
    print("Target dihitung dari posisi awal. Kembali ke 0 berarti batang HARUS diputar balik.")
    print("Pertanyaan berikut hanya meminta angka. JANGAN memutar batang dulu.")
    n = angka("  Berapa putaran untuk setiap arah", 5, int)
    if not 1 <= n <= 20:
        print("  Isi 1 sampai 20. Pilih menu 4 lagi.")
        return
    while True:
        no = terakhir + 1
        print(f"\n  === Percobaan {no} ===")
        baris = []
        try:
            lengkap = ambil_putaran(alat, n, baris)
        finally:  # percobaan yang gagal atau berhenti di tengah tetap dicatat
            if baris:
                sesi.titik("skala_sudut", kolom, [[no, *b] for b in baris])
                terakhir = no
        if not lengkap:
            print("  Dibatalkan dan TIDAK dipakai.")
            if not ya("  Mulai lagi dari awal?"):
                return
            continue
        masalah = cek_putaran(baris, n)
        if masalah:
            print(f"  Percobaan {no} TIDAK LAYAK dan tidak dipakai:")
            for m in masalah:
                print(f"   - {m}")
        else:
            k = (baris[1][1] - baris[3][1]) / (2 * n)
            print(f"  Percobaan {no} LAYAK: {k:.1f} count/putaran.")
            print("  Cocokkan dengan label encoder: salah hitung yang selalu sama tidak terdeteksi.")
        print("  Ambil minimal 2 percobaan yang layak.")
        if not ya("  Ambil percobaan lagi?"):
            return


def menu_ayun(alat, sesi):
    print("\n[5] AYUNAN BEBAS - DAYA MOTOR MATI, cart DIKLEM (jangan jepit sabuk/batang)")
    print("Perekaman dimulai SEBELUM batang dilepas. Analisis membuang bagian awalnya.")
    durasi = angka("  Lama rekam (detik)", 30.0)
    ulang = int(angka("  Jumlah ulangan", 5, int))
    input("  Diamkan batang menggantung sampai benar-benar diam, lalu Enter (theta = 0)...")
    alat.tanya("ZEROT")
    for i in range(ulang):
        input(f"  ({i + 1}/{ulang}) Simpangkan 10-15 derajat dan TAHAN, lalu Enter. "
              "Lepaskan tanpa mendorong setelah muncul 'MEREKAM'...")
        print("  MEREKAM - lepaskan sekarang")
        sesi.simpan_uji(alat.uji(f"REC {int(durasi * 1000)}", durasi + 5, False), "ayun")
        input("  Tunggu batang berhenti SENDIRI (untuk cek titik nol), lalu Enter...")
        sesi.titik("nol_sudut", ["ct"], [[alat.posisi()[1]]])


def menu_arah(alat, sesi):
    print("\n[6] ARAH MOTOR - letakkan cart di TENGAH batas aman")
    if not siap_motor(alat):
        return
    for percobaan in range(2):
        hasil = []
        for arah in (1, -1):
            input(f"  Perintah {arah:+d}: geser cart ke tengah, jauhkan tangan, lalu Enter...")
            h = alat.uji(f"DIR {arah}", 20, True)
            sesi.simpan_uji(h, "arah", arah)
            hasil.append(h["alasan"])
            if h["alasan"] not in ("ARAH_BENAR", "ARAH_SALAH"):
                print(f"  Uji berhenti: {h['alasan']}. Cari penyebabnya sebelum mengulang.")
                print("  Jika TIDAK_BERGERAK: cek daya/wiring/encoder dulu, baru naikkan CAP bertahap.")
                return
        if hasil == ["ARAH_BENAR", "ARAH_BENAR"]:
            sesi.simpan_konfig(sm=alat.status()["sm"])
            print("  Arah motor TERBUKTI benar di kedua arah.")
            return
        if hasil != ["ARAH_SALAH", "ARAH_SALAH"]:
            print("  GAGAL: hasil kedua arah tidak konsisten. Cek IN1/IN2, driver, dan encoder.")
            return
        if percobaan == 1:
            print("  GAGAL: masih salah setelah tanda dibalik. Cek wiring.")
            return
        print("  Motor terbalik di kedua arah. Tanda motor dibalik lewat program, kabel tetap.")
        alat.tanya(f"SIGN M {-alat.status()['sm']}")


def menu_deadzone(alat, sesi):
    print("\n[7] DEADZONE - batang menggantung diam")
    print("Ambil minimal 5 posisi yang tersebar di daerah aman.")
    if not siap_motor(alat):
        return
    ulang = int(angka("  Ulangan per arah di tiap posisi", 5, int))
    while True:
        if not ya("  Uji satu posisi lagi?"):
            return
        input("  Geser cart ke posisi uji, diamkan batang, jauhkan tangan, lalu Enter...")
        for i in range(ulang):
            for arah in (1, -1):  # bolak-balik supaya kembali ke dekat posisi awal
                h = alat.uji(f"DZ {arah}", 20, True)
                sesi.simpan_uji(h, "deadzone", arah)
                if h["stop"] or h["alasan"] not in ALASAN_VALID["deadzone"]:
                    print(f"  Dihentikan: {h['alasan']}")
                    return
                time.sleep(1.0)


def menu_step(alat, sesi):
    print("\n[8] STEP MOTOR - mulai dari duty kecil, naik bertahap")
    st = alat.status()
    rentang = st["maks"] - st["min"]
    print("Duty (0-1) harus di atas deadzone dan tidak melebihi CAP (menu 9).")
    s = input("  Daftar duty dari kecil ke besar, pisahkan dengan spasi (contoh format: 0.10 0.20): ")
    try:
        daftar = sorted({round(abs(float(p.replace(",", "."))), 4) for p in s.split()})
    except ValueError:
        print("  Daftar duty tidak valid.")
        return
    if not daftar:
        return
    if daftar[0] < 0.04 or daftar[-1] > st["cap"]:
        print(f"  Duty harus antara 0.04 dan CAP {st['cap']:.3f}.")
        return
    durasi = int(angka("  Lama motor menyala (ms, 50-1500)", 400, int))
    henti = "L" if ya("  Akhiri dengan motor DILEPAS (coast)? t = direm") else "R"
    ulang = int(angka("  Ulangan per duty per arah", 3, int))
    if not siap_motor(alat):
        return
    for duty in daftar:
        print(f"\n  === Duty {duty:.3f} ===")
        for i in range(ulang):
            for arah in (1, -1):
                while True:
                    input(f"  Arah {arah:+d}: geser cart ke dekat batas aman "
                          f"{'A' if arah > 0 else 'B'}, diamkan batang, jauhkan tangan, Enter...")
                    cx = alat.posisi()[0]
                    jarak = (cx - st["min"]) if arah > 0 else (st["maks"] - cx)
                    if 0 < jarak < 0.35 * rentang:
                        break
                    print(f"  Posisi {cx} belum cocok (harus di dalam batas dan dekat sisi awal).")
                h = alat.uji(f"STEP {arah * duty:.4f} {durasi} {henti}", 10, True)
                sesi.simpan_uji(h, "step", arah, duty, henti)
                if h["stop"] or h["lewat"] or h["alasan"] not in ALASAN_VALID["step"]:
                    print("  Rangkaian uji dihentikan. Periksa penyebabnya sebelum lanjut.")
                    return
        if duty != daftar[-1] and not ya("  Jarak berhenti aman? Lanjut ke duty berikutnya"):
            return


def menu_atur(alat, sesi):
    st = alat.status()
    print(f"\n[9] PENGATURAN  (CAP duty {st['cap']:.3f}, TSTOP {st['tstop']} ms)")
    print("Naikkan CAP sedikit demi sedikit. TSTOP: pakai saran MATLAB setelah uji step.")
    cap = angka("  CAP duty (0.04-1)", st["cap"])
    tstop = int(angka("  TSTOP ms (30-500)", st["tstop"], int))
    if tstop < st["tstop"] and not ya("  TSTOP lebih kecil = cart berhenti LEBIH DEKAT ke batas. Yakin?"):
        tstop = st["tstop"]
    alat.tanya(f"CAP {cap:.4f}")
    alat.tanya(f"TSTOP {tstop}")
    sesi.simpan_konfig(cap=cap, tstop=tstop)


def menu_cek_nol(alat, sesi):
    print("\n[10] CEK HITUNGAN HILANG - DAYA MOTOR MATI, setelah uji motor")
    input("  Dorong cart ke ujung A seperti saat menetapkan titik nol, lalu Enter...")
    cx = alat.posisi()[0]
    print(f"  Posisi: {cx} count. Bandingkan dengan sebaran 'nol_ulang' dari menu 2.")
    sesi.titik("cek_nol", ["cx"], [[cx]])


MENU = [("Tanda kedua encoder", menu_tanda), ("Ujung rel dan batas aman", menu_rel),
        ("Skala cart", menu_skala_x), ("Skala sudut", menu_skala_sudut),
        ("Ayunan bebas", menu_ayun), ("Arah motor", menu_arah),
        ("Deadzone", menu_deadzone), ("Step motor", menu_step),
        ("Pengaturan CAP / TSTOP", menu_atur), ("Cek hitungan hilang", menu_cek_nol)]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="contoh: COM5")
    ap.add_argument("--sesi", default=time.strftime("%Y-%m-%d_alat1"),
                    help="nama folder data; pakai nama berbeda untuk alat yang berbeda")
    arg = ap.parse_args()

    sesi = Sesi(arg.sesi)
    alat = Alat(arg.port)
    print(f"Data disimpan di: {sesi.dir}")
    try:
        while True:
            try:
                st = alat.status()
                print(f"\n=== boot {st['boot']} | nol x {'OK' if st['ref'] else 'BELUM'} | "
                      f"batas {'OK' if st['lim'] else 'BELUM'} | "
                      f"arah motor {'OK' if st['arah'] else 'BELUM'} ===")
                for i, (nama, _) in enumerate(MENU, 1):
                    print(f" {i:2d}. {nama}")
                pilih = input("  0. Keluar\nPilih: ").strip()
                if pilih == "0":
                    break
                if pilih.isdigit() and 1 <= int(pilih) <= len(MENU):
                    MENU[int(pilih) - 1][1](alat, sesi)
            except Ditolak as e:
                print(f"  DITOLAK firmware: {e}")
            except TanpaJawaban as e:
                print(f"  {e}. Cek port, kabel USB, dan firmware.")
                if not ya("  Coba lagi?"):
                    break
    except (KeyboardInterrupt, EOFError):
        print("\nKeluar.")
    finally:
        try:
            alat.kirim("STOP")
            alat.ser.flush()
            alat.ser.close()
        except (serial.SerialException, OSError):
            pass


if __name__ == "__main__":
    sys.exit(main())
