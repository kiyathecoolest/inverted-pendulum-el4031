"""Menu dan pencatat uji kendali pendulum (pasangan firmware/kendali).

Pakai:
    python tools/kendali.py COM5 --sesi 2026-12-05_alat1

Data masuk ke data/<sesi>/kendali/. SEMUA percobaan dicatat di indeks.csv,
termasuk yang gagal, supaya tingkat keberhasilannya jujur.

SAAT UJI: SPASI = berhenti, G = tandai waktu gangguan (Windows). Ctrl+C = berhenti.
Siapkan pemutus daya motor fisik di dekat tangan.
"""
import argparse
import csv
import sys
import time

import serial

import lab
from lab import Alat, Ditolak, TanpaJawaban, angka, siap_motor, ya

KOLOM = ["seq", "t_us", "mode", "ctrl", "cx", "ct", "x", "theta", "vf", "wf",
         "xh_x", "xh_v", "xh_phi", "xh_dphi", "energi", "um", "um_eff", "duty",
         "dt_us", "ilegal", "tanda"]
KOLOM_INDEKS = ["berkas", "uji", "ctrl", "cap", "amp", "id_parameter", "alasan", "durasi_s",
                "n_harap", "n_terima", "rusak", "lewat_batas", "lama_balance_s",
                "balance_di_akhir", "dt_maks_us", "jumlah_tanda", "catatan"]
MODE_BALANCE = 5
PESAN_MODE = {3: "Angkat batang sampai tegak, lalu tahan diam...",
              8: ">>> LEPASKAN SEKARANG, lalu jauhkan tangan <<<",
              4: "Swing-up...", 5: "BALANCING"}


def baca_status(alat):
    s = alat.tanya("STAT", "S")
    st = dict(boot=s[1], ref=s[2] == "1", arah=s[4] == "1", min=int(s[5]), maks=int(s[6]),
              cap=float(s[7]), tstop=int(s[8]), nol_t=s[12] == "1", cek_t=s[13] == "1",
              terisi=s[14] == "1", bal=(s[15] == "1", s[16] == "1"), swing=s[17] == "1",
              amp=int(s[18]), id=s[19])
    if alat.boot is not None and st["boot"] != alat.boot:
        print("\n!!! ESP32 RESET. Titik nol dan cek arah HILANG: ulangi menu 1 dan 2.")
        print("!!! Cari penyebabnya (catu daya, noise motor, kabel USB) sebelum lanjut.")
    alat.boot = st["boot"]
    return st


def jalankan(alat, folder, nama, perintah, ctrl, durasi, batas, motor):
    """Jalankan satu uji, simpan log-nya, dan catat hasilnya apa pun hasilnya."""
    st = baca_status(alat)
    print("  SPASI = berhenti" + (", G = tandai gangguan" if lab.msvcrt else " (atau Ctrl+C)"))
    mode_lalu = [None]

    def tampilkan(baris):
        if baris[2] != mode_lalu[0]:
            mode_lalu[0] = baris[2]
            if baris[2] in PESAN_MODE:
                print(f"  {baris[1] / 1e6:6.2f} s  {PESAN_MODE[baris[2]]}", flush=True)

    h = alat.uji(perintah, batas, motor, len(KOLOM), float, {b"g": "TANDA", b"G": "TANDA"},
                 tampilkan)
    data = h["data"]
    berkas = f"{nama}_C{ctrl}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    with (folder / berkas).open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(KOLOM)
        w.writerows(data)

    bal = [d for d in data if d[2] == MODE_BALANCE]
    # Mode setelah pengereman (7) diabaikan: yang dinilai adalah mode sebelum uji berakhir.
    aktif = [d for d in data if d[2] != 7]
    di_akhir = bool(aktif) and aktif[-1][2] == MODE_BALANCE
    lama = len(bal) * 0.01
    dt = max((d[18] for d in data[1:]), default=0)
    tanda = int(data[-1][20]) if data else 0
    print(f"  Hasil: {h['alasan']} | balancing {lama:.2f} s | sampel {len(data)}/{h['n']} | "
          f"dt maks {dt / 1000:.2f} ms")
    if data and data[-1][19] > 0:
        print("  ! Ada transisi encoder ilegal: posisi/sudut mungkin salah. Ulangi menu 1.")
    if h["lewat"]:
        print("  ! Cart melewati batas aman. Jangan ulangi sebelum penyebabnya jelas.")
    catatan = input("  Catatan (kondisi awal, jenis gangguan, dll): ").strip()

    f_indeks = folder / "indeks.csv"
    baru = not f_indeks.exists()
    with f_indeks.open("a", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if baru:
            w.writerow(KOLOM_INDEKS)
        w.writerow([berkas, nama, ctrl, st["cap"], st["amp"], st["id"], h["alasan"], durasi,
                    h["n"], len(data), h["rusak"], h["lewat"], f"{lama:.2f}", int(di_akhir),
                    int(dt), tanda, catatan])
    print(f"  tersimpan: {berkas}")
    return h


def pilih_ctrl():
    while True:
        c = int(angka("  Controller (1 = EMA, 2 = observer)", 1, int))
        if c in (1, 2):
            return c


def menu_siap(alat, folder):
    print("\n[1] TITIK NOL DAN CEK TANDA - DAYA MOTOR MATI")
    input("  Dorong cart pelan ke ujung A sampai mentok, lalu Enter...")
    alat.tanya("REFX")
    input("  Geser cart ke dalam daerah aman. Diamkan batang menggantung, lalu Enter...")
    cx = alat.posisi()[0]
    st = baca_status(alat)
    if not st["min"] < cx < st["maks"]:
        print(f"  GAGAL: posisi {cx} di luar batas {st['min']}..{st['maks']}.")
        print("  Ulangi menu ini. Jika tetap gagal, cek encoder cart dan parameter.")
        return
    alat.tanya("ZEROT")
    input("  Dorong ujung bawah batang ke arah B sekitar 20-30 derajat dan TAHAN, lalu Enter...")
    try:
        alat.tanya("CEKT")
        print("  Tanda theta BENAR.")
    except Ditolak as e:
        print(f"  GAGAL: {e}. Cek kabel encoder sudut dan parameter. Motor tetap terkunci.")


def menu_arah(alat, folder):
    print("\n[2] ARAH MOTOR - cart di TENGAH daerah aman")
    if not siap_motor(alat):
        return
    for arah in (1, -1):
        input(f"  Perintah {arah:+d}: cart di tengah, tangan menjauh, lalu Enter...")
        h = jalankan(alat, folder, "arah", f"DIR {arah}", 0, 0, 20, True)
        if h["alasan"] != "ARAH_BENAR":
            print("  Arah BELUM terbukti. Jangan membalik kabel; cek penyebab dan parameter dulu.")
            return
    print("  Arah motor benar untuk kedua arah.")


def menu_open(alat, folder):
    print("\n[3] OPEN-LOOP + GANGGUAN - motor tidak pernah menyala, DAYA MOTOR MATI")
    print("Contoh: tahan batang tegak, mulai rekam, lepaskan; atau sentil batang yang menggantung.")
    durasi = angka("  Lama rekam (s, 1-60)", 10.0)
    input("  Siapkan posisi awal, lalu Enter...")
    jalankan(alat, folder, "openloop", f"OPEN {int(durasi * 1000)}", 0, durasi, durasi + 5, False)


def menu_kering(alat, folder):
    print("\n[4] UJI KERING - controller dihitung, motor tidak pernah menyala, DAYA MOTOR MATI")
    print("Gerakkan cart dan batang dengan tangan. Di log, 'duty' adalah duty yang AKAN dikirim.")
    print("Saat batang dekat tegak: miring ke +x (phi negatif) harus menghasilkan duty positif.")
    c = pilih_ctrl()
    durasi = angka("  Lama rekam (s, 1-60)", 15.0)
    input("  Enter untuk mulai...")
    jalankan(alat, folder, "kering", f"KERING {c} {int(durasi * 1000)}", c, durasi,
             durasi + 5, False)


def menu_balance(alat, folder):
    print("\n[5] BALANCING DENGAN ANGKAT MANUAL")
    c = pilih_ctrl()
    durasi = angka("  Lama balancing (s, 1-120)", 10.0)
    print("Satu orang mengangkat batang dari UJUNGNYA, satu orang memegang pemutus daya.")
    print("1. Angkat batang sampai tegak (+/-3 deg) dan tahan diam.")
    print("2. Setelah muncul LEPASKAN SEKARANG, lepaskan tanpa mendorong dan jauhkan tangan.")
    print("3. Motor aktif setelah batang mulai miring sendiri. Gerakan tangan yang cepat juga")
    print("   bisa terbaca sebagai lepas, jadi tangan harus selalu jauh dari jalur cart.")
    if not siap_motor(alat):
        return
    input("  Cart di tengah, tangan jauh dari jalur cart. Enter, lalu angkat batang...")
    jalankan(alat, folder, "balance", f"BAL {c} {int(durasi * 1000)}", c, durasi,
             durasi + 40, True)


def menu_swing(alat, folder):
    st = baca_status(alat)
    print("\n[6] SWING-UP + BALANCING")
    if not st["swing"]:
        print("  Swing-up masih DIKUNCI. Simulasi C1 dan C2 harus lulus semua variasi, lalu ekspor ulang.")
        return
    print(f"  AMP sekarang {st['amp']}%. Naikkan bertahap lewat menu 7.")
    print("  AMP kecil belum tentu bisa mencapai posisi tegak. Nilai itu untuk mengecek gerak dulu.")
    if not ya("  Balancing dengan angkat manual sudah berhasil untuk controller ini?"):
        print("  Selesaikan menu 5 dulu.")
        return
    c = pilih_ctrl()
    durasi = angka("  Lama uji total (s, 1-120)", 30.0)
    print("  Area putaran batang (360 derajat) harus kosong.")
    if not siap_motor(alat):
        return
    input("  Cart di tengah, batang diam menggantung, semua orang menjauh. Enter...")
    jalankan(alat, folder, "swingup", f"SWING {c} {int(durasi * 1000)}", c, durasi,
             durasi + 5, True)


def menu_atur(alat, folder):
    st = baca_status(alat)
    print(f"\n[7] PENGATURAN (CAP duty {st['cap']:.3f}, AMP {st['amp']}%)")
    print("CAP tidak bisa melebihi duty tertinggi yang diuji di kedua arah saat kalibrasi.")
    alat.tanya(f"CAP {angka('  CAP duty (0-1)', st['cap']):.4f}")
    alat.tanya(f"AMP {int(angka('  AMP swing-up (10-100%)', st['amp'], int))}")


MENU = [("Titik nol dan cek tanda", menu_siap), ("Arah motor", menu_arah),
        ("Open-loop + gangguan", menu_open), ("Uji kering (motor mati)", menu_kering),
        ("Balancing, angkat manual", menu_balance), ("Swing-up + balancing", menu_swing),
        ("Pengaturan CAP / AMP", menu_atur)]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="contoh: COM5")
    ap.add_argument("--sesi", default=time.strftime("%Y-%m-%d_alat1"), help="nama folder data")
    arg = ap.parse_args()

    folder = lab.AKAR / "data" / arg.sesi / "kendali"
    folder.mkdir(parents=True, exist_ok=True)
    alat = Alat(arg.port)
    print(f"Data disimpan di: {folder}")
    try:
        while True:
            try:
                st = baca_status(alat)

                def tulis(b):
                    return "OK" if b else "BELUM"

                print(f"\n=== ID parameter: {st['id']} ===")
                if not st["terisi"]:
                    print("PARAMETER KOSONG: jalankan ekspor_parameter di MATLAB, lalu upload ulang.")
                print(f"nol x {tulis(st['ref'])} | nol theta {tulis(st['nol_t'])} | "
                      f"tanda theta {tulis(st['cek_t'])} | arah motor {tulis(st['arah'])} | "
                      f"CAP duty {st['cap']:.3f} | AMP {st['amp']}%")
                print(f"izin: C1 {tulis(st['bal'][0])}, C2 {tulis(st['bal'][1])}, "
                      f"swing-up {tulis(st['swing'])}")
                for i, (nama, _) in enumerate(MENU, 1):
                    print(f" {i}. {nama}")
                pilih = input(" 0. Keluar\nPilih: ").strip()
                if pilih == "0":
                    break
                if pilih.isdigit() and 1 <= int(pilih) <= len(MENU):
                    MENU[int(pilih) - 1][1](alat, folder)
            except Ditolak as e:
                print(f"  DITOLAK firmware: {e}")
            except TanpaJawaban as e:
                print(f"  {e}. Cek port dan pastikan firmware KENDALI yang terpasang.")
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
