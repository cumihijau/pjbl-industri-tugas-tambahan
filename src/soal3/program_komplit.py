import cv2
import numpy as np
import csv
import os
import time
import random

from datetime import datetime
from collections import deque
from coppeliasim_zmqremoteapi_client import RemoteAPIClient


# ============================================================
# 1. KONFIGURASI
# ============================================================

KECEPATAN_CONVEYOR = 0.03
INTERVAL_JAGA_KECEPATAN = 0.5
MAJU_CONVEYOR_SAAT_RETRY = 0.25  # detik; sekitar 7,5 mm pada 0,03 m/s
MAKS_PERCOBAAN_AMBIL = 3
JEDA_VERIFIKASI_SUCTION = 0.25  # detik; kirim ulang perintah RUN berkala
BATAS_PIXEL = 500
FRAME_STABIL = 3
FRAME_KOSONG = 3

# Waktu conveyor tetap berjalan setelah warna balok tervalidasi
DELAY_SEBELUM_STOP = 0

# Lama conveyor berhenti untuk semua warna yang terdeteksi
DURASI_CONVEYOR_STOP = 0.5

FILE_CSV = "hasil_sorting_robot.csv"
# Semua warna terdeteksi diproses dengan urutan yang sama.

# Konfigurasi spawning balok
TEMPLATE_BALOK = "/Cuboid[0]"
POSISI_SPAWNING = [0.100, -0.425, 0.110]  # World, meter; X +0.05, Z -0.05
JEDA_SPAWNING = 0.5
WARNA_SPAWNING = {
    "MERAH": [1.0, 0.0, 0.0],
    "HIJAU": [0.0, 1.0, 0.0],
    "BIRU": [0.0, 0.0, 1.0],
}

# Tampilan monitoring
NAMA_WINDOW = "SORTING ROBOT DOBOT - LIVE MONITOR"
LEBAR_WINDOW = 400
TINGGI_WINDOW = 200
LEBAR_TAMPILAN = 400

data_deteksi = []
nomor_objek = 0


# ============================================================
# 2. KONEKSI COPPELIASIM
# ============================================================

print("=" * 55)
print("        SISTEM SORTING ROBOT DOBOT")
print("=" * 55)
print("[INFO] Menghubungkan ke CoppeliaSim...")

client = RemoteAPIClient()
sim = client.require("sim")

sensor_vision = sim.getObject("/visionSensor_colour")
conveyor = sim.getObject("/efficientConveyor")
template_balok = sim.getObject(TEMPLATE_BALOK)

# DummyA akan menjadi child dari balok ketika suction berhasil menempel.
# Saat suction terlepas, parent DummyA kembali ke suctionCup_link2.
dummy_suction = sim.getObject("/Dobot/suctionCup/DummyA")
link_suction = sim.getObject("/Dobot/suctionCup_link2")

print("[OK] Vision Sensor ditemukan.")
print("[OK] Conveyor ditemukan.")

# Catat apakah simulasi sudah berjalan sebelum program ini dimulai.
simulasi_awalnya_berjalan = (
    sim.getSimulationState() != sim.simulation_stopped
)

if not simulasi_awalnya_berjalan:
    print("[INFO] Menjalankan simulasi CoppeliaSim...")
    sim.startSimulation()
else:
    print("[INFO] Simulasi CoppeliaSim sudah berjalan.")


# ============================================================
# 3. KONTROL CONVEYOR
# ============================================================

def atur_conveyor(kecepatan):
    # Antarmuka conveyor sesuai script Lua model:
    sim.setBufferProperty(
        conveyor,
        "customData.__ctrl__",
        sim.packTable({"vel": float(kecepatan)})
    )


def hentikan_conveyor():
    # Mengirim setpoint nol langsung setelah delay selesai.
    atur_conveyor(0.0)
    print("[CONVEYOR] STOP langsung: vel=0.0 dikirim.")


def jalankan_conveyor():
    atur_conveyor(KECEPATAN_CONVEYOR)
    print(f"[CONVEYOR] RUN - kecepatan {KECEPATAN_CONVEYOR:.3f}")


def jaga_kecepatan_conveyor():
    """
    Kirim ulang setpoint kecepatan secara berkala selama conveyor RUN.
    Ini menjaga setpoint tetap 0.03 tanpa menulis ke customData setiap frame.
    """
    global waktu_perintah_conveyor
    sekarang = time.monotonic()

    if sekarang - waktu_perintah_conveyor >= INTERVAL_JAGA_KECEPATAN:
        atur_conveyor(KECEPATAN_CONVEYOR)
        waktu_perintah_conveyor = sekarang


# ============================================================
# 4. DETEKSI WARNA
# ============================================================

def deteksi_warna(frame):
    hsv = cv2.cvtColor(frame, cv2.COLOR_RGB2HSV)

    red1 = cv2.inRange(
        hsv,
        np.array([0, 100, 70]),
        np.array([10, 255, 255])
    )

    red2 = cv2.inRange(
        hsv,
        np.array([170, 100, 70]),
        np.array([180, 255, 255])
    )

    masks = {
        "MERAH": cv2.bitwise_or(red1, red2),
        "HIJAU": cv2.inRange(
            hsv,
            np.array([36, 80, 60]),
            np.array([85, 255, 255])
        ),
        "BIRU": cv2.inRange(
            hsv,
            np.array([90, 80, 60]),
            np.array([135, 255, 255])
        )
    }

    jumlah = {
        warna: cv2.countNonZero(mask)
        for warna, mask in masks.items()
    }

    warna = max(jumlah, key=jumlah.get)
    pixel = jumlah[warna]

    if pixel < BATAS_PIXEL:
        return "TIDAK TERDETEKSI", 0

    return warna, pixel


# ============================================================
# 5. MEMBACA VISION SENSOR
# ============================================================

def ambil_frame():
    image, resolution = sim.getVisionSensorImg(sensor_vision)

    frame = np.frombuffer(
        image,
        dtype=np.uint8
    ).reshape(
        resolution[1],
        resolution[0],
        3
    )

    return cv2.flip(frame, 0)


# ============================================================
# 6. PENYIMPANAN DATA CSV
# ============================================================

def simpan_data(warna, pixel):
    global nomor_objek

    nomor_objek += 1

    data = {
        "Nomor": nomor_objek,
        "Waktu": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "Warna": warna,
        "Piksel": pixel
    }

    data_deteksi.append(data)

    print("\n[DATA TERSIMPAN]")
    print(f"Nomor : {nomor_objek}")
    print(f"Warna : {warna}")
    print(f"Piksel: {pixel}")


# ============================================================
# 7. SPAWNING BALOK ACAK
# ============================================================

def spawn_balok_acak():
    """
    Menggandakan /Cuboid[0], memindahkan salinan ke koordinat World
    yang ditentukan, lalu memberi warna merah/hijau/biru secara acak.
    Template asli tidak dipindahkan atau diwarnai.
    """
    warna_baru = random.choice(list(WARNA_SPAWNING.keys()))

    # Gandakan shape template. Hasil berupa daftar handle objek baru.
    hasil_copy = sim.copyPasteObjects([template_balok], 0)
    if not hasil_copy:
        raise RuntimeError("CoppeliaSim tidak mengembalikan handle balok hasil duplikasi.")

    balok_baru = hasil_copy[0]

    # Pindahkan salinan ke posisi absolut terhadap World.
    sim.setObjectPosition(
        balok_baru,
        sim.handle_world,
        POSISI_SPAWNING
    )

    # Ratakan orientasi salinan terhadap sumbu World agar tidak mewarisi
    # kemiringan orientasi template.
    sim.setObjectOrientation(
        balok_baru,
        sim.handle_world,
        [0.0, 0.0, 0.0]
    )

    # Atur warna diffuse/ambient pada salinan.
    sim.setShapeColor(
        balok_baru,
        "",
        sim.colorcomponent_ambient_diffuse,
        WARNA_SPAWNING[warna_baru]
    )

    print("\n[SPAWNING] Balok baru berhasil dibuat.")
    print(f"[SPAWNING] Handle : {balok_baru}")
    print(f"[SPAWNING] Warna  : {warna_baru}")
    print(
        "[SPAWNING] Posisi : "
        f"X={POSISI_SPAWNING[0]:.3f}, "
        f"Y={POSISI_SPAWNING[1]:.3f}, "
        f"Z={POSISI_SPAWNING[2]:.3f} m (World)"
    )
    return balok_baru, warna_baru


# ============================================================
# 8. KONTROL DOBOT
# ============================================================

# Format: (motor1, motor2, motor3, motor4, suction)
GERAKAN_SORTING = {
    "BIRU": [
        (0, 0, 0, 0, False),
        (0, 33, 18, 0, True),
        (0, 0, 0, 0, True),
        (100, 0, 0, 0, True),
        (100, 0, 20, 0, False),
        (0, 0, 0, 0, False),
    ],
    "MERAH": [
        (0, 0, 0, 0, False),
        (0, 33, 18, 0, True),
        (0, 0, 0, 0, True),
        (-100, 0, 0, 0, True),
        (-100, 0, 20, 0, False),
        (0, 0, 0, 0, False),
    ],
    "HIJAU": [
        (0, 0, 0, 0, False),
        (0, 33, 18, 0, True),
        (0, 0, 0, 0, True),
        (-40, 95, -70, 0, True),
        (-40, 95, -70, 0, False),
        (0, 0, 0, 0, False),
    ],
}


def kirim_langkah_dobot(langkah, nomor_langkah, warna):
    m1, m2, m3, m4, suction = langkah

    sim.setInt32Signal("dobot_done", 0)

    for indeks, sudut in enumerate((m1, m2, m3, m4), start=1):
        sim.setFloatSignal(f"dobot_m{indeks}", float(sudut))

    sim.setInt32Signal("dobot_suction", 1 if suction else 0)
    sim.setInt32Signal("dobot_cmd", 1)

    print(
        f"[DOBOT] {warna} langkah {nomor_langkah}: "
        f"{(m1, m2, m3, m4)}, "
        f"suction={'ON' if suction else 'OFF'}"
    )

    batas_waktu = time.monotonic() + 45.0
    while time.monotonic() < batas_waktu:
        if sim.getInt32Signal("dobot_done") == 1:
            return
        time.sleep(0.05)

    raise TimeoutError(
        f"Dobot tidak menyelesaikan langkah {nomor_langkah} "
        f"warna {warna} dalam 45 detik."
    )


def suction_berhasil():
    """
    Memeriksa status fisik suction dari hierarki objek CoppeliaSim.
    Pada script suction cup, DummyA diparent-kan ke shape balok saat berhasil.
    """
    parent_dummy = sim.getObjectParent(dummy_suction)
    return parent_dummy != link_suction


def maju_conveyor_sedikit():
    """Majukan balok sedikit, lalu hentikan conveyor sebelum percobaan ulang."""
    print(
        f"[RETRY] Conveyor maju {MAJU_CONVEYOR_SAAT_RETRY:.2f} detik "
        f"(perkiraan {KECEPATAN_CONVEYOR * MAJU_CONVEYOR_SAAT_RETRY * 1000:.1f} mm)."
    )
    jalankan_conveyor()
    time.sleep(MAJU_CONVEYOR_SAAT_RETRY)
    hentikan_conveyor()
    time.sleep(0.35)  # beri waktu balok benar-benar diam


def gerakan_dobot(warna):
    gerakan = GERAKAN_SORTING.get(warna)

    if gerakan is None:
        print(f"[DOBOT] Warna {warna} belum memiliki gerakan.")
        return

    print(f"\\n[DOBOT] Memulai sorting warna {warna}.")

    # Tiga langkah pertama adalah urutan menuju titik ambil, aktifkan
    # suction, lalu angkat. Verifikasi dilakukan setelah balok diangkat.
    langkah_ambil = gerakan[:3]
    langkah_sortir = gerakan[3:]
    berhasil = False

    for percobaan in range(1, MAKS_PERCOBAAN_AMBIL + 1):
        print(f"[DOBOT] Percobaan pengambilan {percobaan}/{MAKS_PERCOBAAN_AMBIL}")

        for nomor, langkah in enumerate(langkah_ambil, start=1):
            kirim_langkah_dobot(langkah, nomor, warna)

        time.sleep(JEDA_VERIFIKASI_SUCTION)

        if suction_berhasil():
            print("[DOBOT] SUCTION BERHASIL: balok terdeteksi menempel.")
            berhasil = True
            break

        print("[DOBOT] SUCTION GAGAL: balok belum menempel.")

        # Kembali ke posisi awal dan matikan suction sebelum conveyor bergerak.
        kirim_langkah_dobot((0, 0, 0, 0, False), 99, warna)

        if percobaan < MAKS_PERCOBAAN_AMBIL:
            maju_conveyor_sedikit()

    if not berhasil:
        print(
            f"[ERROR] Balok {warna} gagal diambil setelah "
            f"{MAKS_PERCOBAAN_AMBIL} percobaan. "
            "Sorting dibatalkan agar robot tidak menjatuhkan balok."
        )
        return False

    # Hanya lanjut ke lokasi sortir jika status suction sudah terverifikasi.
    for nomor, langkah in enumerate(langkah_sortir, start=4):
        kirim_langkah_dobot(langkah, nomor, warna)

    print(f"[DOBOT] Sorting warna {warna} selesai.")
    return True


# ============================================================
# 9. TAMPILAN MONITORING OPENCV
# ============================================================

WARNA_BGR = {
    "MERAH": (55, 65, 235),
    "HIJAU": (70, 190, 90),
    "BIRU": (235, 130, 45),
    "TIDAK TERDETEKSI": (150, 150, 150)
}


def gambar_panel(frame, warna, pixel, status, fase,
                 sisa_waktu, fps, conveyor_aktif):
    """
    Tampilan sederhana:
    - Video kamera sebagai tampilan utama.
    - Hanya nama warna yang terdeteksi.
    - Loading bar dan sisa waktu ketika menunggu delay.
    Tidak menampilkan indikator FPS, jumlah objek, atau status tambahan.
    """
    kamera = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)

    tinggi_asli, lebar_asli = kamera.shape[:2]
    skala = min(
        LEBAR_TAMPILAN / max(1, lebar_asli),
        380 / max(1, tinggi_asli)
    )
    lebar_baru = max(1, int(lebar_asli * skala))
    tinggi_baru = max(1, int(tinggi_asli * skala))

    kamera = cv2.resize(
        kamera,
        (lebar_baru, tinggi_baru),
        interpolation=cv2.INTER_LINEAR if skala >= 1 else cv2.INTER_AREA
    )

    # Header sederhana hanya untuk warna dan loading delay.
    header_h = 92 if fase == "DELAY" else 58
    dashboard = np.zeros(
        (header_h + tinggi_baru, lebar_baru, 3),
        dtype=np.uint8
    )
    dashboard[:header_h, :] = (25, 29, 38)
    dashboard[header_h:, :] = kamera

    font = cv2.FONT_HERSHEY_SIMPLEX
    warna_label = WARNA_BGR.get(warna, (225, 225, 225))

    cv2.putText(
        dashboard,
        f"WARNA TERDETEKSI: {warna}",
        (18, 38),
        font,
        0.8,
        warna_label,
        2,
        cv2.LINE_AA
    )

    if fase == "DELAY":
        durasi_total = max(DELAY_SEBELUM_STOP, 0.001)
        progress = 1.0 - min(1.0, sisa_waktu / durasi_total)
        progress = max(0.0, min(1.0, progress))

        cv2.putText(
            dashboard,
            f"Menunggu sebelum conveyor STOP: {sisa_waktu:.1f} detik",
            (18, 70),
            font,
            0.55,
            (245, 245, 245),
            1,
            cv2.LINE_AA
        )

        x1, y1 = 18, 78
        x2, y2 = lebar_baru - 18, 87
        cv2.rectangle(dashboard, (x1, y1), (x2, y2), (70, 70, 70), -1)

        fill_x = x1 + int((x2 - x1) * progress)
        if fill_x > x1:
            cv2.rectangle(
                dashboard,
                (x1, y1),
                (fill_x, y2),
                (70, 190, 245),
                -1
            )

    cv2.imshow(NAMA_WINDOW, dashboard)


# ============================================================
# 10. VARIABEL SISTEM / STATE MACHINE
# ============================================================

riwayat_warna = deque(maxlen=FRAME_STABIL)
jumlah_frame_kosong = 0
siap_mendeteksi = True

# Fase: IDLE, DELAY, STOP
fase = "IDLE"
waktu_akhir_fase = 0.0

status = "MENUNGGU BALOK"
warna_terakhir_diproses = "TIDAK TERDETEKSI"
conveyor_aktif = True
waktu_perintah_conveyor = time.monotonic()

waktu_frame_sebelumnya = time.monotonic()
fps = 0.0


# ============================================================
# 11. PROGRAM UTAMA
# ============================================================

try:
    cv2.namedWindow(NAMA_WINDOW, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(NAMA_WINDOW, LEBAR_WINDOW, TINGGI_WINDOW)

    print("\n" + "=" * 55)
    print("SORTING ROBOT AKTIF")
    print("Tekan Q atau Ctrl+C untuk menghentikan sistem.")
    print("=" * 55)

    # Spawn satu balok saat program pertama kali dijalankan.
    # Posisi menggunakan koordinat World yang sama dengan konfigurasi
    # spawning berikutnya: [0.100, -0.425, 0.110] meter.
    print("\n[START] Membuat balok pertama pada posisi spawning...")
    balok_awal, warna_awal = spawn_balok_acak()
    print(f"[START] Balok pertama: {warna_awal}, handle={balok_awal}")

    jalankan_conveyor()

    while True:
        sekarang = time.monotonic()

        # ----------------------------------------------------
        # A. BACA KAMERA TERUS-MENERUS
        # ----------------------------------------------------
        frame = ambil_frame()
        warna, pixel = deteksi_warna(frame)

        # Hitung FPS tampilan.
        delta = sekarang - waktu_frame_sebelumnya
        if delta > 0:
            fps = 0.9 * fps + 0.1 * (1.0 / delta) if fps > 0 else 1.0 / delta
        waktu_frame_sebelumnya = sekarang

        # ----------------------------------------------------
        # B. VALIDASI DETEKSI WARNA SAAT SISTEM IDLE
        # ----------------------------------------------------
        if fase == "IDLE":
            if conveyor_aktif:
                jaga_kecepatan_conveyor()

            if warna != "TIDAK TERDETEKSI":
                jumlah_frame_kosong = 0

                if siap_mendeteksi:
                    riwayat_warna.append(warna)

                    if (
                        len(riwayat_warna) == FRAME_STABIL
                        and len(set(riwayat_warna)) == 1
                    ):
                        warna_final = riwayat_warna[-1]
                        warna_terakhir_diproses = warna_final
                        simpan_data(warna_final, pixel)
                        siap_mendeteksi = False
                        riwayat_warna.clear()

                        # Semua warna yang tervalidasi menjalani urutan
                        # yang sama: delay, conveyor stop, lalu spawning.
                        print(f"\\n[EVENT] BALOK {warna_final} TERDETEKSI")
                        status = f"{warna_final} TERDETEKSI - DELAY"
                        fase = "DELAY"
                        waktu_akhir_fase = (
                            time.monotonic() + DELAY_SEBELUM_STOP
                        )
            else:
                riwayat_warna.clear()
                jumlah_frame_kosong += 1

                if jumlah_frame_kosong >= FRAME_KOSONG:
                    if not siap_mendeteksi:
                        print("[INFO] Balok meninggalkan area vision.")
                    siap_mendeteksi = True
                    status = "MENUNGGU BALOK"

        # ----------------------------------------------------
        # C. SELESAIKAN DELAY TANPA MEMBEKUKAN VISUAL
        # ----------------------------------------------------
        if fase == "DELAY" and sekarang >= waktu_akhir_fase:
            print("[EVENT] Delay selesai. Conveyor STOP.")
            hentikan_conveyor()
            conveyor_aktif = False
            fase = "STOP"
            status = "CONVEYOR STOP"
            waktu_akhir_fase = (
                time.monotonic() + DURASI_CONVEYOR_STOP
            )

        # ----------------------------------------------------
        # D. SELESAIKAN WAKTU STOP TANPA MEMBEKUKAN VISUAL
        # ----------------------------------------------------
        if fase == "STOP" and sekarang >= waktu_akhir_fase:
            # Jalankan urutan motor dan suction yang sudah dikonfigurasi.
            sorting_berhasil = gerakan_dobot(warna_terakhir_diproses)

            # Balok baru hanya dibuat jika balok sebelumnya berhasil diambil
            # dan disortir. Jika gagal, hentikan sistem untuk mencegah
            # balok berikutnya menumpuk di area kerja.
            if sorting_berhasil:
                try:
                    spawn_balok_acak()
                except Exception as e:
                    print(f"[ERROR] Gagal spawning balok: {type(e).__name__}: {e}")
                    raise

                jalankan_conveyor()
                conveyor_aktif = True
                waktu_perintah_conveyor = time.monotonic()
                fase = "IDLE"
                status = "CONVEYOR RUN"
            else:
                hentikan_conveyor()
                conveyor_aktif = False
                status = "GAGAL AMBIL - SISTEM BERHENTI"
                print("[STOP] Periksa posisi balok dan suction cup sebelum menjalankan ulang.")
                break

        # ----------------------------------------------------
        # E. TAMPILAN LIVE
        # ----------------------------------------------------
        sisa_waktu = 0.0
        if fase in ("DELAY", "STOP"):
            sisa_waktu = max(0.0, waktu_akhir_fase - time.monotonic())

        gambar_panel(
            frame=frame,
            warna=warna,
            pixel=pixel,
            status=status,
            fase=fase,
            sisa_waktu=sisa_waktu,
            fps=fps,
            conveyor_aktif=conveyor_aktif
        )

        # Q untuk keluar; Ctrl+C ditangani KeyboardInterrupt.
        tombol = cv2.waitKey(1) & 0xFF
        if tombol == ord("q"):
            print("\n[INFO] Tombol Q ditekan. Menghentikan sistem.")
            break

        # Jeda kecil untuk mengurangi penggunaan CPU; bukan delay proses.
        time.sleep(0.005)


except KeyboardInterrupt:
    print("\n[INFO] Ctrl+C diterima. Menghentikan seluruh sistem...")


except Exception as e:
    print(f"\n[ERROR] {type(e).__name__}: {e}")


finally:
    print("\n" + "=" * 55)
    print("PROSES SHUTDOWN")
    print("=" * 55)

    # 1. Kirim perintah conveyor berhenti terlebih dahulu.
    try:
        hentikan_conveyor()
        conveyor_aktif = False
    except Exception as e:
        print(f"[WARNING] Tidak dapat menghentikan conveyor: {e}")

    # 2. Tutup semua jendela OpenCV.
    try:
        cv2.destroyAllWindows()
        cv2.waitKey(1)
    except Exception:
        pass

    # 3. Simpan CSV meskipun program dihentikan dengan Ctrl+C.
    try:
        with open(
            FILE_CSV,
            "w",
            newline="",
            encoding="utf-8"
        ) as file:
            kolom = ["Nomor", "Waktu", "Warna", "Piksel"]
            writer = csv.DictWriter(file, fieldnames=kolom)
            writer.writeheader()
            writer.writerows(data_deteksi)

        print(f"[OK] Data CSV tersimpan: {os.path.abspath(FILE_CSV)}")
    except Exception as e:
        print(f"[WARNING] Gagal menyimpan CSV: {e}")

    # 4. Hentikan simulasi CoppeliaSim juga.
    #    Ini sengaja dilakukan walaupun simulasi sudah berjalan sebelum
    #    program Python dimulai, sesuai permintaan penghentian total.
    try:
        keadaan = sim.getSimulationState()
        if keadaan != sim.simulation_stopped:
            print("[INFO] Menghentikan simulasi CoppeliaSim...")
            sim.stopSimulation()

            batas_tunggu = time.monotonic() + 5.0
            while (
                sim.getSimulationState() != sim.simulation_stopped
                and time.monotonic() < batas_tunggu
            ):
                time.sleep(0.05)

        if sim.getSimulationState() == sim.simulation_stopped:
            print("[OK] Simulasi CoppeliaSim berhenti.")
        else:
            print("[WARNING] CoppeliaSim belum mengonfirmasi status berhenti.")
    except Exception as e:
        print(f"[WARNING] Tidak dapat menghentikan simulasi CoppeliaSim: {e}")

    print(f"[INFO] Total objek tercatat: {len(data_deteksi)}")
    print("[INFO] Program selesai.")