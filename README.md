# PjBL Semester 5 — Proyek 3: Robot Industri

Simulasi dan kendali robot industri menggunakan **CoppeliaSim EDU 4.10.0**, **Python (ZMQ Remote API)**, dan **MATLAB/Simulink R2025a**.

## Prasyarat
- **CoppeliaSim EDU 4.10.0** (jalankan dengan ZMQ Remote API aktif di `127.0.0.1:23000`)
- **Python 3.10+**
- **MATLAB / Simulink R2025a** (untuk pemodelan, simulasi, dan pembuatan grafik)

## Instalasi
```powershell
pip install -r requirements.txt
```

## Struktur Folder
```text
pjbl-robot-industri/
├── mainsoal1.py              # Entry-point Soal 1 (Pick & Place)
├── mainsoal2.py              # Entry-point Soal 2 (Obstacle Avoidance)
├── mainsoal3.py              # Entry-point Soal 3 (Sorting Robot)
├── mainsoal4.py              # Entry-point Soal 4 (Pengambil Sampah)
├── requirements.txt          # Daftar dependensi Python
├── src/
│   ├── soal1/                # Kinematika, trajektori, state machine Dobot
│   ├── soal2/                # Persepsi sonar, navigasi APF + Bug2 Pioneer P3DX
│   ├── soal3/                # Sistem sortir warna & konveyor Dobot
│   └── soal4/                # Kinematika mecanum & 5-DOF arm KUKA youBot
├── scenes/
│   ├── soal1/soal1_scene.ttt
│   ├── soal2/soal2_scene.ttt
│   ├── soal3/tugas3.ttt
│   └── soal4/soal4_trash_collector.ttt
├── matlab/
│   ├── dobot_servo_model.slx # Model Simulink Soal 1
│   ├── soal2/                # Model Simulink & skrip plot Soal 2
│   ├── soal3/                # Model Simulink & analisis throughput Soal 3
│   └── soal4/                # Model Simulink holonomik Soal 4
└── logs/
    ├── soal1/                # Log CSV & grafik Soal 1
    ├── soal2/                # Log CSV & grafik Soal 2
    ├── soal3/                # Log CSV, confusion matrix & grafik Soal 3
    └── soal4/                # Log KPI & grafik Soal 4
```

## Cara Menjalankan
1. Buka **CoppeliaSim EDU** dan load scene sesuai soal yang ingin dijalankan (pastikan simulasi dalam keadaan berhenti atau sesuai petunjuk skrip).
2. Jalankan dari folder root proyek:

```powershell
# Soal 1 — Pick and Place (Dobot Magician)
python mainsoal1.py

# Soal 2 — Obstacle Avoidance (Pioneer P3DX, APF + Bug2)
python mainsoal2.py

# Soal 3 — Sorting Robot (Dobot + Conveyor + Vision Sensor)
python mainsoal3.py

# Soal 4 — Robot Pengambil Sampah (KUKA youBot)
python mainsoal4.py --route 2opt
```
