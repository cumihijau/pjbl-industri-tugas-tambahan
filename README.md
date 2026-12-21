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

### 1. Persiapan Awal
1. Masuk ke folder proyek dan instal dependensi Python:
   ```powershell
   cd D:\sim-project
   pip install -r requirements.txt
   ```
2. Buka **CoppeliaSim EDU 4.10.0** (pastikan ZMQ Remote API aktif di `127.0.0.1:23000`).

---

### 2. Menjalankan Simulasi Python & MATLAB/Simulink per Soal

#### Soal 1 — Pick and Place (Dobot Magician)
- **Scene CoppeliaSim:** buka `scenes/soal1/soal1_scene.ttt`
- **Jalankan Python:**
  ```powershell
  python mainsoal1.py
  ```
- **Jalankan MATLAB/Simulink:**
  Buka MATLAB di `D:\sim-project\matlab`, lalu jalankan:
  ```matlab
  run('dobot_servo_simulink.m')
  run('generate_report_plots.m')
  ```

#### Soal 2 — Obstacle Avoidance (Pioneer P3DX, APF + Bug2)
- **Scene CoppeliaSim:** buka `scenes/soal2/soal2_scene.ttt`
- **Jalankan Python:**
  ```powershell
  python mainsoal2.py
  # Benchmark 10 skenario:
  python src\soal2\stage7_benchmark.py
  ```
- **Jalankan MATLAB/Simulink:**
  Buka MATLAB di `D:\sim-project\matlab\soal2`, lalu jalankan:
  ```matlab
  run('p3dx_unicycle_simulink.m')
  run('plot_tahap7.m')
  ```

#### Soal 3 — Sorting Robot (Dobot + Conveyor + Vision Sensor)
- **Scene CoppeliaSim:** buka `scenes/soal3/tugas3.ttt`
- **Jalankan Python:**
  ```powershell
  python mainsoal3.py
  ```
- **Jalankan MATLAB/Simulink:**
  Buka MATLAB di `D:\sim-project\matlab\soal3`, lalu jalankan:
  ```matlab
  run('build_and_run_soal3.m')
  ```

#### Soal 4 — Robot Pengambil Sampah (KUKA youBot)
- **Scene CoppeliaSim:** buka `scenes/soal4/soal4_trash_collector.ttt`
- **Jalankan Python:**
  ```powershell
  python mainsoal4.py --route 2opt
  # Opsi lain: --route nn | --holonomic-test | --self-test
  ```
- **Jalankan MATLAB/Simulink:**
  Buka MATLAB di `D:\sim-project\matlab\soal4`, lalu jalankan:
  ```matlab
  run('build_and_run_soal4.m')
  ```

