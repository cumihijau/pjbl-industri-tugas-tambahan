# Perbandingan Geometri Dobot: Soal 1 vs Soal 3

## 1. Soal 1 (`src/kinematics.py` + `soal1_scene.ttt`)
- **Parameter yang dibaca dari scene (`DobotGeometry`):**
  - `r_shoulder`, `z_shoulder`
  - `L2 = 0.135 m`, `L3 = 0.147 m`
  - `tool_offset_r`, `tool_offset_z`
  - `joint_limits_deg`: `motor1 [-90, 90]`, `motor2 [0, 85]`, `motor3 [-10, 75]`, `motor4 [-90, 90]`
- **Frame referensi:** Frame tegak (sumbu Z ke atas).

## 2. Soal 3 (`Dobot Magician.ttm` di `soal3_sorting.ttt`)
- **Posisi lokal sendi terhadap `/Dobot` (dengan orientasi model `Alpha = -90°`):**
  - `/Dobot/motor1`: `[0.0242, -0.0000, -0.0000]` m
  - `/Dobot/motor2`: `[0.1050,  0.0229,  0.0273]` m
  - `/Dobot/motor3`: `[0.1050, -0.0197, -0.0235]` m
  - `/Dobot/motor4`: `[0.2014,  0.1742, -0.1462]` m
  - `/Dobot/suctionCup/suctionCup_link2`: `[0.1615, 0.1753, -0.1470]` m
- **Dampak:** Karena frame lokal `/Dobot` berotasi `Alpha = -90°`, pembacaan `p2[2]` langsung sebagai `z_base` dan `||p3 - p2||` langsung sebagai `L2` menghasilkan nilai keliru (`z_base = 0.0000 m`, `L2 = 0.0663 m`, `L3 = 0.2426 m`).
- **Solusi:** Ukur posisi sendi di **frame dunia (`-1`)** lalu transformasikan ke frame tegak yang berpusat di `/Dobot` (atau gunakan langsung `src/kinematics.py` dengan pengukuran di frame dunia).
