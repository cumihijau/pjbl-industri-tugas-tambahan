# Aturan proyek: PjBL Semester 5, Proyek 3 Robot Industri
Windows, CoppeliaSim EDU 4.10.0, MATLAB/Simulink R2025a, Python + numpy + ZMQ Remote API.
Folder kerja: D:\sim-project. Jawab singkat dalam bahasa Indonesia.
Soal kelompok:2. Kerjakan hanya soal ini sampai aku bilang pindah . Detail ada di docs/soal.pdf, baca hanya bagian soal ini.

## Ketentuan tugas (tidak boleh dilanggar)
- Kinematika, trajektori, dan navigasi ditulis sendiri.
- DILARANG simIK, simOMPL, Robotics System Toolbox, atau pustaka robotika siap pakai.
- Hanya satu kelas Python `Robot` yang boleh memanggil simulator (teach pendant MP3).
- Dimensi robot dan batas sendi dibaca dari scene, tidak diketik manual.
- Robot berjalan tanpa intervensi manusia.
- Setiap percobaan dicatat ke log CSV, termasuk yang gagal.
- Program kendali di Python. MATLAB/Simulink untuk pemodelan dan penalaan.
- MCP hanya untuk inspeksi dan uji; program tugas tidak bergantung pada MCP.

## Cara kerja
- Satu tahap "Yang harus dilakukan" per sesi, berurutan.
- Sebelum coding: rencana maksimal 5 poin, tunggu persetujuanku.
- Nama objek, parameter, atau satuan belum pasti: cek scene atau tanya.
- Kalau ada kode modul kuliah di referensi/, ikuti strukturnya.

## Aku harus paham (ada wawancara individu)
- Tiap rumus: tunjukkan turunan singkat dan arti variabelnya.
- Tiap algoritma: jelaskan alurnya dengan bahasa sederhana.

## Selesai berarti sudah diuji
- Python: jalankan script, tampilkan hasil uji.
- MATLAB: check_matlab_code, lalu run_matlab_file.
- Lengan: fk(ik(p)) = p, dan selisih FK vs simulator <= 1 mm.
- Bandingkan hasil dengan target soal dan tampilkan angkanya.

## Batasan
- Ubah hanya bagian yang perlu.
- Tanya dulu sebelum menghapus, menimpa, menginstal, commit, atau push.
- Jangan mengubah target, data log, atau scene supaya terlihat berhasil.
- Gagal 2 kali dengan error sama: berhenti dan jelaskan.

## Target (pakai hanya target soal aktif)
- Soal 1 Pick and Place: >= 30 siklus, berhasil >= 95%, galat balok <= 5 mm, waktu siklus turun setelah optimasi.
- Soal 2 Obstacle Avoidance: tuntas >= 8/10 skenario, 0 tabrakan, wajib lolos jalan buntu, bandingkan 2 algoritma/parameter.
- Soal 3 Sorting: akurasi warna >= 98%, sortir >= 95%, terlewat <= 5%, 5 menit tanpa intervensi.
- Soal 4 Pengambil Sampah: terbuang >= 80%, ambil sekali coba >= 75%, 0 tabrakan, uji >= 10 sesi.

## Struktur folder
src/ (Python, kelas Robot), matlab/, scenes/, logs/, docs/, referensi/
