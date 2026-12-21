"""Entry-point Soal 4 (Trash Collector) -> menjalankan src/soal4/mainsoal4.py."""

import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src" / "soal4"))

if __name__ == "__main__":
    runpy.run_path(str(ROOT / "src" / "soal4" / "mainsoal4.py"), run_name="__main__")
