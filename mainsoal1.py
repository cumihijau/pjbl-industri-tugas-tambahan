"""Entry-point Soal 1 (Pick and Place) -> menjalankan src/soal1/stage7_optimize.py."""

import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src" / "soal1"))

if __name__ == "__main__":
    runpy.run_path(str(ROOT / "src" / "soal1" / "stage7_optimize.py"), run_name="__main__")
