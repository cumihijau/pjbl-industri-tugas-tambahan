"""Entry-point Soal 2 (Obstacle Avoidance) -> menjalankan src/soal2/stage5_deadend.py."""

import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src" / "soal2"))

if __name__ == "__main__":
    runpy.run_path(str(ROOT / "src" / "soal2" / "stage5_deadend.py"), run_name="__main__")
