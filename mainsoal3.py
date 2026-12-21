"""Entry-point Soal 3 (Sorting Robot) -> menjalankan src/soal3/program_komplit.py."""

import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src" / "soal3"))

if __name__ == "__main__":
    runpy.run_path(str(ROOT / "src" / "soal3" / "program_komplit.py"), run_name="__main__")
