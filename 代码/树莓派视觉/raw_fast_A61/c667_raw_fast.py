"""Launch the complete vision snapshot before rotating RAW pre-recognition."""
from pathlib import Path
import runpy
import sys


backup = Path(__file__).resolve().parent / "backups/vision_c667_raw_fast"
entry = backup / "route2_top_center.py"
sys.path.insert(0, str(backup))
sys.argv = [str(entry), "--surface", "ground", "--raw-config", str(backup / "raw_config.json"),
            "--ring-metric", str(backup / "ring_metric_20261129_camera2.json")]
print("Running raw_fast A61: FULL VIEW, capture-history motion gate, any stopped colour can align, stricter pickup gate; QR camera sleep/resume retained", flush=True)
runpy.run_path(str(entry), run_name="__main__")
