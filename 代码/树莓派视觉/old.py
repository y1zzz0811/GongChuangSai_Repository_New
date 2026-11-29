"""Launch the complete vision snapshot before rotating RAW pre-recognition."""
from pathlib import Path
import runpy
import sys


backup = Path(__file__).resolve().parent / "backups/vision_before_rotating_raw_20261129"
entry = backup / "route2_top_center.py"
sys.path.insert(0, str(backup))
sys.argv = [str(entry), "--surface", "ground", "--raw-config", str(backup / "raw_config.json"),
            "--ring-metric", str(backup / "ring_metric_20261129_camera2.json")]
print("Running pre-rotation code with 2026-11-29 calibration; gripper zero is (424, 282)", flush=True)
runpy.run_path(str(entry), run_name="__main__")
