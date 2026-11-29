"""Preview the pre-tracking ground detector without UART."""
from pathlib import Path
import runpy
import sys

root = Path(__file__).resolve().parent
backup = root / "backups/vision_before_rotating_raw_20261129"
entry = backup / "raw_pickup_axis_vision.py"
sys.path.insert(0, str(backup))
sys.argv = [str(entry), "--device", "/dev/video2", "--surface", "ground", "--face-fallback",
            "--calibration", str(root / "ring_metric_20261129_camera2.json")]
print("Camera 2 /dev/video2; ground preview; no UART; 2026-11-29 calibration", flush=True)
runpy.run_path(str(entry), run_name="__main__")
