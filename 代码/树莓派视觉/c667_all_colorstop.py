"""Run ground ring_v2 recognition with the existing three-frame tray service.

On Pi, use the complete independent snapshot. In the repository, reuse unchanged
files from backups/vision_raw10_direct_compute; only recognition/stop overrides
are stored in vision_c667_colorstop_groundv2. No camera/UART/timing configuration
is changed by this launcher.
"""
from pathlib import Path
import runpy
import sys

root = Path(__file__).resolve().parent
snapshot = root / 'vision_c667_colorstop_groundv2'
base = root / 'backups/vision_raw10_direct_compute'
# The complete Pi snapshot has its original configs; GitHub reuses existing ones.
resources = snapshot if (snapshot / 'raw_config.json').is_file() else base
entry = snapshot / 'route2_top_center.py'
if not entry.is_file():
    entry = base / 'route2_top_center.py'
if base.is_dir():
    sys.path.insert(0, str(base))
sys.path.insert(0, str(snapshot))
sys.argv = [str(entry), '--surface', 'ground', '--raw-config', str(resources / 'raw_config.json'),
            '--ring-metric', str(resources / 'ring_metric_20261129_camera2.json')]
print('Running C6.67 ground ring_v2 + tray three-frame color_stop', flush=True)
runpy.run_path(str(entry), run_name='__main__')
