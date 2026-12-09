"""Compare no-op waits with a pristine C6.61 control using the SAME new speeds.

Both binaries run only the deterministic host model, never physical hardware.
The control uses the backup's route2.c/servo.c and current headers/other modules.
"""
from pathlib import Path
import argparse
import hashlib
import json
import subprocess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', required=True, type=Path,
                        help='Pristine backed-up F407_Competition directory')
    args = parser.parse_args()
    project = Path(__file__).resolve().parents[1]
    sources = ['app_console', 'arm_bench', 'arm_units', 'competition', 'emm_bus',
               'mission', 'motor_bench', 'qr_bridge', 'route_library', 'route_scene',
               'route2', 'servo']
    rows = {}
    for label in ('speed_only_control', 'optimized'):
        binary = project / 'Tests' / 'host' / f'measure_C6_62_{label}.exe'
        inputs = [str((args.baseline if label=='speed_only_control' and name in
                       ('route2', 'servo') else project) / 'Core' / 'Src' / (name+'.c'))
                  for name in sources]
        subprocess.run(['gcc', '-std=c11', '-O0', '-Wall', '-Wextra', '-Werror',
                        '-ITests/host/include', '-ICore/Inc', 'Tests/host/measure_C6_62.c',
                        'Tests/host/servo_hal_stub.c', *inputs, '-o', str(binary)],
                       cwd=project, check=True)
        result = subprocess.check_output([str(binary)], cwd=project, text=True)
        rows[label] = [list(map(int, line.split()[1:])) for line in result.splitlines()
                       if line.startswith('METRIC ')]
    assert len(rows['optimized']) == len(rows['speed_only_control']) == 4
    cases = []
    for name, before, after in zip(('ground', 'raw', 'ring', 'stack'),
                                   rows['speed_only_control'], rows['optimized']):
        assert before[0] == after[0] and before[2:] == after[2:]
        saved = before[1]-after[1]
        assert saved >= (600 if name in ('ground', 'raw') else 900)
        cases.append(dict(kind=name, control_ms=before[1], optimized_ms=after[1],
                          software_wait_saved_ms=saved, vision_requests=after[2],
                          motor_frames=after[3], frame_signature=after[4]))
        print(f'PASS {name}: software waits saved {saved}ms; same requests and motor frames')
    report = dict(description='Deterministic host model, same new speeds, already '
                  'open claw, slot2 already selected, zero visual error. Not real-world timing.',
                  control_sources={name: hashlib.sha256((args.baseline/'Core'/'Src'/name)
                                  .read_bytes()).hexdigest() for name in ('route2.c','servo.c')},
                  cases=cases)
    (project/'Tests'/'host'/'C6_62_wait_comparison.json').write_text(
        json.dumps(report, indent=2, ensure_ascii=False)+'\n', encoding='utf-8')


if __name__ == '__main__':
    main()
