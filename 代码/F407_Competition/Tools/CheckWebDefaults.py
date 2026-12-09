"""Compare compiled STM32 defaults with the paired web server and UI.

Uses a host C compiler to evaluate expressions in the real headers.
Only the explicit demo connection is used; no serial port is opened.
"""
import argparse
import importlib
import math
from pathlib import Path
import re
import subprocess
import sys
import tempfile


def main():
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--web-root', type=Path,
                        default=project.parents[2] / '工创赛' / 'CarDebugger')
    parser.add_argument('--compiler', default='gcc')
    args = parser.parse_args()
    web = args.web_root.resolve()
    sys.path.insert(0, str(web))
    server = importlib.import_module('server')
    motion = importlib.import_module('motion_model')
    html = (web / 'web' / 'index.html').read_text(encoding='utf-8')
    expressions, expected = {}, {}

    def check(key, expression, value):
        expressions[key], expected[key] = expression, value

    for parameter in server.ROUTE:
        check('route:' + parameter['name'], 'RP_' + parameter['name'].upper(),
              parameter['default'] * parameter['scale'])
    for key, macro in [('linear_rpm', 'CHASSIS_DEFAULT_LINEAR_RPM'),
                       ('turn_rpm', 'CHASSIS_DEFAULT_TURN_RPM'),
                       ('wheel_mm', 'CHASSIS_WHEEL_DIAMETER_MM'),
                       ('length_mm', 'CHASSIS_LENGTH_MM'),
                       ('width_mm', 'CHASSIS_WIDTH_MM'),
                       ('s1_speed', 'SERVO_S1_SPEED_DPS'),
                       ('s2_speed', 'SERVO_S2_SPEED_DPS'),
                       ('claw_open', 'SERVO_CLAW_OPEN_US'),
                       ('claw_close', 'SERVO_CLAW_CLOSE_US')]:
        check('settings:' + key, macro, motion.DEFAULT_SETTINGS[key])
    check('max_rpm:chassis', 'CHASSIS_MAX_RPM', server.CHASSIS_MAX_RPM)
    bridge = server.Bridge()
    client = 'offline-default-check'
    bridge.claim(client)
    bridge.connect(client, 'demo')
    for axis in ('5', '6', '7'):
        prefix = 'ARM_M' + axis
        check('rpm:' + axis, prefix + '_DEFAULT_RPM', motion.DEFAULT_SETTINGS['arm_rpm'][axis])
        check('max_rpm:' + axis, prefix + '_MAX_RPM', server.ARM_MAX_RPM[axis])
        for key, suffix, scale in [('pulses', '_CAL_PULSES', 1),
                                   ('travel', '_CAL_TRAVEL_MILLI', 1000),
                                   ('positive_dir', '_POS_DIR', 1)]:
            check('cal:' + axis + ':' + key, prefix + suffix,
                  bridge.demo_cal[axis][key] * scale)
    for index, value in enumerate(bridge.demo_tray, 1):
        check('tray:' + str(index), f'SERVO_TRAY_{index}_US', value)
    bridge.close()
    acceleration = re.search(r'M5 / M6 / M7 加速度档位 (\d+) / (\d+) / (\d+)', html)
    assert acceleration, 'Missing arm acceleration levels in firmware defaults'
    for axis, level in enumerate(acceleration.groups(), 5):
        check(f'm{axis}_acceleration', f'ARM_M{axis}_ACCELERATION', int(level))
    check('vision_m7_rpm', 'ARM_M7_VISION_RPM', 150)
    check('vision_chassis_fine', 'CHASSIS_VISION_FINE_RPM', 20)
    check('vision_chassis_coarse', 'CHASSIS_VISION_COARSE_RPM', 30)
    check('vision_chassis_threshold', 'CHASSIS_VISION_FINE_MM', 10)
    check('vision_forward_limit', 'CHASSIS_VISION_FORWARD_MAX_MM', 80)
    check('work_top_um', 'ROUTE_M6_WORK_TOP_UM', 158000)
    check('restore_clearance_um', 'ARM_RESTORE_CLEARANCE_UM', 10000)
    lines = ['#include <stdio.h>', '#include "arm_config.h"',
             '#include "servo_config.h"', '#include "route_config.h"',
             '#include "chassis_config.h"', 'int main(void) {']
    lines += [f'printf("{key}=%.12g\\n", (double)({expression}));'
              for key, expression in expressions.items()]
    lines += ['return 0;', '}']
    with tempfile.TemporaryDirectory(prefix='f407_defaults_') as folder:
        source = Path(folder) / 'defaults.c'
        binary = Path(folder) / 'defaults.exe'
        source.write_text('\n'.join(lines), encoding='utf-8')
        subprocess.run([args.compiler, '-std=c11', '-I' + str(project / 'Core' / 'Inc'),
                        str(source), '-o', str(binary)], check=True)
        output = subprocess.check_output([str(binary)], text=True)
    actual = dict(line.split('=', 1) for line in output.splitlines())
    for key, value in expected.items():
        if not math.isclose(float(actual[key]), value, rel_tol=0, abs_tol=1e-7):
            raise AssertionError(f'{key}: firmware={actual[key]}, web={value}')
    presets = (web / 'web' / 'presets.mjs').read_text(encoding='utf-8')
    ui_tray = list(map(int, re.search(r'const DEFAULT_PRESETS = \[([^]]+)\]', presets)[1].split(',')))
    assert ui_tray == bridge.demo_tray
    assert server.WEB_BUILD == re.search(r"export const WEB_BUILD = '([^']+)'", presets)[1]
    startup = (project / 'Core' / 'Src' / 'competition.c').read_text(encoding='utf-8')
    assert f'F407 Competition {server.TARGET_FIRMWARE}.' in startup
    assert f'小车调试工作台 · {server.TARGET_FIRMWARE}' in html
    assert '前后 ±2 mm' not in html
    assert '视觉M7：150 RPM，加速度档位50' in html
    print(f'PASS {len(expected)} compiled firmware/web defaults, UI tray presets, startup version and service build')


if __name__ == '__main__':
    main()
