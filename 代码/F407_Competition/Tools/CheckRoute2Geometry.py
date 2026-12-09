"""Check compiled route2 legs and six ring poses; no UART or hardware access."""
import json
import math
from pathlib import Path
import subprocess
import sys
from CheckRoute1Geometry import polygon, overlaps, rectangle

ROOT = Path(__file__).resolve().parents[1]


def check():
    route = 3 if '--route3' in sys.argv else 2
    home_y = 2250 if route==3 else 150
    binary = ROOT / 'Tests/host/dump_route_geometry.exe'
    subprocess.run(['gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
                    '-ITests/host/include', '-ICore/Inc', 'Tools/DumpRoute.c',
                    'Core/Src/route_library.c', '-o', str(binary)], cwd=ROOT, check=True)
    source = subprocess.check_output([str(binary), f'route{route}'], text=True)
    yellow = [rectangle(x, y, x+450, y+450)
              for x in (550, 1400) for y in (550, 1400)]
    # Inflate restricted work zones by the specified 20 mm design margin.
    white = [rectangle(x-20, y-20, xx+20, yy+20) for x, y, xx, yy in
             [(0, 910, 150, 1490), (910, 2250, 1490, 2400), (1050, 0, 1350, 80)]]
    expected = [(2125, 1350, 0), (1200, 250, 0), (1200, 2060, 180),
                (320, 1200, 270), (1200, 250, 0), (1200, 2060, 180),
                (320, 1200, 270), (2250, home_y, 180)]
    x, y, heading = 2250., float(home_y), 0.
    samples = distance = rotation = moves = 0
    violations = {}
    diagnostic = '--report-overlaps' in sys.argv
    ends, turns = [], []
    traces = [[[x, y]]]

    def verify(px, py, yaw, require_clearance=False):
        nonlocal samples
        body = polygon(px, py, yaw)
        conditions = [
            ('field boundary', all(-1e-7 <= a <= 2400+1e-7 and -1e-7 <= b <= 2400+1e-7 for a,b in body)),
            ('yellow zone', not any(overlaps(body,o) for o in yellow)),
            ('20 mm work-zone margin', not any(overlaps(body,o) for o in white)),
        ]
        for label,ok in conditions:
            if not ok:
                item=violations.setdefault(label,dict(count=0,first_pose=[round(px,3),round(py,3),round(yaw,3)]))
                item['count']+=1
                if require_clearance or not diagnostic: raise AssertionError((px,py,yaw,label))
        samples += 1

    verify(x, y, heading)
    for line in source.splitlines():
        amount, action = line.split()
        amount = int(amount)
        if action == 'LEG_END':
            pose = (round(x, 6), round(y, 6), heading)
            assert pose == expected[len(ends)], (len(ends), pose)
            ends.append(pose)
            traces.append([[x,y]])
            continue
        moves += 1
        if action.startswith('TURN_'):
            # Turning in the work pose is forbidden, including after batch 1.
            assert (round(x), round(y)) in [(2125, 1350), (2125, 315), (1200, 315), (1200, 1995), (320, 2060), (320, 2070), (320, 315)]
            turns.append((round(x), round(y), amount, action))
            new_turn = (round(x), round(y)) in {(2125,1350), (2125,315), (320,2060), (320,2070), (320,315)}
            delta = amount if action == 'TURN_RIGHT' else -amount
            for k in range(1, amount+1):
                verify(x, y, heading+delta*k/amount, require_clearance=new_turn)
            heading = (heading+delta) % 360
            rotation += amount
        else:
            assert 10 <= amount <= 3000
            angle = math.radians(heading)
            f, left = (-math.sin(angle), math.cos(angle)), (math.cos(angle), math.sin(angle))
            dx, dy = {'FORWARD': f, 'BACKWARD': (-f[0], -f[1]),
                      'LEFT': left, 'RIGHT': (-left[0], -left[1])}[action]
            for k in range(1, amount+1):
                verify(x+dx*k, y+dy*k, heading)
            x, y = x+dx*amount, y+dy*amount
            distance += amount
            traces[-1].append([round(x,6),round(y,6)])
    assert len(ends) == 8 and moves == 32 and distance == (14960 if route==3 else 15260) and rotation == 900
    # Tangential station moves; existing D/E corrections remain inside +/-150.
    targets = []
    for ring, along in [(3, 1050), (2, 1200), (1, 1350)]:
        targets += [dict(station='D', ring=ring, pose=[along, 2060, 180]),
                    dict(station='E', ring=ring, pose=[320, along, 270])]
    for target in targets:
        px, py, yaw = target['pose']
        verify(px, py, yaw)
    for offset in range(-150, 151):
        verify(1200+offset, 2060, 180)
        verify(320, 1200+offset, 270)
    report = dict(firmware='C6.67-A16', route=route, body_mm=[300, 300], work_zone_margin_mm=20,
                  turn_margin_mm=255-150*math.sqrt(2), main_moves=moves,
                  translation_mm=distance, rotation_deg=rotation,
                  leg_end_poses=ends, turns=turns, ring_poses=targets, checked_poses=samples,
                  leg_traces=traces[:-1], distance_compensation=[],
                  swept_envelope_passed=not violations, nominal_violations=violations,
                  raw_to_rough_main_mm=1680,rough_exit_mm=0,
                  limitations='The nominal envelope integrates the command distances. Actual overhang, slip, heading error and camera FOV require field verification.')
    (ROOT/f'Docs/route{route}_geometry_report.json').write_text(
        json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(f'PASS route{route} geometry: {samples} poses, {moves} main moves, {distance} mm, {rotation} deg; kinematic endpoints verified')
    if violations: print('WARNING nominal 300mm swept envelope overlaps mapped zones:', json.dumps(violations))
    return report


def render(report):
    from PIL import Image, ImageDraw, ImageFont
    image = Image.new('RGB', (1500, 1120), '#f4f6f8')
    d = ImageDraw.Draw(image)
    font_path = 'C:/Windows/Fonts/msyh.ttc'
    title = ImageFont.truetype(font_path, 31)
    heading = ImageFont.truetype(font_path, 23)
    text = ImageFont.truetype(font_path, 20)
    small = ImageFont.truetype(font_path, 17)
    route = report['route']
    run = report['leg_traces']
    home = tuple(run[0][0])
    d.text((32, 22), f'路线{route} / 原料至粗加工行走方案 · {report["firmware"]}', font=title, fill='#173750')
    d.text((34, 70), '车体中心坐标，单位 mm；原点左上，x 向右、y 向下；环号沿正方向均为 3 → 2 → 1。', font=text, fill='#4d6072')
    d.rounded_rectangle((25, 113, 870, 1095), 18, fill='white')
    ox, oy, k = 63, 154, .314

    def xy(x, y):
        return ox+x*k, oy+y*k

    def rect(x, y, xx, yy, **kwargs):
        d.rectangle((*xy(x, y), *xy(xx, yy)), **kwargs)

    def line(points, color, width=4, arrows=True):
        pts = [xy(x, y) for x, y in points]
        d.line(pts, fill=color, width=width, joint='curve')
        if arrows:
            for a, b in zip(pts, pts[1:]):
                dx, dy = b[0]-a[0], b[1]-a[1]
                length = math.hypot(dx, dy)
                if length < 27:
                    continue
                ux, uy = dx/length, dy/length
                x, y = (a[0]+b[0])/2, (a[1]+b[1])/2
                d.polygon([(x+7*ux, y+7*uy), (x-6*ux-4*uy, y-6*uy+4*ux),
                           (x-6*ux+4*uy, y-6*uy-4*ux)], fill=color)

    rect(0, 0, 2400, 2400, fill='#e8eceb', outline='#7a8e98', width=2)
    for x in (550, 1400):
        for y in (550, 1400):
            rect(x, y, x+450, y+450, fill='#fff2c9', outline='#d5c38a')
    for box in [(0, 910, 150, 1490), (910, 2250, 1490, 2400), (1050, 0, 1350, 80)]:
        rect(*box, fill='white', outline='#b1bdc1')
    rect(2100, 0, 2400, 300, fill='#d4e5ff')
    rect(2100, 2100, 2400, 2400, fill='#d4e5ff')
    for target in report['ring_poses']:
        ring = target['ring']
        x, y = ((2-ring)*150+1200, 2325) if target['station']=='D' else (75, (2-ring)*150+1200)
        px, py = xy(x, y)
        d.ellipse((px-12, py-12, px+12, py+12), fill='white', outline='#465c6a', width=2)
        d.text((px, py-1), str(ring), font=small, fill='#173750', anchor='mm')
        bx, by, _ = target['pose']
        px, py = xy(bx, by)
        d.ellipse((px-4, py-4, px+4, py+4), fill='#8557a3')
    for x, y in [(1200, 250), (1200, 2060), (320, 1200)]:
        rect(x-150, y-150, x+150, y+150, outline='#80aaa1', width=2)
    for i, color in [(0,'#2879b6'),(1,'#2879b6'),(2,'#28826a'),(3,'#28826a'),(4,'#8963aa'),(7,'#8963aa')]:
        line(run[i], color)
    for points in [run[1][-2:], run[2][-2:], run[3][-2:]]:
        line(points, '#d57425', 6, False)
    for x, y in sorted({(turn[0], turn[1]) for turn in report['turns']}):
        px, py = xy(x, y)
        d.polygon([(px, py-7), (px+7, py), (px, py+7), (px-7, py)], fill='white', outline='#354d62')
    for label, pos, labelpos in [('A', home, (2160,home[1]-70 if route==3 else home[1]+60)), ('B 扫码', (2125,1350), (1920,1330)),
                                 ('C', (1200, 250), (1265, 210)), ('D', (1200, 2060), (1250, 2070)),
                                 ('E', (320, 1200), (390, 1250))]:
        px, py = xy(*pos)
        d.ellipse((px-5, py-5, px+5, py+5), fill='#173750')
        d.text(xy(*labelpos), label, font=text, fill='#173750')
    d.text(xy(930, 85), '原料转盘', font=small, fill='#4d6072')
    d.text(xy(1510, 2290), '粗加工区', font=small, fill='#4d6072')
    d.text(xy(170, 1430), '暂存区', font=small, fill='#4d6072')
    d.text(xy(460, 2120), '下侧通行线 y=2060', font=small, fill='#28826a')
    d.text((63, 936), '蓝：出发 / 扫码 / 原料    绿：粗加工 / 暂存', font=text, fill='#173750')
    d.text((63, 973), f'紫：首批回原料；第二批回启停区{route-1}', font=text, fill='#8963aa')
    d.text((63, 1010), '橙：转向后靠近；菱形：独立转向点', font=text, fill='#d57425')
    d.text((63, 1047), '细框：300×300 mm名义车体；小紫点：侧环作业点', font=small, fill='#4d6072')

    def panel(top, bottom, caption, rows):
        d.rounded_rectangle((890, top, 1475, bottom), 18, fill='white')
        d.text((914, top+19), caption, font=heading, fill='#173750')
        for i, row in enumerate(rows):
            d.text((914, top+65+i*34), row, font=text, fill='#4d6072')

    panel(113, 397, '已写入的作业中心 / 车头', [
        'C 原料：(1200,250)，朝下', 'D 粗加工：(1200,2060)，朝上', 'E 暂存：(320,1200)，朝右',
        'C离站：前进65 mm，然后右转90°', '粗加工主段名义与下发均为1680 mm', '扫码至原料右移：名义与下发均为925 mm'])
    panel(413, 705, '独立转向 / 固定进出站', [
        '主段两端均右转90°；到D再后退65', 'D 沿 y=2060 直接横移 880 mm',
        '在 (320,2060) 右转90° 后驶向暂存', 'E 与 x=320 左侧车道对齐',
        '沿左侧车道长段后转向，连接 C 或回库', '禁止在D/E靠近后的作业点原地转向'])
    panel(721, 1095, '环位 / 名义边界与实测', [
        'D环3/2/1：x=1050 / 1200 / 1350', '                  y=2060，车头朝上',
        'E环3/2/1：y=1050 / 1200 / 1350', '                  x=320，车头朝右',
        'D 点按名义车体核对 20 mm 白区余量', '粗定位后继续使用RING / TOP / RAW',
        '实际外伸、滑移、视野和标定仍需实测', '行程端点与名义几何包络已核对'])
    output = ROOT.parents[2]/f'工创赛/路径说明/图片/路径{route}_粗定位方案.png'
    image.save(output)
    image.save(output.with_name(f'路径{route}_路线图.png'))
    print(output)


if __name__ == '__main__':
    result = check()
    if '--render' in sys.argv[1:]:
        render(result)
