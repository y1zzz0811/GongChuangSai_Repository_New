"""Read the compiled firmware route library; check nominal 300mm body swept geometry.
No UART access. Uses gcc and the standard library; --render additionally uses PIL.
"""
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / 'Docs'


def polygon(x, y, heading):
    angle = math.radians(heading)
    f = (-math.sin(angle), math.cos(angle))
    r = (-math.cos(angle), -math.sin(angle))
    return [(x + a*f[0] + b*r[0], y + a*f[1] + b*r[1])
            for a, b in [(-150, -150), (150, -150), (150, 150), (-150, 150)]]


def overlaps(a, b):
    for shape in (a, b):
        for p, q in zip(shape, shape[1:] + shape[:1]):
            axis = (p[1]-q[1], q[0]-p[0])
            pa = [x*axis[0] + y*axis[1] for x, y in a]
            pb = [x*axis[0] + y*axis[1] for x, y in b]
            if max(pa) <= min(pb) + 1e-7 or max(pb) <= min(pa) + 1e-7:
                return False
    return True


def rectangle(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def check():
    # Read real compiled library defaults/segment composition.
    binary = str(ROOT / 'Tests' / 'host' / 'dump_route_geometry.exe')
    subprocess.run(['gcc', '-std=c11', '-ffunction-sections', '-fdata-sections',
                    '-ITests/host/include', '-ICore/Inc', 'Tools/DumpRoute.c',
                    'Core/Src/route_library.c', '-Wl,--gc-sections', '-o', binary],
                   cwd=ROOT, check=True)
    source = subprocess.check_output([binary], text=True)
    steps = [(int(v), a) for v, a in (line.split() for line in source.splitlines())]
    assert len(steps) == 24
    obstacles = [rectangle(x, y, x+450, y+450) for x in (550, 1400) for y in (550, 1400)]
    work_zones = [rectangle(0, 910, 150, 1490), rectangle(910, 2250, 1490, 2400),
                  rectangle(1050, 0, 1350, 80)]
    expected = {'SCAN': (2125, 1350, 0), 'RAW_STOP': (1200, 315, 0),
                'ROUGH_STOP': (1200, 2025, 180), 'TEMP_STOP': (385, 1200, 270)}
    x, y, heading = 2250., 150., 0.
    distance = rotation = samples = 0
    records = []

    def verify(px, py, yaw):
        nonlocal samples
        body = polygon(px, py, yaw)
        assert all(-1e-7 <= a <= 2400+1e-7 and -1e-7 <= b <= 2400+1e-7 for a, b in body), (px, py, yaw, 'field')
        assert not any(overlaps(body, o) for o in obstacles), (px, py, yaw, 'yellow obstacle')
        assert not any(overlaps(body, o) for o in work_zones), (px, py, yaw, 'white work zone')
        samples += 1

    verify(x, y, heading)
    for index, (amount, action) in enumerate(steps):
        start = (x, y, heading)
        if action in expected:
            assert all(abs(a-b) < 1e-6 for a, b in zip(start, expected[action])), (action, start)
        elif action.startswith('TURN_'):
            delta = amount if action == 'TURN_RIGHT' else -amount
            for k in range(1, amount+1):
                verify(x, y, heading + delta*k/amount)
            heading = (heading + delta) % 360
            rotation += amount
        else:
            assert 10 <= amount <= 3000
            angle = math.radians(heading)
            f = (-math.sin(angle), math.cos(angle))
            left = (math.cos(angle), math.sin(angle))
            dx, dy = {'FORWARD': f, 'BACKWARD': (-f[0], -f[1]),
                      'LEFT': left, 'RIGHT': (-left[0], -left[1])}[action]
            count = math.ceil(amount/5)
            for k in range(1, count+1):
                verify(x + dx*amount*k/count, y + dy*amount*k/count, heading)
            x += dx*amount
            y += dy*amount
            distance += amount
        records.append(dict(stage=index+1, action=action, value=amount,
                            start=list(start), end=[round(x, 6), round(y, 6), heading]))
    assert abs(x-2250) < 1e-6 and abs(y-150) < 1e-6 and heading == 180
    report = dict(firmware='C6.67-A16', body_mm=[300, 300], camera_forward_offset_mm=0,
                  stages=records, translation_mm=distance, rotation_deg=rotation,
                  end_pose=[2250, 150, 180], checked_poses=samples,
                  corner_radius_mm=150*math.sqrt(2),
                  turn_to_work_boundary_mm=min(2250-expected['ROUGH_STOP'][1],expected['TEMP_STOP'][0]-150)-150*math.sqrt(2),
                  nominal_translation_s_at_10rpm=distance/(math.pi*80*10/60),
                  limitations='Nominal map/body only; no wheel-slip, floor-localization or tracking-error allowance.')
    (DOCS / 'route1_geometry_report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    return report


def render(report):
    from PIL import Image, ImageDraw, ImageFont
    im = Image.new('RGB', (1160, 1210), 'white')
    d = ImageDraw.Draw(im)
    font_path = 'C:/Windows/Fonts/msyh.ttc'
    font = ImageFont.truetype(font_path, 21)
    small = ImageFont.truetype(font_path, 17)
    title = ImageFont.truetype(font_path, 28)
    scale, ox, oy = .37, 80, 130
    def p(v): return round(ox+v[0]*scale), round(oy+v[1]*scale)
    def box(a, b, fill, outline=None): d.rectangle([p(a), p(b)], fill=fill, outline=outline, width=2)
    def label(x, y, text, size=font):
        bounds = d.textbbox((x, y), text, font=size)
        d.rectangle((bounds[0]-3, bounds[1]-2, bounds[2]+3, bounds[3]+2), fill='white')
        d.text((x, y), text, font=size, fill='#243144')
    def line(a, b, color):
        a, b = p(a), p(b)
        d.line([a, b], fill=color, width=4)
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        if length < 20: return
        dx, dy = dx/length, dy/length
        mx, my = (a[0]+b[0])/2, (a[1]+b[1])/2
        d.polygon([(mx+8*dx, my+8*dy), (mx-7*dx-5*dy, my-7*dy+5*dx),
                   (mx-7*dx+5*dy, my-7*dy-5*dx)], fill=color)
    d.text((80, 28), '路线1 · C6.67-A16 规划几何', font=title, fill='#14243b')
    d.text((80, 76), '初始车头↓；扫码相机移至车尾，实际视野需现场核对。', font=font, fill='#455263')
    box((0, 0), (2400, 2400), '#e7e9ed', '#48586b')
    for x in (550, 1400):
        for y in (550, 1400): box((x, y), (x+450, y+450), '#fff4cf', '#dfd2a5')
    for a, b in [((0, 910), (150, 1490)), ((910, 2250), (1490, 2400)), ((1050, 0), (1350, 80))]: box(a, b, 'white')
    box((2100, 0), (2400, 300), '#d3e4ff', '#3563b7')
    box((2100, 2100), (2400, 2400), '#d3e4ff', '#3563b7')
    color = '#c63b35'
    for entry in report['stages']:
        if entry['action'] == 'SCAN': color = '#d07a17'
        if entry['action'] == 'ROUGH_STOP': color = '#326ac4'
        if entry['action'] == 'TEMP_STOP': color = '#328568'
        if entry['action'] in ('FORWARD', 'BACKWARD', 'LEFT', 'RIGHT'):
            line(entry['start'], entry['end'], color)
    for entry in report['stages']:
        if entry['action'].startswith('TURN_'):
            cx, cy = p(entry['start'])
            d.polygon([(cx,cy-6),(cx+6,cy),(cx,cy+6),(cx-6,cy)],fill='white',outline='#354d62')
    stations = [('A 启停1', (2250,150,0), (790,154)),
                ('B 扫码', expected_pose(report, 'SCAN'), (990,555)),
                ('C 原料 (1200,315)', expected_pose(report,'RAW_STOP'), (480,265)),
                ('D 粗加工 (1200,2025)', expected_pose(report,'ROUGH_STOP'), (480,917)),
                ('E 暂存 (385,1200)', expected_pose(report,'TEMP_STOP'), (165,612))]
    for text, pose, at in stations:
        outline = [p(v) for v in polygon(*pose)]
        d.line(outline+[outline[0]], fill='#77879d', width=2)
        cx, cy = p(pose)
        d.ellipse((cx-5,cy-5,cx+5,cy+5), fill='#17283e')
        label(*at, text)
    label(990,590,'(2125,1350)',small)
    label(85,550,'暂存区',small)
    label(485,138,'原料区',small)
    label(470,990,'粗加工区',small)
    for x in (0,550,1000,1400,1850,2400): d.text((p((x,0))[0]-15,1030),str(x),font=small,fill='#6c7683')
    for x,text,color in [(80,'红：启停→扫码','#c63b35'),(340,'橙：原料→粗加工','#d07a17'),(655,'蓝：前往暂存','#326ac4'),(920,'绿：返回','#328568')]:
        d.text((x,1080),text,font=small,fill=color)
    d.text((80,1120),'灰色方框：300×300mm车体；原料摆料后发 next，粗加工与暂存自动抓放。',font=font,fill='#455263')
    d.text((80,1152),'菱形为转向点。暂存前在左侧车道转向，再保持车头朝右行驶到 E。',font=font,fill='#455263')
    im.save(DOCS / '路线1_C6.png')


def expected_pose(report, action):
    return next(s['start'] for s in report['stages'] if s['action']==action)


if __name__ == '__main__':
    result = check()
    if '--render' in sys.argv: render(result)
    print(f"PASS route1 geometry: {len(result['stages'])} stages; {result['translation_mm']}mm; "
          f"{result['checked_poses']} sampled poses; end={result['end_pose']}; "
          f"turn/work-boundary margin={result['turn_to_work_boundary_mm']:.1f}mm")
