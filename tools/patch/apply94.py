# -*- coding: utf-8 -*-
"""apply94: R1 路线/任务点按用户新导出的地图更新
   - 左列 x: 350 -> 425 (6 个点)
   - s_r1_f 到点朝向: 按导出表填 90/0/180/90/0/180/90, 其余 999(自动)
   - s_r1_task: 第 14 号点(1200,400) 由任务点改回途经点
"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Nav.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
lines = raw.replace(b'\r\n', b'\n').decode('gbk').split('\n')

X = [2250, 2075, 2075, 2075, 1200, 1200, 425, 425, 425, 1200, 1200, 425, 425, 425, 1200, 2075, 2250]
F = [999, 999, 90, 999, 0, 180, 999, 90, 999, 0, 180, 999, 90, 999, 999, 999, 999]
T = [1, 0, 1, 0, 1, 1, 0, 1, 0, 1, 1, 0, 1, 0, 0, 0, 1]


def fmt(vals, per_line=14):
    out = []
    for i in range(0, len(vals), per_line):
        chunk = vals[i:i + per_line]
        out.append('   ' + ', '.join(str(v) for v in chunk) + (',' if i + per_line < len(vals) else ','))
    return out


def replace_body(lines, name, vals):
    # 找 static const ... name[ 之后的第一个 '{' 到 '};'
    i = None
    for k, l in enumerate(lines):
        if l.strip().startswith('static const') and (name + '[') in l:
            i = k
            break
    if i is None:
        raise SystemExit('array not found: ' + name)
    j = i
    while j < len(lines) and lines[j].strip() != '{':
        j += 1
    if j >= len(lines):
        raise SystemExit('open brace not found: ' + name)
    k = j + 1
    while k < len(lines) and '};' not in lines[k]:
        k += 1
    if k >= len(lines):
        raise SystemExit('close brace not found: ' + name)
    lines[j + 1:k] = fmt(vals)
    print('  %-12s -> %s' % (name, ','.join(str(v) for v in vals)))


replace_body(lines, 's_r1_x', X)
replace_body(lines, 's_r1_f', F)
replace_body(lines, 's_r1_task', T)

t = '\n'.join(lines)
open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Nav.c: R1 更新完成')
