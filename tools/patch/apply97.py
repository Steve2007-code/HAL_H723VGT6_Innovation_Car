# -*- coding: utf-8 -*-
"""apply97: R1 按新地图更新 (y 400->375, x 425->375)"""
import os
import re

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Nav.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
lines = raw.replace(b'\r\n', b'\n').decode('gbk').split('\n')

X = [2250, 2075, 2075, 2075, 1200, 1200, 375, 375, 375, 1200, 1200, 375, 375, 375, 1200, 2075, 2250]
Y = [150, 375, 1225, 2050, 2050, 375, 375, 1225, 2050, 2050, 375, 375, 1225, 375, 375, 375, 150]
F = [999, 999, 90, 999, 0, 180, 999, 90, 999, 0, 180, 999, 90, 999, 999, 999, 90]
T = [1, 0, 1, 0, 1, 1, 0, 1, 0, 1, 1, 0, 1, 0, 0, 0, 1]


def fmt(vals, per_line=14):
    return ['   ' + ', '.join(str(v) for v in vals[i:i + per_line]) + ','
            for i in range(0, len(vals), per_line)]


def set_array(lines, name, vals):
    i = None
    for k, l in enumerate(lines):
        s = l.strip()
        if s.startswith('static const') and (name + '[') in s and s.endswith('='):
            i = k
            break
    if i is None:
        raise SystemExit('def not found: ' + name)
    j = i + 1
    while j < len(lines) and lines[j].strip() == '':
        j += 1
    if lines[j].strip() != '{':
        raise SystemExit('brace: ' + name)
    k = j + 1
    end = None
    while k < len(lines):
        if lines[k].strip() == '};':
            end = k
            break
        k += 1
    if end is None:
        raise SystemExit('close: ' + name)
    body = '\n'.join(lines[j + 1:end])
    if not re.fullmatch(r'[-0-9,\s]*', body):
        raise SystemExit('refuse (body has code): ' + name)
    lines[j + 1:end] = fmt(vals)
    print('  %-10s %s' % (name, ','.join(str(v) for v in vals)))


set_array(lines, 's_r1_x', X)
set_array(lines, 's_r1_y', Y)
set_array(lines, 's_r1_f', F)
set_array(lines, 's_r1_task', T)

t = '\n'.join(lines)
open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Nav.c: R1 更新完成')
