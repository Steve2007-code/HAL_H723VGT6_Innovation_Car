# -*- coding: utf-8 -*-
"""apply95: 安全地更新 R1 表
   安全措施: 只匹配带 '=' 的定义(跳过前置声明), 且待替换区间必须只含数字/逗号/空白
"""
import os
import re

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
        out.append('   ' + ', '.join(str(v) for v in vals[i:i + per_line]) + ',')
    return out


def set_array(lines, name, vals):
    # 定义行: static const ... name[NAV_R1_N] =   (必须带 '=')
    i = None
    for k, l in enumerate(lines):
        s = l.strip()
        if s.startswith('static const') and (name + '[') in s and s.endswith('=') :
            i = k
            break
    if i is None:
        raise SystemExit('def not found: ' + name)
    # 下一个非空行应为 '{'
    j = i + 1
    while j < len(lines) and lines[j].strip() == '':
        j += 1
    if lines[j].strip() != '{':
        raise SystemExit('brace not found after def: ' + name)
    k = j + 1
    end = None
    while k < len(lines):
        if lines[k].strip() == '};':
            end = k
            break
        k += 1
    if end is None:
        raise SystemExit('close not found: ' + name)
    body = '\n'.join(lines[j + 1:end])
    # 安全校验: 只能有数字/逗号/空白/负号
    if not re.fullmatch(r'[-0-9,\s]*', body):
        raise SystemExit('body has code, refuse: ' + name)
    lines[j + 1:end] = fmt(vals)
    print('  %-10s <- %s' % (name, ','.join(str(v) for v in vals)))


set_array(lines, 's_r1_x', X)
set_array(lines, 's_r1_f', F)
set_array(lines, 's_r1_task', T)

t = '\n'.join(lines)
open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Nav.c: R1 表更新完成')
