# -*- coding: utf-8 -*-
"""lint_c.py —— GBK/UTF-8 C 源文件的轻量自检(改完必须跑一遍)

检查项:
  1) 能否按原编码无损往返(GBK 文件被写成 UTF-8 会在这里报)
  2) 字符串/字符字面量是否跨行(手写补丁脚本最容易踩: printf 里出现真换行)
  3) 花括号/圆括号/方括号是否配平(剔掉注释和字面量之后数)
  4) 是否残留 CR 单独出现(混行尾)

用法: python tools/lint_c.py 文件1 [文件2 ...]
"""
import sys


def decode(raw):
    try:
        t = raw.decode('utf-8')
        if t.encode('utf-8') == raw:
            return t, 'utf-8'
    except UnicodeDecodeError:
        pass
    t = raw.decode('gbk')
    return t, 'gbk'


def check(path):
    raw = open(path, 'rb').read()
    text, enc = decode(raw)
    errs = []

    # 1) 无损往返
    if text.encode(enc) != raw:
        errs.append('encode(%s) not byte-identical' % enc)

    # 2) 字面量跨行 + 4) 孤立 CR
    i, n = 0, len(text)
    state = 0          # 0=code 1=line comment 2=block comment 3=string 4=char
    while i < n:
        c = text[i]
        nxt = text[i + 1] if i + 1 < n else ''
        if state == 0:
            if c == '/' and nxt == '/':
                state = 1
                i += 2
                continue
            if c == '/' and nxt == '*':
                state = 2
                i += 2
                continue
            if c == '"':
                state = 3
            elif c == "'":
                state = 4
            i += 1
            continue
        if state == 1:
            if c == '\n':
                state = 0
            i += 1
            continue
        if state == 2:
            if c == '*' and nxt == '/':
                state = 0
                i += 2
                continue
            i += 1
            continue
        # string / char
        if c == '\\':
            i += 2
            continue
        if (state == 3 and c == '"') or (state == 4 and c == "'"):
            state = 0
            i += 1
            continue
        if c == '\n':
            line = text[:i].count('\n') + 1
            errs.append('line %d: string/char literal spans a newline' % line)
            state = 0
        i += 1
    if state in (3, 4):
        errs.append('unterminated literal at EOF')

    if '\r' in text.replace('\r\n', ''):
        errs.append('lone CR found (mixed line endings)')

    # 3) 括号配平(剔注释/字面量)
    code = []
    i, state = 0, 0
    while i < n:
        c = text[i]
        nxt = text[i + 1] if i + 1 < n else ''
        if state == 0:
            if c == '/' and nxt == '/':
                state = 1
                i += 2
                continue
            if c == '/' and nxt == '*':
                state = 2
                i += 2
                continue
            if c == '"':
                state = 3
                i += 1
                continue
            if c == "'":
                state = 4
                i += 1
                continue
            code.append(c)
            i += 1
            continue
        if state == 1:
            if c == '\n':
                state = 0
                code.append('\n')
            i += 1
            continue
        if state == 2:
            if c == '*' and nxt == '/':
                state = 0
                i += 2
                continue
            i += 1
            continue
        if c == '\\':
            i += 2
            continue
        if (state == 3 and c == '"') or (state == 4 and c == "'"):
            state = 0
        i += 1

    depth = {'{': 0, '(': 0, '[': 0}
    pair = {'}': '{', ')': '(', ']': '['}
    for ch in code:
        if ch in depth:
            depth[ch] += 1
        elif ch in pair:
            depth[pair[ch]] -= 1
            if depth[pair[ch]] < 0:
                errs.append('unbalanced %s' % ch)
                depth[pair[ch]] = 0
    for k, v in depth.items():
        if v:
            errs.append('%s left open x%d' % (k, v))

    if errs:
        print('FAIL %-58s [%s]' % (path, enc))
        for e in errs:
            print('     ' + e)
        return 1
    print('ok   %-58s [%s]' % (path, enc))
    return 0


if __name__ == '__main__':
    files = sys.argv[1:]
    if not files:
        print(__doc__)
        sys.exit(2)
    sys.exit(1 if sum(check(f) for f in files) else 0)
