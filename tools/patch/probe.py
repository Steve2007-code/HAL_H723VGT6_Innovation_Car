import os
base = r'HAL_H723VGT6_Innovation_Car\MDK-ARM\USER'
for p in [base + r'\inc\AStar.h', base + r'\src\AStar.c', base + r'\src\Nav.c', base + r'\src\Debug.c']:
    b = open(p, 'rb').read()
    print(p, 'CRLF=%d' % b.count(b'\r\n'), 'LF=%d' % b.count(b'\n'), 'tail=%r' % b[-8:])
