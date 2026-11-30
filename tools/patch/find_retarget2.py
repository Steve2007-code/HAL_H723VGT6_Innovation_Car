import os
import re

root = r'HAL_H723VGT6_Innovation_Car'
pat = re.compile(r'(fputc|__io_putchar|HAL_UART_Transmit|stdout|Stack_Size|Heap_Size|IWDG|HAL_MAX_DELAY)', re.I)
for dp, dn, fn in os.walk(root):
    if '旧备份' in dp:
        continue
    for f in fn:
        if not f.lower().endswith(('.c', '.h', '.s')):
            continue
        p = os.path.join(dp, f)
        try:
            t = open(p, 'rb').read().decode('gbk', 'replace')
        except Exception:
            continue
        for i, l in enumerate(t.split('\n')):
            if pat.search(l):
                print('%s:%d: %s' % (p.replace(root + '\\', ''), i + 1, l.strip()[:150]))
