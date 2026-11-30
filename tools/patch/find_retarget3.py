import os
import re

root = r'HAL_H723VGT6_Innovation_Car'
keep = (os.path.join(root, 'Core', 'Src'), os.path.join(root, 'MDK-ARM', 'USER'),
        os.path.join(root, 'Core', 'Inc'), os.path.join(root, 'MDK-ARM'))
pat = re.compile(r'(fputc|__io_putchar|HAL_UART_Transmit|Stack_Size|Heap_Size|IWDG_Init|HAL_IWDG)', re.I)
for base in keep:
    for dp, dn, fn in os.walk(base):
        if '旧备份' in dp or 'Drivers' in dp:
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
                    print('%s:%d: %s' % (p.replace(root + '\\', ''), i + 1, l.strip()[:160]))
