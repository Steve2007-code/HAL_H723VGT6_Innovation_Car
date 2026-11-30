import re
import sys

paths = [
    r'HAL_H723VGT6_Innovation_Car\MDK-ARM\USER\src\Debug.c',
    r'HAL_H723VGT6_Innovation_Car\Core\Src\main.c',
    r'HAL_H723VGT6_Innovation_Car\MDK-ARM\USER\src\UART_Data.c',
]
pat = re.compile(r'(printf\s*\(\s*"\$|telem|Tele|Debug_Task|USART1_IRQHandler|HAL_UART_RxCpltCallback)', re.I)
for p in paths:
    t = open(p, 'rb').read().decode('gbk', 'replace')
    lines = t.split('\n')
    for i, line in enumerate(lines):
        if pat.search(line):
            print('%s:%d: %s' % (p.split('\\')[-1], i + 1, line.strip()[:160]))
