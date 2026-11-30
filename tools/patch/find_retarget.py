import re

p = r'HAL_H723VGT6_Innovation_Car\MDK-ARM\USER\src\Debug.c'
t = open(p, 'rb').read().decode('gbk', 'replace')
lines = t.split('\n')
for i, line in enumerate(lines):
    if re.search(r'(fputc|__io_putchar|HAL_UART_Transmit|ITM_Send|stdout)', line):
        print('%d: %s' % (i + 1, line.rstrip()[:170]))
print('---- Debug_Task / telem block ----')
for i in range(540, 609):
    if i < len(lines):
        print('%d: %s' % (i + 1, lines[i].rstrip()[:170]))
