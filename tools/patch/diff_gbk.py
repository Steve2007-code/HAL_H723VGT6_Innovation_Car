import difflib
import sys

def rd(p):
    b = open(p, 'rb').read().replace(b'\r\n', b'\n')
    return b.decode('gbk').split('\n')

a = rd(sys.argv[1])
b = rd(sys.argv[2])
d = list(difflib.unified_diff(a, b, lineterm='', n=int(sys.argv[3]) if len(sys.argv) > 3 else 3))
print('\n'.join(d[:400]))
print('---- hunks: %d, +%d -%d ----' % (sum(1 for x in d if x.startswith('@@')),
                                        sum(1 for x in d if x.startswith('+') and not x.startswith('+++')),
                                        sum(1 for x in d if x.startswith('-') and not x.startswith('---'))))
