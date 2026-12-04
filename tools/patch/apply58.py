# -*- coding: utf-8 -*-
"""恢复 Link.c 的三处关键修复（S 帧长度 / 上电心跳 / 跑完通知）。
   不改协议格式，F103 不需要重烧。"""
import os

P = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Link.c')
raw = open(P, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')
n_done = 0

# 1) S 帧长度 32 -> 96（11 个字段最长 47 字符，原来会被整帧丢弃）
old = '#define FR_BODY_SZ  32'
new = ('#define FR_BODY_SZ  96          /* 原 32: F103 的 S 帧有 11 个字段(最长 47 字符),\n'
       '                                   cap-1=31 会被 s_frame_poll 当超长帧丢掉 */')
if t.count(old) == 1:
    t = t.replace(old, new, 1); n_done += 1
else:
    print('  [skip] FR_BODY_SZ anchor=%d' % t.count(old))

# 2) include Nav.h (for g_nav_done) + G73 statics
old = '#include "DM_BLDC_Motor.h"'
new = ('#include "DM_BLDC_Motor.h"\n#include "Nav.h"   /* g_nav_done */')
if t.count(old) == 1 and '#include "Nav.h"' not in t:
    t = t.replace(old, new, 1); n_done += 1

old = 'static void s_send_k(uint8_t code)'
new = ('/* G73: 上电握手上电后每 500ms 补发 K,1，直到收到 F103 的 S 帧 */\n'
       'static uint8_t  s_boot_beat  = 0;\n'
       'static uint32_t s_beat_ms    = 0;\n'
       'static uint8_t  s_peer_seen  = 0;\n\n'
       'static void s_send_k(uint8_t code)')
if t.count(old) == 1 and 's_boot_beat' not in t:
    t = t.replace(old, new, 1); n_done += 1

# 3) Link_Init 里启动心跳
old = '    s_send_k(1);'
new = ('    s_send_k(1);\n'
       '    s_boot_beat = 1;        /* G73: 进心跳补发 */\n'
       '    s_beat_ms   = 0;\n'
       '    s_peer_seen = 0;')
if t.count(old) == 1 and 's_boot_beat = 1;' not in t:
    t = t.replace(old, new, 1); n_done += 1

# 4) Link_Poll 里心跳 + 跑完通知
old = '    if (s_first_poll)'
new = ('    /* G73: 收到 S 帧之前每 500ms 补发 K,1 */\n'
       '    if (s_boot_beat)\n'
       '    {\n'
       '        if (now - s_beat_ms >= 500u)\n'
       '        {\n'
       '            s_send_k(1);\n'
       '            s_beat_ms = now;\n'
       '        }\n'
       '        if (s_peer_seen) s_boot_beat = 0;\n'
       '    }\n\n'
       '    /* G75: 整条路线跑完 -> K,5 通知 F103 */\n'
       '    if (g_nav_done)\n'
       '    {\n'
       '        g_nav_done = 0;\n'
       '        s_send_k(5);\n'
       '    }\n\n'
       '    if (s_first_poll)')
if t.count(old) == 1 and 's_boot_beat)' not in t:
    t = t.replace(old, new, 1); n_done += 1

# 5) 收到 S 帧 -> peer_seen
old = "        else if (cmd == 'S' && nf >= 4)\n        {"
new = "        else if (cmd == 'S' && nf >= 4)\n        {\n            s_peer_seen = 1;   /* G73: F103 在线 */"
if t.count(old) == 1 and 's_peer_seen = 1;' not in t:
    t = t.replace(old, new, 1); n_done += 1

# 6) 运行状态里 K,5 语义冲突：跑完改成 K,6（F103 侧需加 case，未加也不影响）
old = '        s_send_k(5);\n    }\n\n    if (s_first_poll)'
new = '        s_send_k(6);   /* 6 = 跑完(与 5=链路失落 区分开) */\n    }\n\n    if (s_first_poll)'
if t.count(old) == 1:
    t = t.replace(old, new, 1); n_done += 1

os.makedirs(os.path.join('tools', 'patch', 'orig58'), exist_ok=True)
bak = os.path.join('tools', 'patch', 'orig58', 'Link.c')
if not os.path.exists(bak):
    open(bak, 'wb').write(raw)

if crlf:
    t = t.replace('\n', '\r\n')
open(P, 'wb').write(t.encode('gbk'))
print('apply58: %d edits applied to Link.c' % n_done)
