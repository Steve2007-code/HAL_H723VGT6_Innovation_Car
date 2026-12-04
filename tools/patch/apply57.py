# -*- coding: utf-8 -*-
"""给 Nav.c 增加运行时可辨认的"任务点"标志：
   1) s_leg_close() 记录到站是否任务点 + 挂一次性事件
   2) # leg 行追加 task=0/1
   3) 到任务点时补一行 # TASK wp=.. (x,y) arrived
"""
import os

P = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Nav.c')
raw = open(P, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

# ---- 1) 状态量 ----
old = 'static volatile uint8_t s_done_pending = 0;'
new = (
    'static volatile uint8_t s_done_pending = 0;\n'
    '/* 2026-12-03: 任务点标识 —— 到站时记录"这一站是不是任务点", 并在主循环打印一次事件,\n'
    '   方便现场确认 / 以后挂机械臂动作。 */\n'
    'static uint8_t          s_done_task    = 0;\n'
    'static volatile uint8_t s_task_evt     = 0;\n'
    'static volatile uint8_t s_task_evt_wp  = 0;\n'
    'static volatile float   s_task_evt_x   = 0.0f;\n'
    'static volatile float   s_task_evt_y   = 0.0f;'
)
if t.count(old) != 1:
    raise SystemExit('a1 anchor %d' % t.count(old))
t = t.replace(old, new, 1)

# ---- 2) s_leg_close ----
old = '    s_done_idx = s_wpi;\n    s_done_pending = 1;'
new = (
    '    s_done_idx = s_wpi;\n'
    '    /* 2026-12-03: 这一站是不是任务点(s_wtask[] 就是路线任务表) */\n'
    '    s_done_task = (s_wpi < s_wpn && s_wtask[s_wpi]) ? 1u : 0u;\n'
    '    s_done_pending = 1;\n'
    '    if (s_done_task && !s_task_evt)\n'
    '    {\n'
    '        s_task_evt    = 1;\n'
    '        s_task_evt_wp = s_wpi;\n'
    '        s_task_evt_x  = s_wpx[s_wpi];\n'
    '        s_task_evt_y  = s_wpy[s_wpi];\n'
    '    }'
)
if t.count(old) != 1:
    raise SystemExit('a2 anchor %d' % t.count(old))
t = t.replace(old, new, 1)

# ---- 3) 报文 ----
old = (
    '    printf("# leg %d (%.0f,%.0f)->(%.0f,%.0f) %.0fmm %lums  yaw_dev=%+.1fdeg  cross_dev=%+.0fmm\\r\\n",\n'
    '           (int)s_done_idx, s_done_fx, s_done_fy, s_done_tx, s_done_ty,\n'
    '           s_done_len, (unsigned long)s_done_ms, s_done_yaw, s_done_cross);'
)
new = (
    '    printf("# leg %d (%.0f,%.0f)->(%.0f,%.0f) %.0fmm %lums  yaw_dev=%+.1fdeg  cross_dev=%+.0fmm  task=%d\\r\\n",\n'
    '           (int)s_done_idx, s_done_fx, s_done_fy, s_done_tx, s_done_ty,\n'
    '           s_done_len, (unsigned long)s_done_ms, s_done_yaw, s_done_cross,\n'
    '           (int)s_done_task);\n'
    '    /* 2026-12-03: 到达任务点的一次性事件(机械臂联动就挂在这句之后) */\n'
    '    if (s_task_evt)\n'
    '    {\n'
    '        s_task_evt = 0;\n'
    '        printf("# TASK wp=%d (%.0f,%.0f) arrived\\r\\n",\n'
    '               (int)s_task_evt_wp, s_task_evt_x, s_task_evt_y);\n'
    '    }'
)
if t.count(old) != 1:
    raise SystemExit('a3 anchor %d' % t.count(old))
t = t.replace(old, new, 1)

# ---- 4) 对外的任务点查询(给机械臂联动用) ----
old = 'uint8_t Nav_GetNoStrafe(void) { return s_no_strafe; }'
new = (
    'uint8_t Nav_GetNoStrafe(void) { return s_no_strafe; }\n'
    '/* 2026-12-03: 当前这一段的目的地是不是任务点(停靠点) */\n'
    'uint8_t Nav_DestIsTask(void) { return s_dest_stop() ? 1u : 0u; }'
)
if t.count(old) != 1:
    raise SystemExit('a4 anchor %d' % t.count(old))
t = t.replace(old, new, 1)

# ---- 5) 头文件声明 ----
H = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc', 'Nav.h')
hraw = open(H, 'rb').read()
hcrlf = b'\r\n' in hraw
h = hraw.replace(b'\r\n', b'\n').decode('gbk')
oldh = 'uint8_t Nav_GetNoStrafe(void);'
newh = ('uint8_t Nav_GetNoStrafe(void);\n'
        'uint8_t Nav_DestIsTask(void);      /* 1 = 当前目的地是任务点 */')
if h.count(oldh) != 1:
    raise SystemExit('h anchor %d' % h.count(oldh))
h = h.replace(oldh, newh, 1)
if hcrlf:
    h = h.replace('\n', '\r\n')
open(H, 'wb').write(h.encode('gbk'))

os.makedirs(os.path.join('tools', 'patch', 'orig57'), exist_ok=True)
bak = os.path.join('tools', 'patch', 'orig57', 'Nav.c')
if not os.path.exists(bak):
    open(bak, 'wb').write(raw)

if crlf:
    t = t.replace('\n', '\r\n')
open(P, 'wb').write(t.encode('gbk'))
print('apply57 ok: task flag in leg report + TASK event + Nav_DestIsTask()')
