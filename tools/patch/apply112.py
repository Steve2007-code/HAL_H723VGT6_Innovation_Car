# -*- coding: utf-8 -*-
"""apply112: 修"到拐点前 50~60mm 停住不走"的死锁(圆角提前转向 + 禁横移)

现象(主机整圈仿真 tools/sim/test_route.exe 复现):
  从任务站出来时 s_is_task_now=1, 车先原地对准再进入"禁横移"平移相(s_turn_phase=2)。
  接近下一个拐点时 s_lead(圆角提前量)把目标航向一点点转到下一段方向, 按 320mm
  半径算, 离拐点 60mm 时车头已经转了 70~80 度。此时剩下的航点误差在【车体横向】
  上, 而禁横移把 vy 硬置 0 -> 位置环两个方向都≈0 -> 车钉在离航点 55mm 处不动。
  原来只有一个 `|bx|<0.06 && |by|>0.06` 的兜底, 恰好在 59mm 处不触发(悬崖式判据)。

修法: 到点前 NAV_NEAR_MM(150mm) 内恢复正常的二维位置环(允许 vy), 远离航点时才
      维持"禁横移 + 航向切回线"。横移只发生在最后 150mm, 不会再有长距离横移漂移。
"""
import os

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SRC = os.path.join(ROOT, 'HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
BAK = os.path.join(ROOT, 'tools', 'patch', 'orig112')
p = os.path.join(SRC, 'Nav.c')

raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

if 'nav.nearvy' in t:
    raise SystemExit('already applied')

OLD = (
    '        vy = 0.0f;\n'
    '        /* 2026-12-03: 末端兜底 —— 前后误差≈0 而横向差很大时, 光靠航向切不回来,\n'
    '           车会僵在原地(实测停在 (1999,1973) 不动)。只在这种情形放开一点横移,\n'
    '           直线段和过弯轨迹都不受影响。 */\n'
    '        if (fabsf(bx) < 0.06f && fabsf(by) > 0.06f)\n'
    '            vy = s_kp_pos * by * 0.5f;\n'
)
NEW = (
    '        /* 2026-12-04: nav.nearvy —— 到点前最后 NAV_NEAR_MM 允许正常二维纠偏。\n'
    '           圆角提前转向会让车头在离拐点 60mm 时已经转了 70~80 度, 剩下的航点\n'
    '           误差几乎全落在【车体横向】; 禁横移把 vy 置 0 后位置环两个方向都是 0,\n'
    '           车就钉在离航点 50~60mm 处不动(仿真稳定复现; 实车表现为到拐点前不走)。\n'
    '           最后 150mm 才放开, 长段依旧是"航向切回线", 不会累积横移漂移。 */\n'
    '        vy = 0.0f;\n'
    '        if (d < NAV_NEAR_MM)\n'
    '        {\n'
    '            vy = s_kp_pos * by;\n'
    '        }\n'
    '        else if (fabsf(bx) < 0.03f && fabsf(by) > 0.03f)\n'
    '        {\n'
    '            /* 2026-12-03 的兜底: 悬崖判据 0.06 -> 0.03, 不再卡在 59mm 处 */\n'
    '            vy = s_kp_pos * by * 0.5f;\n'
    '        }\n'
)
if t.count(OLD) != 1:
    raise SystemExit('anchor=%d' % t.count(OLD))
t = t.replace(OLD, NEW, 1)

# NAV_NEAR_MM 宏, 放在 NAV_CORNER_MM 旁边
OLD2 = '#define NAV_CORNER_MM   500.0f\n'
NEW2 = ('#define NAV_CORNER_MM   500.0f\n'
        '/* 2026-12-04: 到点前多少 mm 允许二维(含横移)纠偏, 见下面 nav.nearvy */\n'
        '#define NAV_NEAR_MM     150.0f\n')
if t.count(OLD2) != 1:
    raise SystemExit('anchor2=%d' % t.count(OLD2))
t = t.replace(OLD2, NEW2, 1)

os.makedirs(BAK, exist_ok=True)
open(os.path.join(BAK, 'Nav.c'), 'wb').write(raw)
out = t.replace('\n', '\r\n') if crlf else t
open(p, 'wb').write(out.encode('gbk'))
print('Nav.c near-vy ok')
