# -*- coding: utf-8 -*-
"""apply73: 每个动作前先回安全中转位(B20000/A4000), 且 Yaw 先到位
   - 新增 s_safe(yaw): Arm_MoveTo(4000, 20000, yaw)  (内部顺序 Yaw->等->B->等->A)
   - Task_LearnRings / Task_TakeFromSlot / Task_PutBackToSlot / Task_StackOnColor 都先 s_safe()
"""
import os

SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
p = os.path.join(SRC, 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')


def rep(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# 1) s_safe() 辅助函数
HELPER = (
    '/* 安全中转: 把 Yaw 转到目标并等它到位, 同时 B=20000 / A=4000\n'
    '   Arm_MoveTo 内部顺序就是 Yaw -> 等 -> B -> 等 -> A, 满足"Y 到位才动 A/B"\n'
    '   每个动作前都先过这里, 避免伸着的臂旋转撞东西 */\n'
    'static void s_safe(float yaw)\n'
    '{\n'
    '    s_flow_chk("safe", Arm_MoveTo(POS_TRAVEL_A, POS_HOME_B, yaw, T_MOVE_MS));\n'
    '}\n'
    '\n'
)
anchor = 'static void s_lift(void);'
t = rep(t, anchor, HELPER + anchor, 'h1')

# 2) Task_LearnRings: 先回安全位
t = rep(t,
        '    uint8_t r;\n    printf("#   记录 1/2/3 号圆位姿\\r\\n");',
        '    uint8_t r;\n'
        '    s_safe(POS_HOME_YAW);                  /* 先 A4000/B20000/Y-115 */\n'
        '    printf("#   记录 1/2/3 号圆位姿\\r\\n");',
        'h2')

# 3) Task_TakeFromSlot: 先安全位(用该槽的 Yaw)
t = rep(t,
        '    printf("#   取车上第%u号槽 (A=%lu B=%u Yaw=%.1f)\\r\\n",',
        '    s_safe(y);                             /* 先 B20000/A4000, Yaw 到位 */\n'
        '    printf("#   取车上第%u号槽 (A=%lu B=%u Yaw=%.1f)\\r\\n",',
        'h3')

# 4) Task_PutBackToSlot: 先安全位
t = rep(t,
        '    s_flow_chk("putback", s_move(a, POS_SLOT_B_PUT, y, T_MOVE_MS));',
        '    s_safe(y);                             /* 先 B20000/A4000, Yaw 到位 */\n'
        '    s_flow_chk("putback", s_move(a, POS_SLOT_B_PUT, y, T_MOVE_MS));',
        'h4')

# 5) Task_StackOnColor: 先安全位再开视觉
t = rep(t,
        '    printf("#   叠放: 对准颜色 %u 的上方\\r\\n", lower_color);',
        '    s_safe(POS_HOME_YAW);                  /* 先回 A4000/B20000 再开视觉 */\n'
        '    printf("#   叠放: 对准颜色 %u 的上方\\r\\n", lower_color);',
        'h5')

if crlf:
    t = t.replace('\n', '\n')
open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Task.c: s_safe + 4 处安全中转')
