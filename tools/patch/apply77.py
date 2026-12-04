# -*- coding: utf-8 -*-
"""apply77:
   1) 摄像头 dx/dy 反号 (vision.c 解析处)
   2) H723: s_safe = B20000 -> A4000 -> 转Yaw ; s_lift = B20000 -> A4000
   3) F103: auto_pickup.c 每件动作调序(先缩 A 再转 Yaw)
"""
import os

F103 = 'CMSIS _F103C8T6_Cartesian_Robot'
SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def rep(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# ---------- 1) vision.c: dx/dy 反号 ----------
p = os.path.join(F103, 'vision.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'VISION_SIGN' not in t:
    t = rep(t,
            '        f->dx = (int16_t)vx;\n'
            '        f->dy = (int16_t)vy;',
            '        /* 2026-12-04: 摄像头方向与机械臂相反, 这里统一反号\n'
            '           向上游代码(Track_Update / YawTrack_Update / S 帧)拿到的都已是反号后的值 */\n'
            '        f->dx = (int16_t)(-(int16_t)vx);\n'
            '        f->dy = (int16_t)(-(int16_t)vy);',
            'v1')
    save(p, t, crlf)
    print('vision.c: dx/dy 反号')

# ---------- 2) H723 Task.c ----------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

NEW_SAFE = (
    '/* 安全中转: 先把 B 抬到 20000, 再把 A 缩回 4000, 最后才转 Yaw\n'
    '   顺序必须是 B -> A -> Yaw, 否则伸着的臂旋转会撞车上的东西 */\n'
    'static void s_safe(float yaw)\n'
    '{\n'
    '    s_flow_chk("safe B", Arm_MoveB(POS_HOME_B, ARM_PPS_DEF, T_MOVE_MS));\n'
    '    s_flow_chk("safe A", Arm_MoveA(POS_TRAVEL_A, ARM_PPS_DEF, T_MOVE_MS));\n'
    '    s_flow_chk("safe Y", Arm_MoveYaw(yaw, 90.0f, T_MOVE_MS));\n'
    '}\n'
)
OLD_SAFE = (
    '/* 安全中转: 把 Yaw 转到目标并等它到位, 同时 B=20000 / A=4000\n'
    '   Arm_MoveTo 内部顺序就是 Yaw -> 等 -> B -> 等 -> A, 满足"Y 到位才动 A/B"\n'
    '   每个动作前都先过这里, 避免伸着的臂旋转撞东西 */\n'
    'static void s_safe(float yaw)\n'
    '{\n'
    '    s_flow_chk("safe", Arm_MoveTo(POS_TRAVEL_A, POS_HOME_B, yaw, T_MOVE_MS));\n'
    '}\n'
)
if OLD_SAFE in t:
    t = t.replace(OLD_SAFE, NEW_SAFE, 1)
    print('Task.c: s_safe -> B->A->Yaw')

NEW_LIFT = (
    '/* 抬起/避让: 先 B 抬到 20000, 再把 A 缩回 4000 (之后才允许转 Yaw) */\n'
    'static void s_lift(void)\n'
    '{\n'
    '#if TASK_ENABLE_ARM_ACTIONS\n'
    '    (void)Arm_MoveB(POS_B_LIFT, ARM_PPS_DEF, T_MOVE_MS);\n'
    '    (void)Arm_MoveA(POS_TRAVEL_A, ARM_PPS_DEF, T_MOVE_MS);\n'
    '#else\n'
    '    printf("#   dry: B up %u + A back %u\\r\\n", (unsigned)POS_B_LIFT, (unsigned)POS_TRAVEL_A);\n'
    '    HAL_Delay(20);\n'
    '#endif\n'
    '}\n'
)
i = t.find('static void s_lift(void)\n{')
if i >= 0:
    j = t.find('\n}', i) + 2
    t = t[:i] + NEW_LIFT + t[j:]
    print('Task.c: s_lift -> B20000 + A4000')
save(p, t, crlf)

# ---------- 3) F103 auto_pickup.c: 调序 ----------
p = os.path.join(F103, 'auto_pickup.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

SLOT_A = [500, 400, 700]
SLOT_YAW = [-2121, -1710, -1292]
NAME = ['1 \u53f7\u69fd (-121.5)', '2 \u53f7\u69fd (-98)', '3 \u53f7\u69fd (-74)']
L = []
L.append('static const PuStep_t S_PU[] =')
L.append('{')
for i in range(3):
    L.append('    /* ---------- \u6293\u7b2c %d \u4ef6 \u2192 \u653e\u4e0a\u8f66 %s ---------- */' % (i + 1, NAME[i]))
    L.append('    { 4000, 20000,  PU_YAW_HOME, 100,  400, PU_ACT_NONE,      %d },  /* \u590d\u4f4d: A4000/B20000/Y+90/\u722a100 */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,    0, PU_ACT_COLOR,     %d },  /* \u9009\u8272+\u5f00\u706f */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,  250, PU_ACT_TRACK_ON,  %d },  /* \u5f00\u8ddf\u968f */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,    0, PU_ACT_WAIT,      %d },  /* \u7b49\u5bf9\u51c6 */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,  250, PU_ACT_LOCK,      %d },  /* \u9501\u5b9a */' % i)
    L.append('    { PU_NA, 16000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* B\u964d16000 \u6293\u53d6 */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,          50, 350, PU_ACT_NONE,      %d },  /* \u722a50 \u5939\u4f4f */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,      PU_NS,    0, PU_ACT_LIGHT_OFF, %d },  /* \u5173\u706f */' % i)
    L.append('    { PU_NA, 20000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* \u2460 B\u62ac20000 */' % i)
    L.append('    { 4000,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* \u2461 A\u7f29\u52304000 */' % i)
    L.append('    { PU_NA, PU_NB, %6d,    PU_NS,    0, PU_ACT_NONE,      %d },  /* \u2462 \u518d\u8f6cYaw\u5230\u69fd\u4f4d(\u7b49\u5230\u4f4d) */' % (SLOT_YAW[i], i))
    L.append('    { %5d,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* A\u5230\u69fd\u4f4d */' % (SLOT_A[i], i))
    L.append('    { PU_NA, 18000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* B\u964d18000 \u653e\u7f6e */' % i)
    L.append('    { PU_NA, PU_NB, PU_NY,          65, 300, PU_ACT_NONE,      %d },  /* \u722a65 \u677e\u5f00 */' % i)
    L.append('    { PU_NA, 20000, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* B\u62ac20000 */' % i)
    L.append('    { 4000,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,      %d },  /* A\u7f29\u52304000 */' % i)
    L.append('    { PU_NA, PU_NB, PU_YAW_HOME, PU_NS,   0, PU_ACT_NONE,      %d },  /* \u2463 \u6700\u540e\u624d\u8f6c\u56deY+90 */' % i)
L.append('')
L.append('    /* ---------- \u56de\u5f85\u673a\u4f4d (A1000 / B20000 / Y-115) ---------- */')
L.append('    { PU_NA, 20000, PU_YAW_PARK, PU_NS,   0, PU_ACT_NONE,   0xFF },')
L.append('    { 1000,  PU_NB, PU_NY,      PU_NS,    0, PU_ACT_NONE,   0xFF },')
L.append('};')
NEW = '\n'.join(L)

i = t.find('static const PuStep_t S_PU[] =')
j = t.find('};', i)
t = t[:i] + NEW + t[j + 2:]
save(p, t, crlf)
print('auto_pickup.c: 调序完成 (B->A->Yaw)')
