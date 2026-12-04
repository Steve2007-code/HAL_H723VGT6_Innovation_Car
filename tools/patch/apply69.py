# -*- coding: utf-8 -*-
"""apply69: n=8 改成"按颜色视觉对准后叠放"
   - 新积木 Task_StackOnColor(lower_color): 选色->视觉对准->锁定 A/Yaw->只降 B 到叠放高度->开爪->抬起
   - case 8 改为: 取车上(批2第i件颜色) -> StackOnColor(批1第i件的颜色)
"""
import os

SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def sub(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# ---------- Task.h: 声明 ----------
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Task_StackOnColor' not in t:
    t = sub(t,
            'void    Task_PutBackToCar(void);                /* 把手里的放回物料盘 */',
            'void    Task_PutBackToCar(void);                /* 把手里的放回物料盘 */\n'
            'void    Task_StackOnColor(uint8_t lower_color);  /* 按"下面那件的颜色"视觉对准后叠放 */',
            'h1')
    save(p, t, crlf)
    print('Task.h: Task_StackOnColor')

# ---------- Task.c: 实现 ----------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

if 'Task_StackOnColor' not in t:
    impl = '''
/* 叠放: 用"下面那件物料的颜色"做视觉对准, 再把 B 降到叠放高度放上去
   流程: 选色(开 A/Yaw 跟随) -> 等稳定 -> 锁定 -> 只降 B -> 开爪 -> 抬起
   注意: 调用时手里必须已经拿着件(夹紧 50 度) */
void Task_StackOnColor(uint8_t lower_color)
{
    printf("#   叠放: 对准颜色 %u 的上方\\r\\n", lower_color);
    s_vsel(lower_color);
    if (s_track() != CAME_OK) printf("#   !! 叠放对准未稳定(color=%u)\\r\\n", lower_color);
    s_track_stop();                        /* 锁定: A/Yaw 停在目标正上方 */
#if TASK_ENABLE_ARM_ACTIONS
    (void)Arm_MoveB(POS_STACK_B, ARM_PPS_DEF, T_MOVE_MS);   /* 只降 B */
#else
    printf("#   dry: B down to %u (stack)\\r\\n", (unsigned)POS_STACK_B);
    HAL_Delay(20);
#endif
    s_grip(ARM_GRIP_OPEN);                 /* 松开 */
    s_flow_chk("stack lift", s_move(POS_LIFT_A, POS_LIFT_B, POS_LIFT_YAW, T_MOVE_MS));
}
'''
    # 插到 Task_PutBackToCar 之后
    anchor = 'void Task_PutBackToCar(void)'
    i = t.find(anchor)
    if i < 0:
        raise SystemExit('PutBackToCar not found')
    j = t.find('\n}', i)
    if j < 0:
        raise SystemExit('brace not found')
    t = t[:j + 2] + impl + t[j + 2:]

# case 8 改成按颜色叠放
old_case8 = '''    /* ---- 8 暂存区 第2批: 叠放到第1批对应物料上方 ---- */
    case 8:
        Task_LearnRings();                            /* 暂存区的圆要重新记录 */
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromCar(Task_Color(2, i));       /* 第2批第 i 件 */
            Task_PutOnRing(Task_Ring(1, i), 1);       /* 叠在第1批第 i 件的环上 */
        }
        Task_Home();
        break;'''
new_case8 = '''    /* ---- 8 暂存区 第2批: 按"下面那件的颜色"视觉对准后叠放 ----
       第 i 件的下层 = 第1批的第 i 件, 其颜色 = Task_Color(1, i)
       (暂存区圆的实际位置由视觉现场识别, 不依赖环号) */
    case 8:
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromCar(Task_Color(2, i));       /* 从车上取第2批第 i 件 */
            Task_StackOnColor(Task_Color(1, i));      /* 对准下层颜色, 叠上去 */
        }
        Task_Home();
        break;'''
if t.count(old_case8) != 1:
    raise SystemExit('case8 anchor=%d' % t.count(old_case8))
t = t.replace(old_case8, new_case8, 1)
save(p, t, crlf)
print('Task.c: StackOnColor + case8 改写')
