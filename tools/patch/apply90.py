# -*- coding: utf-8 -*-
"""apply90: <<R Stop8>> 改成"先按颜色扫描记录 3 个堆叠位置, 再逐个取料去放"
   - Task_ScanStackPositions(): B20000/Yaw+90, 对 3 个环按"该环上物料的颜色"逐个对准并记录 A/Yaw
   - Task_StackAtRing(ring): 去记录位置 -> 只降 B 到 9000 -> 开爪 -> 抬
   - case 8: 先 Scan, 再循环 (取车上第 i 件 -> 放到任务码第1批第 i 件的环)
"""
import os

INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')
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


IMPL = r'''
/*==========================================================================
 * Stop8 叠放: 先扫描记录 3 个堆叠位置, 再逐个取料去放
 *   环 r 上是什么颜色 = 第1批里"放到 r 号环"的那一件的颜色
 *   (Task_Ring(1,i) == r  ->  colour = Task_Color(1,i))
 *==========================================================================*/
static uint32_t s_stk_a[4];        /* 按环号 1~3 存 A */
static float    s_stk_yaw[4];      /* 按环号 1~3 存 Yaw */
static uint8_t  s_stk_ok[4];

/* 环 r 上是第1批的哪个颜色 */
static uint8_t s_color_on_ring(uint8_t r)
{
    uint8_t i;
    for (i = 0; i < 3u; i++)
        if (Task_Ring(1, i) == r) return Task_Color(1, i);
    return 0;
}

/* 扫描 3 个环的位置(按该环上物料的颜色识别), 记录 A/Yaw */
void Task_ScanStackPositions(void)
{
    uint8_t r, col;
    ArmPos_t p;

    s_safe(POS_SCAN_YAW);                 /* B20000 / A4000 / Yaw +90 */
    for (r = 0; r <= 3u; r++) s_stk_ok[r] = 0;

    for (r = 1; r <= 3u; r++)
    {
        col = s_color_on_ring(r);
        printf("#   扫描 %u 号环 (上面是颜色 %u)...\r\n", r, col);
        if (col < 1u || col > 6u)
        {
            printf("#   !! 任务码里没有放到 %u 号环的物料\r\n", r);
            continue;
        }
        s_vsel(col);
        if (s_track() != CAME_OK)
        {
            printf("#   !! 颜色 %u 对准未稳定\r\n", col);
            continue;
        }
        s_track_stop();
        if (Arm_GetPos(&p, 500u) == ARM_OK)
        {
            s_stk_a[r]   = (p.a > 0) ? (uint32_t)p.a : 0u;
            s_stk_yaw[r] = p.yaw_act;
            s_stk_ok[r]  = 1u;
            printf("#   -> 记录: A=%lu Yaw=%.1f\r\n", (unsigned long)s_stk_a[r], (double)p.yaw_act);
        }
    }
    /* 扫描完抬 B 回 20000, 准备去取料 */
    (void)Arm_MoveB_NQ(POS_HOME_B, ARM_B_PPS_DEF, T_MOVE_MS);
}

/* 去记录的环位置, 只降 B 到叠放高度 -> 开爪 -> 抬 */
void Task_StackAtRing(uint8_t ring)
{
    if (ring < 1u || ring > 3u || !s_stk_ok[ring])
    {
        printf("#   !! %u 号环没有记录位置, 跳过\r\n", ring);
        return;
    }
    s_flow_chk("stack goto", Arm_MoveTo(s_stk_a[ring], POS_HOME_B, s_stk_yaw[ring], T_MOVE_MS));
    s_flow_chk("stack down", Arm_MoveB_NQ(POS_STACK_B, ARM_B_PPS_DEF, T_MOVE_MS));
    s_grip(ARM_GRIP_OPEN);
    s_lift();
}
'''

p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')

if 'Task_ScanStackPositions' not in t:
    # 插到 Task_OnStop 之前
    i = t.find('/*==========================================================================\n * \u56db\u3001\u2605\u2605\u2605')
    if i < 0:
        i = t.find('void Task_OnStop(uint8_t n)')
        if i < 0:
            raise SystemExit('insert point not found')
    t = t[:i] + IMPL.strip('\n') + '\n\n' + t[i:]

# case 8 改写
OLD8 = '''    /* ---- 8 \u6682\u5b58\u533a \u7b2c2\u6279: \u6309"\u4e0b\u9762\u90a3\u4ef6\u7684\u989c\u8272"\u89c6\u89c9\u5bf9\u51c6\u540e\u53e0\u653e ----
       \u7b2c i \u4ef6\u7684\u4e0b\u5c42 = \u7b2c1\u6279\u7684\u7b2c i \u4ef6, \u5176\u989c\u8272 = Task_Color(1, i)
       (\u6682\u5b58\u533a\u5706\u7684\u5b9e\u9645\u4f4d\u7f6e\u7531\u89c6\u89c9\u73b0\u573a\u8bc6\u522b, \u4e0d\u4f9d\u8d56\u73af\u53f7) */
    case 8:
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromSlot(i);                     /* \u4ece\u8f66\u4e0a\u53d6\u7b2c2\u6279\u7b2c i \u4ef6 */
            Task_StackOnColor(Task_Color(1, i));      /* \u5bf9\u51c6\u4e0b\u5c42\u989c\u8272, \u53e0\u4e0a\u53bb */
        }
        Task_Home();
        break;'''
NEW8 = '''    /* ---- 8 \u6682\u5b58\u533a \u7b2c2\u6279: \u5148\u626b\u63cf\u8bb0\u5f55 3 \u4e2a\u5806\u53e0\u4f4d\u7f6e, \u518d\u9010\u4e2a\u53d6\u6599\u53bb\u53e0 ----
       \u73af r \u4e0a\u7684\u989c\u8272 = \u7b2c1\u6279\u91cc"\u653e\u5230 r \u53f7\u73af"\u7684\u90a3\u4ef6\u7684\u989c\u8272 (Task_Ring(1,i)/Task_Color(1,i)) */
    case 8:
        Task_ScanStackPositions();                    /* \u2460 \u4e00\u6b21\u6027\u8bc6\u522b\u5e76\u8bb0\u5f55 3 \u4e2a\u4f4d\u7f6e */
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromSlot(i);                     /* \u2461 \u53d6\u8f66\u4e0a\u7b2c2\u6279\u7b2c i \u4ef6 */
            Task_StackAtRing(Task_Ring(1, i));        /* \u2462 \u53bb\u7b2c1\u6279\u7b2c i \u4ef6\u6240\u5728\u73af\u7684\u8bb0\u5f55\u4f4d\u7f6e\u53e0\u653e */
        }
        Task_Home();
        break;'''
t = rep(t, OLD8, NEW8, 'c8')
save(p, t, crlf)
print('Task.c: Stop8 扫描->堆叠')

# Task.h 声明
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
if 'Task_ScanStackPositions' not in t:
    t = rep(t, 'void    Task_StackOnColor(uint8_t lower_color);',
            'void    Task_StackOnColor(uint8_t lower_color);\n'
            'void    Task_ScanStackPositions(void);            /* n=8: 先扫描记录 3 个堆叠位置 */\n'
            'void    Task_StackAtRing(uint8_t ring);           /* n=8: 去记录位置叠放 */', 'th')
    save(p, t, crlf)
    print('Task.h: 声明')
