# -*- coding: utf-8 -*-
"""apply107: Task_Poll 用非阻塞状态机实现"到站先转车头, 转完再跑任务"
   阶段0: 收到事件 -> Nav_RotateTo(目标角度) -> 进阶段1
   阶段1: 等 g_nav_state 不再是 NAV_ALIGN(主循环在推进), 超时6s强行走 -> 阶段2
   阶段2: 暂停导航 -> 同步任务码(200ms) -> Task_OnStop -> 放行 + 恢复 NAV_RUN
   全程不在阶段0/1里调用任何阻塞函数
"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

NEW = '''void Task_Poll(void)
{
    static uint8_t  s_ph = 0;      /* 0=收事件 1=等车头转向 2=跑任务 */
    static uint8_t  s_n  = 0;
    static uint32_t s_t0 = 0;
    uint8_t n = 0, wp = 0;
    float   x = 0.0f, y = 0.0f;

    /* ---------- 阶段1: 导航正在原地转车头, 等它转完(不阻塞主循环) ---------- */
    if (s_ph == 1u)
    {
        if (g_nav_state == NAV_ALIGN && (uint32_t)(HAL_GetTick() - s_t0) < 6000u) return;
        s_ph = 2u;
    }

    /* ---------- 阶段2: 车头已就位 -> 暂停导航 -> 跑任务 ---------- */
    if (s_ph == 2u)
    {
        s_ph = 0u;
        Nav_HoldPause(1);
        Nav_TaskBusy(1);

#if TASK_ENABLE_ARM_ACTIONS
        if (!Task_MissionOK()) Task_SyncMissionFromArm();
#endif

        printf("# TASK n=%u (车头已就位) -> 开始任务\\r\\n", s_n);
        Task_OnStop(s_n);

        Nav_TaskBusy(0);
        Nav_HoldPause(0);
        if (Nav_RouteBusy()) g_nav_state = NAV_RUN;   /* 恢复路线推进 */
        printf("# TASK n=%u done -> resume\\r\\n", s_n);
        return;
    }

    /* ---------- 阶段0: 收到到站事件, 先把车头转到地图朝向 ---------- */
    if (!Nav_TakeTaskEvent(&n, &wp, &x, &y)) return;

    n = s_station_no(x, y);
    if (n == 0u)
    {
        printf("# TASK wp=%u (%.0f,%.0f): 未匹配到任务点, 跳过\\r\\n", wp, x, y);
        return;
    }

    s_n  = n;
    s_t0 = HAL_GetTick();

    {
        /* n:       1     2     3     4      5     6      7     8     9 */
        static const float s_face[10] =
            { 0.0f, 999.0f, 90.0f, 0.0f, 180.0f, 90.0f, 0.0f, 180.0f, 90.0f, 90.0f };

        printf("# TASK n=%u  wp=%u  (%.0f,%.0f) 当前车头=%.1f deg\\r\\n",
               n, wp, (double)x, (double)y, (double)(g_pose.yaw * 57.29578f));

        if (s_face[n] < 900.0f)
        {
            printf("#   -> \\u8f6c\\u8f66\\u5934\\u5230 %.0f deg\\r\\n", (double)s_face[n]);
            Nav_RotateTo(s_face[n]);
            s_ph = 1u;
        }
        else
        {
            s_ph = 2u;      /* 这站不用转, 下个周期直接跑任务 */
        }
    }
}'''

i = t.find('void Task_Poll(void)')
if i < 0:
    raise SystemExit('Task_Poll not found')
j = t.find('{', i)
depth = 0
k = j
while k < len(t):
    if t[k] == '{':
        depth += 1
    elif t[k] == '}':
        depth -= 1
        if depth == 0:
            break
    k += 1
t = t[:i] + NEW + t[k + 1:]

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Task.c: 非阻塞三阶段 Task_Poll')
