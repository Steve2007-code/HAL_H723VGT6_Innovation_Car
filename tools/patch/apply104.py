# -*- coding: utf-8 -*-
"""apply104: 方案B —— 任务层自己把车头转到"到点朝向"
   Task.c: 新增 s_face_heading() (g_pose.yaw 闭环 + Chassis_SetVel)
           在 Task_OnStop 开头按站点表调用
"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

FUNC = '''/* 原地把车头转到指定朝向(deg, 0=+X/右, 90=+Y/上), 用导航融合的 g_pose.yaw 闭环
   只在本函数里控制底盘, 调用时导航已暂停, 不会冲突 */
static void s_face_heading(float deg, uint16_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    float    tgt, e, wz;

    tgt = deg * 0.0174532925f;
    for (;;)
    {
        e = tgt - g_pose.yaw;
        while (e >  3.14159265f) e -= 6.2831853f;
        while (e < -3.14159265f) e += 6.2831853f;
        if (e > -0.035f && e < 0.035f) break;      /* ±2 度 */
        if ((uint32_t)(HAL_GetTick() - t0) > timeout_ms) break;

        wz = e * 2.2f;
        if (wz >  1.2f) wz =  1.2f;
        if (wz < -1.2f) wz = -1.2f;
        Chassis_SetVel(0.0f, 0.0f, wz);
        HAL_Delay(5);
    }
    Chassis_SetVel(0.0f, 0.0f, 0.0f);
    HAL_Delay(60);                                 /* 停稳, 等车身静止 */
}

'''

# 1) 插函数: 放在 Task_OnStop 之前
i = t.find('void Task_OnStop(uint8_t n)')
if i < 0:
    raise SystemExit('Task_OnStop not found')
if 'static void s_face_heading' not in t:
    t = t[:i] + FUNC + t[i:]

# 2) 在 Task_OnStop 里调用(仅在真动作模式)
OLD = ('#if !TASK_ENABLE_ARM_ACTIONS\n'
       '    /* dry 模式: 不跑任何任务流程, 只打一行 */\n')
NEW = ('#if !TASK_ENABLE_ARM_ACTIONS\n'
       '    /* dry 模式: 不跑任何任务流程, 只打一行 */\n')
if 's_face_heading(' not in t.split('void Task_OnStop')[1][:2000]:
    # 在 switch(n) 之前插入朝向表 + 调用
    key = '    switch (n)\n    {'
    if t.count(key) != 1:
        raise SystemExit('switch anchor=%d' % t.count(key))
    ins = ('    /* ---- 到点朝向(方案B): 车已停稳、导航已暂停, 先转车头再动机械臂 ---- */\n'
           '    {\n'
           '        /* n:      1    2    3    4    5    6    7    8    9  */\n'
           '        static const float s_face[10] =\n'
           '            { 0.0f, 999.0f, 90.0f, 0.0f, 180.0f, 90.0f, 0.0f, 180.0f, 90.0f, 90.0f };\n'
           '        if (n <= 9u && s_face[n] < 900.0f) s_face_heading(s_face[n], 4000u);\n'
           '    }\n'
           '\n')
    t = t.replace(key, ins + key, 1)

open(p, 'wb').write(t.replace('\n', '\r\n').encode('gbk') if crlf else t.encode('gbk'))
print('Task.c: 方案B 已加')
