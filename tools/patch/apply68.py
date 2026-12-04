# -*- coding: utf-8 -*-
"""apply68: 用修正版替换 Task_OnStop（C90 声明位置 / 第2批颜色环号 / 暂存不取回 /
   叠放目标环 / 取回后放回车上）"""
import os

p = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src', 'Task.c')
raw = open(p, 'rb').read()
crlf = b'\r\n' in raw
t = raw.replace(b'\r\n', b'\n').decode('gbk')

NEW = '''void Task_OnStop(uint8_t n)
{
    uint8_t i;                     /* C90: 声明放函数开头, 不能写在 for 里 */

    switch (n)
    {
    /* ---- 1 启停区: 出发 ---- */
    case 1:
        break;

    /* ---- 2 扫码点: 码由 K230d -> F103 自己处理 ---- */
    case 2:
        break;

    /* ---- 3 夹取区 第1批: 转盘抓 3 件上车 ---- */
    case 3:
        Task_PickupAll();          /* M,12 颜色顺序 F103 自己从二维码取 */
        Task_Home();
        break;

    /* ---- 4 粗加工 第1批: 记录圆 -> 放 3 件 -> 全部取回车上 ---- */
    case 4:
        Task_LearnRings();         /* 必须: 停车位置每站不同, 要重新记录 */
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromCar(Task_Color(1, i));   /* 第1批第 i 件的颜色 */
            Task_PutOnRing(Task_Ring(1, i), 0);   /* 放到第1批第 i 件的环 */
        }
        for (i = 0; i < 3; i++)
        {
            Task_GetFromRing(Task_Ring(1, i));    /* 从圆上取回 */
            Task_PutBackToCar();                  /* 放回车上, 才能运去暂存区 */
        }
        Task_Home();
        break;

    /* ---- 5 暂存区 第1批: 放到暂存区的圆, 不取回 ---- */
    case 5:
        Task_LearnRings();                            /* 暂存区的 1/2/3 号圆 */
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromCar(Task_Color(1, i));
            Task_PutOnRing(Task_Ring(1, i), 0);
        }
        Task_Home();
        break;

    /* ---- 6 夹取区 第2批 ---- */
    case 6:
        Task_PickupAll();
        Task_Home();
        break;

    /* ---- 7 粗加工 第2批: 用第2批的颜色与环号 ---- */
    case 7:
        Task_LearnRings();
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromCar(Task_Color(2, i));   /* 第2批 */
            Task_PutOnRing(Task_Ring(2, i), 0);   /* 第2批的环号 */
        }
        for (i = 0; i < 3; i++)
        {
            Task_GetFromRing(Task_Ring(2, i));
            Task_PutBackToCar();
        }
        Task_Home();
        break;

    /* ---- 8 暂存区 第2批: 叠放到第1批对应物料上方 ---- */
    case 8:
        Task_LearnRings();                            /* 暂存区的圆要重新记录 */
        for (i = 0; i < 3; i++)
        {
            Task_TakeFromCar(Task_Color(2, i));       /* 第2批第 i 件 */
            Task_PutOnRing(Task_Ring(1, i), 1);       /* 叠在第1批第 i 件的环上 */
        }
        Task_Home();
        break;

    /* ---- 9 回启停区: 收臂 ---- */
    case 9:
        Task_Home();
        break;

    default:
        break;
    }
}'''

# 定位并整段替换 Task_OnStop
i = t.find('void Task_OnStop(uint8_t n)')
if i < 0:
    raise SystemExit('Task_OnStop not found')
j = t.find('{', i)
if j < 0:
    raise SystemExit('brace not found')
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
if depth != 0:
    raise SystemExit('unbalanced braces')
t = t[:i] + NEW + t[k + 1:]

if crlf:
    t = t.replace('\n', '\r\n')
open(p, 'wb').write(t.encode('gbk'))
print('Task_OnStop replaced')
