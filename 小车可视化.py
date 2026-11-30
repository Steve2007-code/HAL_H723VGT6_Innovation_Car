# -*- coding: utf-8 -*-
"""
小车路程可视化上位机（真实遥测，不是航点）

用途：
  - 实时显示小车 g_pose 的真实位置/朝向/轨迹（来自 $ 遥测行）
  - 显示地图障碍、车体轮廓（270x290，可改）
  - 可以直接在下面输入并发送控制命令（<<...>>），命令和车回传都记在日志里

用法：
  1) 板子先发  <<t 1>>   打开遥测（100ms 一行）
  2) python 小车可视化.py
  3) 选 COM 口 -> 连接 -> 发 <<q x y 90>> 设位姿 -> 发 <<R 1>> 开始跑
  4) 看左侧轨迹：红线是小车"以为"自己走过的路。

依赖：pyserial（已装）、tkinter（内置）。不需要 matplotlib。
"""
import os
import re
import sys
import queue
import threading
import tkinter as tk
from tkinter import ttk, scrolledtext, messagebox

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print('缺少 pyserial: pip install pyserial')
    sys.exit(1)

# ---------------- 地图（从 AStar.c 读，读不到就用内置） ----------------
ASTAR_C = r'C:\Users\13687\Desktop\MCU\Project\STM32H723\2027Innovation_Car\HAL_H723VGT6_Innovation_Car\MDK-ARM\USER\src\AStar.c'

FALLBACK_MAP = [
"000000000000000000001111111100000000000000222222",
"000000000000000000000111111000000000000000222222",
"000000000000000000000000000000000000000000222222",
"000000000000000000000000000000000000000000222222",
"000000000000000000000000000000000000000000222222",
"000000000000000000000000000000000000000000222222",
"000000000000000000000000000000000000000000000000",
"000000000000000000000000000000000000000000000000",
"000000000000000000000000000000000000000000000000",
"000000000000000000000000000000000000000000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"111000000001111111110000000011111111100000000000",
"111000000001111111110000000011111111100000000000",
"111000000000000000000000000000000000000000000000",
"111000000000000000000000000000000000000000000001",
"111000000000000000000000000000000000000000000001",
"111000000000000000000000000000000000000000000001",
"111000000000000000000000000000000000000000000001",
"111000000000000000000000000000000000000000000001",
"111000000000000000000000000000000000000000000001",
"111000000000000000000000000000000000000000000000",
"111000000001111111110000000011111111100000000000",
"111000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000001111111110000000011111111100000000000",
"000000000000000000000000000000000000000000000000",
"000000000000000000000000000000000000000000000000",
"000000000000000000000000000000000000000000000000",
"000000000000000000000000000000000000000000000000",
"000000000000000000000000000000000000000000000000",
"000000000000000000000000000000000000000000222222",
"000000000000000000000000000000000000000000222222",
"000000000000000000000000000000000000000000222222",
"000000000000000000111111111111000000000000222222",
"000000000000000000111111111111000000000000222222",
"000000000000000000111111111111000000000000222222",
]


def load_map():
    try:
        raw = open(ASTAR_C, 'rb').read().decode('gbk', 'replace')
        seg = raw[raw.index('MAP_DATA'):]
        seg = seg[seg.index('{'):seg.index('};')]
        rows = re.findall(r'"([0-5]{48})"', seg)
        if len(rows) == 48:
            return rows, True
    except Exception:
        pass
    return FALLBACK_MAP, False


MAP, MAP_FROM_FW = load_map()
N = len(MAP)
MAP_MM = 2400.0
CELL = MAP_MM / N

# 车体尺寸（mm）—— 与实际不符就改这里
CAR_L = 270.0
CAR_W = 290.0

COL = {
    '0': '#e9e9ef', '1': '#c9b98a', '2': '#3050e0',
    '3': '#ffffff', '4': '#f0a040', '5': '#3fc060',
}

STATE_NAME = {0: 'IDLE', 1: 'ALIGN', 2: 'TRACK', 3: 'TURN', 4: 'ALIGN',
              5: 'DONE', 9: 'FAIL'}


class App:
    def __init__(self, root):
        self.root = root
        root.title('小车真实轨迹可视化 (g_pose 遥测)')

        self.ser = None
        self.q = queue.Queue()
        self.trace = []          # (x, y) 真实轨迹
        self.car = None          # (x, y, yaw_deg)
        self.last_row = None

        left = tk.Frame(root)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.cv = tk.Canvas(left, width=680, height=680, bg='#14141e',
                            highlightthickness=0)
        self.cv.pack(padx=6, pady=6)

        right = tk.Frame(root, width=380)
        right.pack(side=tk.RIGHT, fill=tk.Y)
        right.pack_propagate(False)

        # 串口区
        f1 = tk.LabelFrame(right, text='串口', padx=6, pady=6)
        f1.pack(fill=tk.X, padx=6, pady=4)

        self.port_var = tk.StringVar()
        ports = [p.device for p in list_ports.comports()]
        self.port_cb = ttk.Combobox(f1, textvariable=self.port_var, values=ports, width=12)
        self.port_cb.pack(side=tk.LEFT)
        if ports:
            self.port_cb.current(0)

        tk.Label(f1, text='波特').pack(side=tk.LEFT, padx=(6, 0))
        self.baud_var = tk.StringVar(value='115200')
        tk.Entry(f1, textvariable=self.baud_var, width=8).pack(side=tk.LEFT)

        self.btn_conn = tk.Button(f1, text='连接', width=6, command=self.toggle_conn)
        self.btn_conn.pack(side=tk.LEFT, padx=6)
        tk.Button(f1, text='刷新', width=5,
                  command=self.refresh_ports).pack(side=tk.LEFT)

        # 状态区
        f2 = tk.LabelFrame(right, text='实时状态（真实 g_pose）', padx=6, pady=6)
        f2.pack(fill=tk.X, padx=6, pady=4)
        self.lbl = {}
        for i, (k, name) in enumerate([
            ('pos', '位置 x,y (mm)'), ('yaw', '朝向 pose_yaw'),
            ('imu', 'IMU yaw / 欧拉'), ('vel', 'vx, vy, wz'),
            ('nav', '状态 / 航点'), ('yawt', '目标航向'),
        ]):
            tk.Label(f2, text=name + '：', anchor='w').grid(row=i, column=0, sticky='w')
            v = tk.Label(f2, text='—', anchor='w', fg='#1f6fd0')
            v.grid(row=i, column=1, sticky='w')
            self.lbl[k] = v

        # 命令区
        f3 = tk.LabelFrame(right, text='控制命令（发到串口）', padx=6, pady=6)
        f3.pack(fill=tk.X, padx=6, pady=4)
        self.cmd_var = tk.StringVar()
        e = tk.Entry(f3, textvariable=self.cmd_var)
        e.pack(fill=tk.X)
        e.bind('<Return>', lambda ev: self.send())
        row = tk.Frame(f3)
        row.pack(fill=tk.X, pady=4)

        def quick(c):
            self.cmd_var.set(c)
            self.send()

        for txt, c in [('遥测开', '<<t 1>>'), ('遥测关', '<<t 0>>'),
                       ('停', '<<s>>'), ('诊断', '<<i>>')]:
            tk.Button(row, text=txt, width=7,
                      command=lambda c=c: quick(c)).pack(side=tk.LEFT, padx=2)

        tk.Button(f3, text='发送', command=self.send).pack(fill=tk.X)
        tk.Button(f3, text='清空轨迹', command=self.clear_trace).pack(fill=tk.X, pady=3)

        # 日志
        f4 = tk.LabelFrame(right, text='串口日志（含发出的命令）', padx=4, pady=4)
        f4.pack(fill=tk.BOTH, expand=True, padx=6, pady=4)
        self.log = scrolledtext.ScrolledText(f4, height=14, font=('Consolas', 9))
        self.log.pack(fill=tk.BOTH, expand=True)

        self.info = tk.Label(left, anchor='w',
                             text=('地图来源：%s' % ('AStar.c（与固件一致）' if MAP_FROM_FW else '内置（没读到 AStar.c）'))
                             + '   车体 %.0f x %.0f mm' % (CAR_L, CAR_W))
        self.info.pack(fill=tk.X, padx=8)

        self.draw_base()
        self.root.after(50, self.poll)

    # ---------- 串口 ----------
    def refresh_ports(self):
        self.port_cb['values'] = [p.device for p in list_ports.comports()]

    def toggle_conn(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
            self.btn_conn.config(text='连接')
            self.log_append('[已断开]\n')
            return
        port = self.port_var.get().strip()
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            baud = 115200
        if not port:
            messagebox.showwarning('提示', '先选串口')
            return
        try:
            self.ser = serial.Serial(port, baud, timeout=0.05)
        except Exception as e:
            messagebox.showerror('打开失败', str(e))
            return
        self.btn_conn.config(text='断开')
        self.log_append('[已连接 %s @%d]\n' % (port, baud))
        threading.Thread(target=self.reader, daemon=True).start()

    def reader(self):
        while self.ser:
            try:
                line = self.ser.readline().decode('utf-8', 'replace').strip()
            except Exception:
                break
            if line:
                self.q.put(line)

    # ---------- 解析 ----------
    def poll(self):
        n = 0
        while n < 60:
            try:
                line = self.q.get_nowait()
            except queue.Empty:
                break
            n += 1
            self.on_line(line)
        self.root.after(50, self.poll)

    def on_line(self, line):
        if line.startswith('$'):
            p = line[1:].split(',')
            if len(p) >= 15:
                try:
                    x = float(p[3]); y = float(p[4])
                    yaw = float(p[5])
                    self.car = (x, y, yaw)
                    self.lbl['pos'].config(text='%.1f, %.1f' % (x, y))
                    self.lbl['yaw'].config(text='%.2f°' % yaw)
                    self.lbl['imu'].config(text='%.2f° / %.2f°' % (float(p[11]), float(p[13])))
                    self.lbl['vel'].config(text='%.3f, %.3f, %.3f' % (float(p[6]), float(p[7]), float(p[8])))
                    self.lbl['nav'].config(text='%s / %s' % (STATE_NAME.get(int(p[9]), p[9]), p[10]))
                    self.lbl['yawt'].config(text='%.2f°' % float(p[14]))
                    last = self.trace[-1] if self.trace else None
                    if last is None or (abs(x-last[0]) + abs(y-last[1])) > 3:
                        self.trace.append((x, y))
                        if len(self.trace) > 20000:
                            self.trace.pop(0)
                    self.redraw()
                except Exception:
                    pass
            return
        # 非遥测行一律进日志
        self.log_append(line + '\n')

    # ---------- 绘制 ----------
    def xy2px(self, x, y):
        s = 680.0 / MAP_MM
        return x * s, 680.0 - y * s

    def draw_base(self):
        s = 680.0 / MAP_MM
        self.cv.delete('all')
        for r in range(N):
            for c in range(N):
                k = MAP[r][c]
                x0 = c * CELL * s
                # row 0 是地图最上面(y=2400)，屏幕 y=0 也在最上面，所以直接用 r
                y0 = r * CELL * s
                self.cv.create_rectangle(x0, y0, x0 + CELL*s, y0 + CELL*s,
                                         fill=COL.get(k, '#e9e9ef'), outline='#8a8aa0')
        # 方位标注：上方 = y 大
        self.cv.create_text(340, 10, text='↑ 地图上方 (y=2400)    ↓ 下方 (y=0)',
                            fill='#555', font=('Microsoft YaHei', 9))

    def redraw(self):
        self.cv.delete('car', 'trace')
        if len(self.trace) > 1:
            pts = []
            for (x, y) in self.trace:
                px, py = self.xy2px(x, y)
                pts.extend([px, py])
            self.cv.create_line(*pts, fill='#e03030', width=2, tags='trace')
        if self.car:
            x, y, yaw = self.car
            import math
            hd = math.radians(yaw)
            hl, hw = CAR_L / 2, CAR_W / 2
            cs, sn = math.cos(hd), math.sin(hd)
            corners = []
            for a, b in [(-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw)]:
                wx, wy = x + a*cs - b*sn, y + a*sn + b*cs
                corners.append(self.xy2px(wx, wy))
            flat = [v for p in corners for v in p]
            self.cv.create_polygon(*flat, outline='#e03030', fill='', width=2, tags='car')
            tx, ty = x + hl*cs, y + hl*sn
            self.cv.create_line(*self.xy2px(x, y), *self.xy2px(tx, ty),
                                fill='#e03030', width=2, tags='car')
            cx, cy = self.xy2px(x, y)
            self.cv.create_oval(cx-3, cy-3, cx+3, cy+3, fill='#e03030', tags='car')
            self.cv.create_text(cx+8, cy-8, text='%.0f,%.0f' % (x, y),
                                fill='#e03030', font=('Consolas', 8), tags='car')

    def clear_trace(self):
        self.trace = []
        self.redraw()

    # ---------- 命令 ----------
    def send(self):
        cmd = self.cmd_var.get().strip()
        if not cmd or not self.ser:
            return
        try:
            self.ser.write(cmd.encode('ascii') + b'\r\n')
            self.log_append('>> ' + cmd + '\n')
            self.cmd_var.set('')
        except Exception as e:
            self.log_append('[发送失败] %s\n' % e)

    def log_append(self, s):
        self.log.insert(tk.END, s)
        self.log.see(tk.END)


if __name__ == '__main__':
    root = tk.Tk()
    App(root)
    root.mainloop()
