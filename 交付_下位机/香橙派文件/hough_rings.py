# -*- coding: utf-8 -*-
"""
hough_rings.py —— 香橙派：识别地面 1/2/3 号 Hough 圆，输出像素偏差

用途：
    粗加工区、暂存区的放置环定位。相机与物料识别共用（车上相机，俯视地面）。
    底盘对准环中心后，机械臂再下降放料。

协议（与任务一同一条串口，USART1）：
    上位（F103）-> 本程序：  <<ring N>>   N=1/2/3 切换目标环，0=不跟踪
    本程序 -> 上位：        <<X,dx,Y,dy>>   目标环中心相对画面中心的偏差（右正下正）
                             <<X,9999,Y,9999>>  没找到
    可选：<<rings,1,cx,cy,a,r>> 或纯诊断输出到 stdout

用法：
    python hough_rings.py --cam 1 --link serial --com /dev/ttyAMA0 --baud 115200
    python hough_rings.py --cam 1 --link print          # 只看窗口

按键：
    q 退出   1/2/3 手动切目标环   0 停止
"""
import argparse
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
import sys
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))


def open_cam(idx):
    cap = cv2.VideoCapture(idx)
    if not cap.isOpened():
        # 香橙派常见：picamera2 需要单独开，这里只提示
        raise SystemExit(f"打不开相机 {idx}；香橙派上若用 picamera2，请先用 live_detect_pi.py 的方式")
    return cap


def detect_rings(frame, dp=1.2, min_dist=120, p1=120, p2=40,
                 rmin=40, rmax=200):
    """返回 [(cx,cy,r), ...]，按 x 从左到右排序。"""
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    g = cv2.GaussianBlur(g, (9, 9), 2)
    circles = cv2.HoughCircles(
        g, cv2.HOUGH_GRADIENT, dp=dp, minDist=min_dist,
        param1=p1, param2=p2, minRadius=rmin, maxRadius=rmax)
    out = []
    if circles is not None:
        for c in np.round(circles[0]).astype(int):
            out.append((int(c[0]), int(c[1]), int(c[2])))
    out.sort(key=lambda t: t[0])
    return out


def main():
    ap = argparse.ArgumentParser(description="Hough 圆定位（1/2/3 号环）")
    ap.add_argument("--cam", type=int, default=0)
    ap.add_argument("--res", default="1280x720")
    ap.add_argument("--link", default="print", choices=["print", "serial", "udp"])
    ap.add_argument("--com", default="/dev/ttyAMA0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--udp-host", default="127.0.0.1")
    ap.add_argument("--udp-port", type=int, default=9001)
    ap.add_argument("--ring", type=int, default=1, help="起始目标环 1/2/3")
    ap.add_argument("--tol", type=float, default=8.0, help="偏差小于此像素算对准")
    ap.add_argument("--show", action="store_true", help="显示窗口")
    args = ap.parse_args()

    from link import Link
    lk = Link(args.link, com=args.com, baud=args.baud,
              host=args.udp_host, port=args.udp_port)
    print(f"通道：{lk.describe()}")

    cap = open_cam(args.cam)
    if args.res:
        w, h = args.res.lower().split("x")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(w))
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(h))

    target = args.ring
    last_send = 0.0
    print("按键：1/2/3 切环  0 停止  q 退出")

    while True:
        ok, frame = cap.read()
        if not ok:
            print("读不到帧")
            break

        # 串口命令（非阻塞）
        for cmd in lk.poll():
            c = cmd.strip().lower()
            if c.startswith("ring"):
                try:
                    target = int(c.split()[-1])
                    print(f"  [命令] 目标环 -> {target}")
                except Exception:
                    pass

        rings = detect_rings(frame)
        vis = frame.copy()
        cx0, cy0 = vis.shape[1] / 2.0, vis.shape[0] / 2.0

        # 画所有环 + 编号
        for i, (cx, cy, r) in enumerate(rings):
            idx = i + 1
            cv2.circle(vis, (cx, cy), r, (0, 255, 0), 2)
            cv2.circle(vis, (cx, cy), 3, (0, 0, 255), -1)
            cv2.putText(vis, str(idx), (cx - 10, cy - r - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)

        # 选目标
        sel = None
        if target and 1 <= target <= len(rings):
            sel = rings[target - 1]
            cv2.circle(vis, (sel[0], sel[1]), sel[2] + 6, (0, 0, 255), 2)

        now = time.time()
        if sel is None:
            if now - last_send > 0.1:
                lk.send("<<X,9999,Y,9999>>")
                last_send = now
        else:
            dx = int(round(sel[0] - cx0))
            dy = int(round(sel[1] - cy0))
            aligned = abs(dx) <= args.tol and abs(dy) <= args.tol
            if now - last_send > 0.05:
                lk.send(f"<<X,{dx},Y,{dy}>>")
                last_send = now
            txt = f"ring{target} dx={dx} dy={dy} {'OK' if aligned else ''}"
            cv2.putText(vis, txt, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 0) if aligned else (0, 200, 255), 2)

        # 画面中心十字
        cv2.drawMarker(vis, (int(cx0), int(cy0)), (0, 255, 0),
                       cv2.MARKER_CROSS, 30, 2)
        cv2.putText(vis, f"target ring {target}   found {len(rings)}",
                    (10, vis.shape[0] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (200, 200, 200), 1)

        if args.show:
            cv2.imshow("hough_rings", vis)
            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):
                break
            if k in (ord("0"), ord("1"), ord("2"), ord("3")):
                target = int(chr(k))
                print(f"  [按键] 目标环 -> {target}")

    cap.release()
    cv2.destroyAllWindows()
    lk.close()


if __name__ == "__main__":
    main()
