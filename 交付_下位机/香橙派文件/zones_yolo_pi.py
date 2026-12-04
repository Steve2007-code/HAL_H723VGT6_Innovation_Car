# -*- coding: utf-8 -*-
"""
zones_yolo_pi.py —— 香橙派 · 任务二「放置」实时视觉

从 PC 版 rwtwo.py（原名 zones_yolo.py）移植，业务逻辑保持一致：
YOLO 找盘 → refine_center 精求盘心 → 读盘号（模型/模板/混合）→
盘心与画面中心重合判定 → 串口发 <<N,号码,X,dx,Y,dy>>。

相对 PC 版的改动**全在平台适配上，业务一行没改**：
  1. cv2.CAP_DSHOW -> cv2.CAP_V4L2；默认 MJPG 640x480（USB2 带宽够 30fps，
     1280x720 只有约 10fps，且任务二只看盘心对准，不需要高分辨率）
  2. 曝光**不用 cap.set**（这颗 UVC 大半无效、还会把毒值写进固件）：
     改用 v4l2-ctl 整套锁 EXP_FIXED（默认 100；<=80 会停流，别往下调）
  3. 推理走 yolo_backend.Detector：om=NPU(最快) / onnx / pt / none
  4. 汉字与日志走 Linux；不再去 C:\\Windows\\Fonts 找字体
  5. 全小写单键；运行时不碰曝光时间，只调 brightness / gamma
  6. 断流重试 + 自动重开相机（MJPG 下 UVC 偶发 select() timeout）

协议（注意与任务一不同，多了号码字段）：
    <<N,号码,X,dx,Y,dy>>       对准；号码 = 1/2/3
    <<N,0,X,9999,Y,9999>>      无盘 / 未对准
    115200 8N1，无换行，收到 >> 即断帧

用法：
    bash run_task2.sh                              # NPU + 串口 + 本地 HDMI
    LINK=print bash run_task2.sh                   # 只看不真发
    BACKEND=onnx MODEL=dial_v5_opset11.onnx bash run_task2.sh
    python3 zones_yolo_pi.py --backend om --model dial_v5.om --link serial
"""

import argparse
import os
import time
from pathlib import Path

import cv2
import numpy as np

from link import Link
from refine_center import refine_center
from sixcolor import COLORS, label_of_lab, nearest_of_lab, to_lab
from yolo_backend import Detector
from zones import classify_digit


# ---------------------------------------------------------------- V4L2 控件
def dev_path(cam):
    """把 --cam 转成 /dev/videoN 绝对路径（v4l2-ctl 只认路径）。"""
    s = str(cam)
    if s.startswith('/dev/'):
        return s
    if s.isdigit():
        return '/dev/video' + s
    return '/dev/video0'


def v4l2_set_str(dev, ctrl):
    """整串喂给 v4l2-ctl --set-ctrl=，返回是否成功（合并成一条，少起进程）。"""
    import shutil
    import subprocess
    if shutil.which('v4l2-ctl') is None:
        return False
    try:
        r = subprocess.run(['v4l2-ctl', '-d', dev, '--set-ctrl=' + ctrl],
                           stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL,
                           timeout=2)
        return r.returncode == 0
    except Exception:
        return False


# 核心 ISP 控件；顺序有意义：exposure_auto=1 必须排最前，exposure_absolute 才生效
ISP_CORE = (
    ('exposure_auto', '1'),
    ('exposure_auto_priority', '0'),
    ('gain', '0'),
    ('gamma', '100'),
    ('brightness', '0'),
)


def isp_lock(dev, target):
    """整套 core 一次下发。

    绝不只写单个曝光控件——半配置会让固件重跑 3A 补偿、画面来回跳
    （2026-11-24 第三轮定论）。
    """
    pairs = [(k, target[k]) for k, _ in ISP_CORE]
    pairs.append(('exposure_absolute', target['exposure_absolute']))
    return v4l2_set_str(dev, ','.join('%s=%s' % (k, v) for k, v in pairs))


# ---------------------------------------------------------------- 盘号读法
def load_templates(path):
    p = Path(path)
    if not p.exists():
        return {}
    data = np.load(p)
    return {k: data[k] for k in data.files}


def read_digit(img, box, tpl, mode, model_cls, model_conf=1.0):
    """按 --digit-from 决定号码来源。返回 (号码, 相似度, 与模型是否一致)。

    两家不合时光看"模板相似度 > 0.35"不够——实测有模板把 2 读成 3、
    而模型 0.55 读对的情形。故 hybrid 下多比一层**谁的把握大**。
    """
    if mode == 'model' or not tpl:
        return model_cls, 1.0, True
    cx = (box[0] + box[2]) // 2
    cy = (box[1] + box[3]) // 2
    r = max(6, min(box[2] - box[0], box[3] - box[1]) // 2)
    name, score = classify_digit(img, (cx, cy, r), tpl)
    if not name:
        return model_cls, 0.0, True
    if name == model_cls:
        return name, score, True
    if mode == 'template':
        return name, score, False
    if score >= 0.55 and model_conf < 0.60:
        return name, score, False
    return model_cls, score, False


def centre_occluded(img, box, cx, cy, dC=12.0, dL=30.0):
    """盘心是否被料盖住——用"盘心 vs 盘外纸面"的相对比较。

    为何不直接看彩度：相机偏蓝时纸本身 C 就有 30，绝对阈值分不开。
    料压在盘心时，盘心相对盘外必然"突然变彩"或"突然变黑"：
        清洁盘实测  彩度差 -0.5~+2.1，明度差 3.8~21.7
        料压住实测  彩度差 +15.6~+63，明度差 +52（黑料）
    """
    x0, y0, x1, y1 = [int(v) for v in box]
    R = min(x1 - x0, y1 - y0) / 2.0
    if R < 12:
        return False
    H, W = img.shape[:2]
    yy, xx = np.mgrid[0:H, 0:W]
    d = np.hypot(xx - cx, yy - cy)
    inner = d < 0.35 * R
    outer = (d > 1.05 * R) & (d < 1.25 * R)
    if inner.sum() < 60 or outer.sum() < 60:
        return False
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32)
    L = lab[:, :, 0] * 100.0 / 255.0
    a = lab[:, :, 1] - 128.0
    b = lab[:, :, 2] - 128.0
    C = np.hypot(a, b)
    c_in, c_out = float(C[inner].mean()), float(C[outer].mean())
    l_in, l_out = float(L[inner].mean()), float(L[outer].mean())
    return (c_in - c_out > dC) or (l_out - l_in > dL)


def occluder_color(img, box, cx, cy, r_frac=0.30):
    """盘心被料压住时，认出压在上面那只料的颜色。

    只取盘心那一小块（半径 0.30R）——那里已被料填满，四周环线不进采样。
    先走规则判色；规则给不出（返回 None）时按最近色兜底。
    返回 (颜色号, 是否兜底, Lab)。
    """
    x0, y0, x1, y1 = [int(v) for v in box]
    R = min(x1 - x0, y1 - y0) / 2.0
    rad = max(6, int(R * r_frac))
    H, W = img.shape[:2]
    rx0, ry0 = max(0, int(cx) - rad), max(0, int(cy) - rad)
    rx1, ry1 = min(W, int(cx) + rad), min(H, int(cy) + rad)
    if rx1 - rx0 < 6 or ry1 - ry0 < 6:
        return None, True, None
    roi = img[ry0:ry1, rx0:rx1]
    lab = to_lab(roi).reshape(-1, 3)
    med = np.median(lab, axis=0)      # 中位数抗噪：反光点、阴影都不至于带歪
    cid = label_of_lab(med)
    guess = False
    if cid is None:
        cid, _de = nearest_of_lab(med)
        guess = True
    return cid, guess, med


def annotate(img, dials, tpl, mode, tol, do_refine=True, occ_check=True):
    """画框、盘心、对准靶。返回 (vis, pts, best)。

    pts 每项：(号码, cx, cy, 求心法, conf, 是否一致, 模型读作, ax, ay, 距离)
    """
    vis = img.copy()
    pts = []
    occ_pts = []          # 盘心被料盖住的盘：记料色，不报号、不作对准目标
    H, W = img.shape[:2]
    icx, icy = W / 2.0, H / 2.0
    cv2.drawMarker(vis, (int(icx), int(icy)), (0, 255, 0),
                   cv2.MARKER_CROSS, 30, 2)          # 绿十 = 画面中心
    best = None
    for (x0, y0, x1, y1, cf, c, mname) in dials:
        rc = refine_center(img, (x0, y0, x1, y1)) if do_refine else None
        if rc:
            cx, cy, how = rc
        else:
            cx, cy, how = (x0 + x1) / 2.0, (y0 + y1) / 2.0, 'box'
        if not (0 <= cx < W and 0 <= cy < H):
            continue                                 # 半个盘，放不了心，弃
        num, score, agree = read_digit(img, (x0, y0, x1, y1), tpl, mode,
                                       mname, cf)
        ax, ay = cx, cy                              # 对准点即盘心

        # 盘心被料盖住时数字看不见，模型给的是猜的：标灰、不报号、不作对准目标。
        # 判据是"盘心 vs 盘外纸面"的彩度/明度差（绝对阈值在偏色时会失灵）。
        if occ_check and centre_occluded(img, (x0, y0, x1, y1), cx, cy):
            occ_id, occ_guess, _lab = occluder_color(img, (x0, y0, x1, y1),
                                                     cx, cy)
            cname = COLORS.get(occ_id, '?') if occ_id else '?'
            d_occ = ((cx - icx) ** 2 + (cy - icy) ** 2) ** 0.5
            occ_pts.append((cname, occ_id, cx, cy, d_occ, occ_guess))
            cv2.rectangle(vis, (x0, y0), (x1, y1), (128, 128, 128), 2)
            cv2.drawMarker(vis, (int(cx), int(cy)), (0, 200, 255),
                           cv2.MARKER_CROSS, 18, 2)
            cv2.putText(vis, 'occ.%s%s' % (cname, '~' if occ_guess else ''),
                        (x0 + 4, max(16, y0 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 200, 255), 2)
            continue

        d = ((ax - icx) ** 2 + (ay - icy) ** 2) ** 0.5
        pts.append((str(num), cx, cy, how, cf, agree, str(mname), ax, ay, d))

        cv2.rectangle(vis, (x0, y0), (x1, y1), (0, 255, 0), 2)
        cv2.drawMarker(vis, (int(cx), int(cy)), (0, 0, 255),
                       cv2.MARKER_CROSS, 22, 2)      # 红十 = 盘心
        col = (0, 255, 0) if d <= tol else (0, 165, 255)
        cv2.drawMarker(vis, (int(ax), int(ay)), col,
                       cv2.MARKER_TILTED_CROSS, 26, 2)
        cv2.circle(vis, (int(ax), int(ay)), 8, col, 2)
        if agree:
            txt = '%s %.2f' % (num, cf)
        elif str(num) == str(mname):
            txt = '%s %.2f [tpl]' % (num, cf)
        else:
            txt = '%s!=model%s' % (num, mname)
        cv2.putText(vis, txt, (x0 + 4, max(16, y0 - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                    (0, 255, 255) if agree else (0, 0, 255), 2)
        if best is None or d < best[9]:
            best = pts[-1]
    return vis, pts, best, occ_pts


def main():
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser(description='香橙派 · 任务二放置实时视觉')

    # ---- 推理
    ap.add_argument('--backend', default='om',
                    choices=['om', 'onnx', 'cvdnn', 'pt', 'none'],
                    help='om=Ascend NPU(.om)、onnx=onnxruntime、pt=ultralytics')
    ap.add_argument('--model', default=str(here / 'dial_v5.om'))
    ap.add_argument('--weights', default=None,
                    help='兼容 PC 版写法；--backend pt 时等价于 --model')
    ap.add_argument('--imgsz', type=int, default=640,
                    help='必须与 ONNX/OM 导出时一致（dial_v5 是 640）')
    ap.add_argument('--conf', type=float, default=0.40,
                    help='置信度门槛，盘号漏读时下调，误检时上调')
    ap.add_argument('--iou', type=float, default=0.45)
    ap.add_argument('--threads', type=int, default=4)
    ap.add_argument('--device', type=int, default=0, help='NPU device id')
    ap.add_argument('--names', default=None,
                    help='类别名，逗号分隔；默认"类别 i -> 盘号 i+1"')

    # ---- 相机
    ap.add_argument('--cam', default='0')
    ap.add_argument('--res', default='640x480')
    ap.add_argument('--fourcc', default='MJPG')
    ap.add_argument('--fps', type=int, default=30)

    # ---- 业务
    ap.add_argument('--tol', type=float, default=15.0,
                    help='盘心与画面中心相差多少像素内算对准')
    ap.add_argument('--digit-from', default='model',
                    choices=['model', 'template', 'hybrid'])
    ap.add_argument('--tpl', default=str(here / 'zones_templates.npz'))
    ap.add_argument('--clahe', action='store_true', help='暗场景先拉对比再推理')
    ap.add_argument('--wb-gray', action=argparse.BooleanOptionalAction,
                    default=False, help='灰世界白平衡（换光偏色时才开）')
    ap.add_argument('--soft-exposure', type=float, default=1.0,
                    help='软件压暗倍数，如 0.6；像素已饱和时无效')
    ap.add_argument('--no-refine', action='store_true',
                    help='跳过盘心精修，直接用框心（更快，精度略降）')
    ap.add_argument('--no-occlusion-check', action='store_true',
                    help='关掉盘心遮挡判断（料不会压盘时关掉更省时）')
    ap.add_argument('--out', default=str(here / '_zones_pi.jpg'))

    # ---- 显示
    ap.add_argument('--show', dest='show', action='store_true', default=None)
    ap.add_argument('--no-show', dest='show', action='store_false')

    # ---- 链路
    ap.add_argument('--link', default='print',
                    choices=['print', 'udp', 'serial'])
    ap.add_argument('--com', default='/dev/ttyUSB0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--udp-host', default='127.0.0.1')
    ap.add_argument('--udp-port', type=int, default=9000)
    args = ap.parse_args()

    if args.weights and args.backend == 'pt':
        args.model = args.weights

    show = True if args.show is None else args.show
    if show:
        disp = os.environ.get('DISPLAY', '')
        if not disp:
            print('[提示] 没有 DISPLAY，自动转无窗口模式（只能看终端日志）')
            show = False

    # ---- 类别名映射：dial_v5 的 cls 0/1/2 就是 1/2/3 号盘
    if args.names:
        name_map = {i: s.strip() for i, s in enumerate(args.names.split(','))}
    else:
        name_map = {}

    def _name(c):
        return name_map.get(c, str(c + 1))

    # ---- 曝光（硬件侧固定，运行时不碰）
    exp_fixed = float(os.environ.get('EXP_FIXED', '100'))
    exp_min = float(os.environ.get('EXP_MIN', '100'))
    exp_max = float(os.environ.get('EXP_MAX', '400'))
    exp_fixed = max(exp_min, min(exp_max, exp_fixed))
    exp_lock = os.environ.get('EXP_LOCK', '1') != '0'

    dev = dev_path(args.cam)

    # ---- 相机
    v4l2 = getattr(cv2, 'CAP_V4L2', 200)
    cap = cv2.VideoCapture(dev, v4l2)
    if not cap.isOpened():
        cap = cv2.VideoCapture(args.cam)
    if not cap.isOpened():
        raise SystemExit('[错误] 相机打不开：%s\n'
                         '       查 ls /dev/video*，并用 v4l2-ctl --list-devices '
                         '确认哪个是 USB 摄像头（别用板载 ISP 虚拟节点）' % dev)

    w, h = [int(v) for v in str(args.res).lower().split('x')]
    if exp_lock:
        isp_target = {k: v for k, v in ISP_CORE}
        isp_target['exposure_absolute'] = '%d' % int(exp_fixed)
        ok = isp_lock(dev, isp_target)
        print('[ISP] 锁定 %s：exposure_auto=1(手动)  曝光=%d  %s'
              % (dev, int(exp_fixed), '[OK]' if ok else '[失败，检查 v4l2-ctl]'))
    else:
        print('[ISP] EXP_LOCK=0，不动任何曝光控件（仅对比测试用）')

    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*args.fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, args.fps)
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)     # 低延时与稳定性折中
    except Exception:
        pass

    # ---- 推理后端
    det = Detector(args.backend, args.model, args.imgsz,
                   conf=args.conf, iou=args.iou,
                   threads=args.threads, device_id=args.device)

    # ---- 模板（model 模式不加载）
    tpl = load_templates(args.tpl) if args.digit_from != 'model' else {}
    if args.digit_from != 'model':
        print('模板：%s（%d 个）' % (Path(args.tpl).name, len(tpl))
              if tpl else '无模板，退用模型类别')

    # ---- 预处理
    _clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) \
        if args.clahe else None

    def enhance(im):
        """顺序要紧：先白平衡，后拉对比。"""
        if args.wb_gray:
            f = im.astype(np.float32)
            b, g, r = (float(f[:, :, i].mean()) for i in range(3))
            k = (b + g + r) / 3.0
            f[:, :, 0] *= k / max(b, 1e-3)
            f[:, :, 1] *= k / max(g, 1e-3)
            f[:, :, 2] *= k / max(r, 1e-3)
            im = np.clip(f, 0, 255).astype(np.uint8)
        if args.soft_exposure != 1.0:
            im = np.clip(im.astype(np.float32) * args.soft_exposure,
                         0, 255).astype(np.uint8)
        if _clahe is not None:
            lab = cv2.cvtColor(im, cv2.COLOR_BGR2LAB)
            l, a, b2 = cv2.split(lab)
            lab = cv2.merge([_clahe.apply(l), a, b2])
            im = cv2.cvtColor(lab, cv2.COLOR_LAB2BGR)
        return im

    # ---- 链路
    lk = Link(args.link, host=args.udp_host, port=args.udp_port,
              com=args.com, baud=args.baud)
    print('信号通道：%s' % lk.describe())
    print('协议 <<N,号码,X,dx,Y,dy>>（无盘 <<N,0,X,9999,Y,9999>>）')
    print('对准判据：盘心与画面中心相距 <= %.0f px' % args.tol)
    if show:
        print('q 退出   s 存帧   b/v 亮度 -/+5   m/n gamma -/+5   g/h 增益 -/+5')
        print('（全小写单键；固定曝光=%d，运行时不碰曝光时间）' % int(exp_fixed))
        print('红十=盘心  绿十=画面中心  两者重合即对准')

    bri = 0.0
    gam = 100.0
    gai = 0.0
    if exp_lock:
        bri = float(isp_target['brightness'])
        gam = float(isp_target['gamma'])
        gai = float(isp_target['gain'])

    def apply_isp():
        if not exp_lock:
            return
        isp_target['brightness'] = '%d' % int(bri)
        isp_target['gamma'] = '%d' % int(gam)
        isp_target['gain'] = '%d' % int(gai)
        isp_lock(dev, isp_target)

    tx_gap = float(os.environ.get('TX_GAP', '0'))
    last_send = 0.0
    fps, prev = 0.0, time.time()
    miss = 0
    reopens = 0
    still_vis = None

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                # MJPG 下 UVC 偶发停流（cap_v4l select() timeout）：
                # 先小睡重试，连续失败就重开相机。
                miss += 1
                if miss <= 10:
                    time.sleep(0.1)
                    continue
                if reopens < 2:
                    reopens += 1
                    miss = 0
                    print('[采集] 连续读不到帧，重开相机（第 %d 次）' % reopens)
                    try:
                        cap.release()
                    except Exception:
                        pass
                    if exp_lock:
                        isp_lock(dev, isp_target)
                    cap = cv2.VideoCapture(dev, v4l2)
                    if not cap.isOpened():
                        cap = cv2.VideoCapture(args.cam)
                    cap.set(cv2.CAP_PROP_FOURCC,
                            cv2.VideoWriter_fourcc(*args.fourcc))
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
                    cap.set(cv2.CAP_PROP_FPS, args.fps)
                    if exp_lock:
                        isp_lock(dev, isp_target)
                    time.sleep(0.3)
                    continue
                print('读不到帧，相机重开仍失败，退出。')
                break
            miss = 0

            frame = enhance(frame)
            raw = det.predict_cls(frame)
            dials = [(x0, y0, x1, y1, cf, c, _name(c))
                     for (x0, y0, x1, y1, cf, c) in raw]
            vis, pts, best, occ = annotate(
                frame, dials, tpl, args.digit_from, args.tol,
                do_refine=not args.no_refine,
                occ_check=not args.no_occlusion_check)

            now = time.time()
            dt = now - prev
            prev = now
            if dt > 0:
                fps = 0.9 * fps + 0.1 * (1.0 / dt) if fps else 1.0 / dt

            g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            mn = float(g.mean())
            sat = float((g >= 250).mean() * 100.0)
            if mn < 80:
                warn = '  << 太暗:补光'
            elif sat > 15:
                warn = '  << 过曝(sat%.0f%%)' % sat
            elif mn > 235:
                warn = '  << 偏亮'
            else:
                warn = ''

            # ---------------- 发送
            sending = False
            if best is not None:
                num, cx, cy, how, cf, agree, mname, ax, ay, d = best
                icx, icy = vis.shape[1] / 2.0, vis.shape[0] / 2.0
                ix = int(round(ax - icx))
                iy = int(round(ay - icy))
                if d <= args.tol:
                    if now - last_send > tx_gap:
                        lk.send('<<N,%s,X,%d,Y,%d>>' % (num, ix, iy))
                        last_send = now
                    sending = True
                elif now - last_send > 0.10:          # 有盘未对准：10Hz 无效帧
                    lk.send('<<N,0,X,9999,Y,9999>>')
                    last_send = now
            elif now - last_send > 0.10:              # 一个盘也没检出
                lk.send('<<N,0,X,9999,Y,9999>>')
                last_send = now

            if show:
                cv2.putText(vis,
                            'fps %.1f  dials %d  occ %d  mean %.0f%s  '
                            'exp %.0f bri %.0f gam %.0f gain %.0f'
                            % (fps, len(pts), len(occ), mn, warn,
                               exp_fixed, bri, gam, gai),
                            (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                            (0, 0, 255), 2)
                if best is not None:
                    num, cx, cy, how, cf, agree, mname, ax, ay, d = best
                    ok_txt = 'ALIGNED' if d <= args.tol else 'd=%.0fpx' % d
                    txt = 'AIM %s号  %s' % (num, ok_txt)
                    if sending:
                        txt += '  >>> SEND'
                    cv2.putText(vis, txt, (10, 50),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                                (0, 255, 0) if d <= args.tol else (0, 165, 255), 2)
                else:
                    cv2.putText(vis, 'no dial', (10, 50),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (128, 128, 128), 2)
                still_vis = vis
                cv2.imshow('zones_yolo_pi  (q quit)', vis)
                k = cv2.waitKey(1) & 0xFF
            else:
                still_vis = None
                k = 0xFF

            if k in (ord('q'), 27):
                break
            elif k == ord('b'):
                bri = max(-64.0, bri - 5.0)
                apply_isp()
                print('  亮度 %.0f' % bri)
            elif k == ord('v'):
                bri = min(64.0, bri + 5.0)
                apply_isp()
                print('  亮度 %.0f' % bri)
            elif k == ord('m'):
                gam = max(72.0, gam - 5.0)
                apply_isp()
                print('  gamma %.0f' % gam)
            elif k == ord('n'):
                gam = min(500.0, gam + 5.0)
                apply_isp()
                print('  gamma %.0f' % gam)
            elif k == ord('g'):
                gai = max(0.0, gai - 5.0)
                apply_isp()
                print('  增益 %.0f' % gai)
            elif k == ord('h'):
                gai = min(100.0, gai + 5.0)
                apply_isp()
                print('  增益 %.0f' % gai)
            elif k == ord('s'):
                img_out = still_vis if still_vis is not None else vis
                cv2.imwrite(args.out, img_out)
                print('  已存 %s' % args.out)
                for (num, cx, cy, how, cf, agree, mname, ax, ay, d) in pts:
                    print('  %s 号  盘心 (%.1f,%.1f)  距中心 %.1fpx  法=%s'
                          % (num, cx, cy, d, how))
    except KeyboardInterrupt:
        print('\n收到 Ctrl+C，收工。')
    finally:
        try:
            det.close()
        except Exception:
            pass
        try:
            lk.close()
        except Exception:
            pass
        cap.release()
        if show:
            cv2.destroyAllWindows()
        print('共发出 %d 帧报文，失败 %d 次。' % (lk.sent, lk.errors))


if __name__ == '__main__':
    main()
