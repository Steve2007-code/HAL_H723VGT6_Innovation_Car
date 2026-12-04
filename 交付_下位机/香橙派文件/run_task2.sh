#!/usr/bin/env bash
# ============================================================================
#  run_task2.sh —— 香橙派 · 任务二「放置」一键启动
#
#  与 启动_任务二_放置.bat 一一对应（PC 版跑 zones_yolo.py + dial_v5.pt）：
#    这里跑 zones_yolo_pi.py + dial_v5.om（Ascend NPU）。
#
#  【和任务一的三处不同】
#    1. 模型：dial_v5 是 3 类（1/2/3 号盘），不是单类 material
#    2. 协议：<<N,号码,X,dx,Y,dy>> / 无盘 <<N,0,X,9999,Y,9999>>
#       （任务一是 <<X,dx,Y,dy>> / <<X,9999,Y,9999>>，下位机要分开解析）
#    3. 判据：盘心（红十）与画面中心（绿十）重合，容差默认 15px
#
#  【常见用法】
#    TASK2=1 bash start.sh              # 一键（自动选后端/串口/HDMI）★推荐
#    bash run_task2.sh                  # 直接跑（需已 conda activate base + CANN）
#    LINK=print bash run_task2.sh       # 只看不真发
#    BACKEND=onnx MODEL=dial_v5_opset11.onnx bash run_task2.sh   # 纯 CPU 保底
#    DIGIT_FROM=hybrid bash run_task2.sh   # 模型+模板互校（需现场重建模板）
#    CONF=0.30 bash run_task2.sh           # 盘号漏读时下调门槛
#
#  【NPU 路线前置（和 CPU 路线环境相反）】
#    conda activate base
#    source /usr/local/Ascend/ascend-toolkit/set_env.sh
#    SRC=dial_v5_opset11.onnx OUT=dial_v5 bash atc_convert.sh    # 先生成 dial_v5.om
# ============================================================================

set -u
cd "$(dirname "$0")" || exit 1

# ---- 显示：一律香橙派本地 HDMI（用户明确要求）------------------------------
export DISPLAY="${PI_DISPLAY:-:0}"

# ---- 摄像头号自动探测（同 run_task1.sh：别用板载 ISP 虚拟节点）-------------
detect_usb_cam() {
    command -v v4l2-ctl >/dev/null 2>&1 || return 0
    v4l2-ctl --list-devices 2>/dev/null | awk '
        /\(usb-/ { inusb=1; next }
        /^[^[:space:]]/ { inusb=0 }
        inusb && /\/dev\/video[0-9]+/ {
            d = $0
            gsub(/.*\/dev\/video/, "", d)
            gsub(/[^0-9].*/, "", d)
            if (d != "" && (best == "" || d+0 < best+0)) best = d
        }
        END { if (best != "") print best }
    '
}

if [ -n "${CAM:-}" ]; then
    CAM_FROM='手动指定'
else
    CAM="$(detect_usb_cam)"
    if [ -n "$CAM" ]; then
        CAM_FROM='自动探测(UVC)'
    else
        CAM=0
        CAM_FROM='回退默认(未探测到)'
    fi
fi

# ---- 与 启动_任务二_放置.bat 对齐 -----------------------------------------
COM="${COM:-/dev/ttyUSB0}"
BAUD="${BAUD:-115200}"
RES="${RES:-640x480}"          # MJPG 下 30fps；1280x720 只有约 10fps
FOURCC="${FOURCC:-MJPG}"
FPS="${FPS:-30}"
CONF="${CONF:-0.40}"           # bat: CONF=0.40
TOL="${TOL:-15}"               # bat: TOL=15（盘心-画面中心，像素）
DIGIT_FROM="${DIGIT_FROM:-model}"   # model / template / hybrid
LINK="${LINK:-serial}"
BACKEND="${BACKEND:-onnx}"
SHOW="${SHOW:-1}"
NO_REFINE="${NO_REFINE:-0}"    # 1=跳过盘心精修（更快，精度略降）

# 预处理开关（默认全关，画面正常就别开）
EXTRA=''
[ "${CLAHE:-0}" != '0' ] && EXTRA="$EXTRA --clahe"
[ "${WBGRAY:-0}" != '0' ] && EXTRA="$EXTRA --wb-gray"
if [ -n "${SOFTEXP:-}" ] && [ "${SOFTEXP}" != '1' ]; then
    EXTRA="$EXTRA --soft-exposure $SOFTEXP"
fi
[ "$NO_REFINE" = '1' ] && EXTRA="$EXTRA --no-refine"
# 料不会压盘时可关掉遮挡判断，省掉每帧两次全图 Lab 计算
[ "${NO_OCC:-0}" = '1' ] && EXTRA="$EXTRA --no-occlusion-check"

# 模型默认文件按后端选
case "$BACKEND" in
    pt)  MODEL="${MODEL:-dial_v5.pt}" ;;
    om)  MODEL="${MODEL:-dial_v5.om}" ;;
    *)   MODEL="${MODEL:-dial_v5_opset11.onnx}" ;;
esac

# 输入尺寸必须与 ONNX 导出/ATC 转换一致（dial_v5 是 640）
case "$MODEL" in
    *320*)  IMGSZ="${IMGSZ:-320}" ;;
    *256*)  IMGSZ="${IMGSZ:-256}" ;;
    *)      IMGSZ="${IMGSZ:-640}" ;;
esac

# ---- NPU 前置检查：早失败 --------------------------------------------------
if [ "$BACKEND" = "om" ]; then
    if ! python3 -c 'import acl' 2>/dev/null; then
        echo '[错误] BACKEND=om 需要 pyACL，当前 python3 里 import acl 失败。'
        echo '       先执行：'
        echo '         conda activate base'
        echo '         source /usr/local/Ascend/ascend-toolkit/set_env.sh'
        echo '       再跑本脚本。（CPU 路线反而是要 conda deactivate）'
        exit 1
    fi
    if [ ! -f "$MODEL" ]; then
        echo "[错误] 找不到 $MODEL —— 先跑一次："
        echo '         SRC=dial_v5_opset11.onnx OUT=dial_v5 bash atc_convert.sh'
        exit 1
    fi
fi

SHOW_ARG=(--no-show)
if [ "$SHOW" = "1" ]; then
    SHOW_ARG=(--show)
    if [ ! -S /tmp/.X11-unix/X0 ] && [ "$DISPLAY" = ":0" ]; then
        echo '[提示] DISPLAY=:0 但没检测到本地 X server；没接 HDMI 时'
        echo '       用 SHOW=0 bash run_task2.sh 走无窗口后台'
    fi
fi

echo '----------------------------------------------'
echo "  任务二 · 放置"
echo "  CAM    = $CAM  [$CAM_FROM]   ($RES $FOURCC ${FPS}fps)"
echo "  COM    = $COM  @ $BAUD"
echo "  BACKEND= $BACKEND  MODEL= $MODEL  IMGSZ= $IMGSZ"
if [ "$BACKEND" = "om" ]; then
    echo '  >> Ascend 310B4 NPU 推理（pyACL / dial_v5.om）'
fi
echo "  CONF=$CONF  TOL=${TOL}px  DIGIT_FROM=$DIGIT_FROM  LINK=$LINK"
echo "  SHOW   = $SHOW    DISPLAY = $DISPLAY"
echo '  协议 <<N,号码,X,dx,Y,dy>> / 无盘 <<N,0,X,9999,Y,9999>>'
echo '----------------------------------------------'

# ---- 启动前复位 ISP：把 AE 关死（同任务一，EXP_FIXED 默认 100）------------
if [ "${CAM_RESET:-1}" = "1" ] && command -v v4l2-ctl >/dev/null 2>&1; then
    case "$CAM" in
        /dev/*) DEV="$CAM" ;;
        *)      DEV="/dev/video${CAM}" ;;
    esac
    EXP_MIN="${EXP_MIN:-100}"     # ★ 停流护栏：<=80 会让 UVC 停流
    EXP_MAX="${EXP_MAX:-400}"
    EXP_FIXED="${EXP_FIXED:-100}" # 第十一轮平衡点：不振荡、不停流、不削顶
    EXP_FIXED="$(awk -v v="$EXP_FIXED" -v lo="$EXP_MIN" -v hi="$EXP_MAX" \
        'BEGIN{v+=0; if(v<lo)v=lo; if(v>hi)v=hi; printf "%d",v}')"
    export EXP_MIN EXP_MAX EXP_FIXED
    if [ -e "$DEV" ]; then
        CTRL_CORE="exposure_auto=1,exposure_auto_priority=0,gain=0,gamma=100,brightness=0,exposure_absolute=$EXP_FIXED"
        v4l2-ctl -d "$DEV" --set-ctrl="$CTRL_CORE" >/dev/null 2>&1 || true
        echo "  ISP 复位 $DEV：AE=手动  曝光=$EXP_FIXED  仅 core"
    else
        echo "  [提示] 找不到 $DEV，跳过 ISP 复位（python 里会再试一次）"
    fi
fi

exec python3 zones_yolo_pi.py \
    --backend "$BACKEND" --model "$MODEL" --imgsz "$IMGSZ" \
    --cam "$CAM" --res "$RES" --fourcc "$FOURCC" --fps "$FPS" \
    --conf "$CONF" --tol "$TOL" --digit-from "$DIGIT_FROM" \
    --link "$LINK" --com "$COM" --baud "$BAUD" \
    $EXTRA \
    "${SHOW_ARG[@]}"
