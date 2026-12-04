#!/usr/bin/env bash
# ============================================================================
#  start_workflow.sh —— workflow.py 的自启动包装
#
#  由 ~/.config/autostart/workflow.desktop 调用（图形登录后自动跑），
#  也可以手动 `./start_workflow.sh` 或 `./start_workflow.sh --serve 8080`。
#
#  它负责四件 workflow.py 自己不处理的事：
#    1. 等 USB 枚举（相机和 CH340 开机后要几秒才出现，早了会「没相机」退出）
#    2. 等 X server 起来（workflow.py 里 imshow 没包 try，X 没起会直接崩）
#    3. 加载 conda base + CANN（yolo_shim 走 yolo_backend 的 om 后端要靠它）
#    4. 单例锁（autostart 偶尔重入、或你手动又起一次时，第二个自动退出）
#
#  日志：/tmp/workflow.log   （超过 10MB 会在下次启动时清空）
# ============================================================================

set -u
cd "$(dirname "$0")" || exit 1

LOG=/tmp/workflow.log
# 日志太大就先清掉，免得无限膨胀
if [ -f "$LOG" ] && [ "$(stat -c%s "$LOG" 2>/dev/null || echo 0)" -gt 10485760 ]; then
    : > "$LOG"
fi
exec >>"$LOG" 2>&1
echo
echo "==================== $(date '+%F %T') 启动 ===================="
echo "[启动] 目录 $(pwd)"

# ---- 1. 等 USB 设备（相机 + 串口）------------------------------------------
if command -v v4l2-ctl >/dev/null 2>&1; then
    for i in $(seq 1 40); do
        if v4l2-ctl --list-devices 2>/dev/null | grep -q '(usb-'; then
            echo "[启动] USB 相机已枚举（等了 ${i}s）"
            break
        fi
        sleep 1
    done
    if ! v4l2-ctl --list-devices 2>/dev/null | grep -q '(usb-'; then
        echo "[警告] 等了 40s 仍没看到 USB 相机，继续尝试（workflow 里还会扫描）"
    fi
else
    echo "[警告] 没装 v4l2-ctl，跳过相机枚举等待"
    sleep 5
fi

# ---- 2. 等 X server（imshow 用）--------------------------------------------
for i in $(seq 1 30); do
    [ -S /tmp/.X11-unix/X0 ] && break
    sleep 1
done
export DISPLAY=:0
if [ -S /tmp/.X11-unix/X0 ]; then
    echo "[启动] X socket 就绪，DISPLAY=$DISPLAY"
else
    echo "[警告] 没等到 X socket；workflow 会因 imshow 失败而退出。"
    echo "       若你就是想无窗口跑，把 workflow.py 里 imshow 那段注掉，或改用 ssh 不起来。"
fi

# ---- 3. NPU 环境：conda base + CANN ---------------------------------------
if [ -f /usr/local/miniconda3/etc/profile.d/conda.sh ]; then
    # shellcheck disable=SC1091
    . /usr/local/miniconda3/etc/profile.d/conda.sh
    conda activate base
    echo "[启动] conda 环境：${CONDA_DEFAULT_ENV:-?}"
else
    echo "[警告] 没找到 /usr/local/miniconda3/etc/profile.d/conda.sh，pyACL 可能不可用"
fi
if [ -f /usr/local/Ascend/ascend-toolkit/set_env.sh ]; then
    # shellcheck disable=SC1091
    . /usr/local/Ascend/ascend-toolkit/set_env.sh
    echo "[启动] CANN 环境已加载"
else
    echo "[警告] 没找到 ascend-toolkit/set_env.sh，NPU 起不来，会退回 CPU"
fi
if python3 -c 'import acl' >/dev/null 2>&1; then
    echo "[启动] pyACL 可用 → yolo_shim 会走 om(NPU) 后端"
else
    echo "[警告] import acl 失败 → 会退回 onnx/CPU，帧率会很低"
fi

# ---- 4. 单例锁 --------------------------------------------------------------
exec 9>/tmp/workflow.lock
if ! flock -n 9; then
    echo "[启动] 已有实例在跑，本次退出（锁 /tmp/workflow.lock）"
    exit 0
fi

# ---- 5. 起主程序 ------------------------------------------------------------
echo "[启动] python3 workflow.py $*"
exec python3 workflow.py "$@"
