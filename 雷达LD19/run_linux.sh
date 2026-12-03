#!/usr/bin/env bash
# LD19 Viewer 启动脚本（Linux / Orange Pi AIpro）
# 用法： bash run_linux.sh [--port /dev/ttyUSB0]
#
# 说明：板子上常同时存在 ①miniconda 的 python ②系统的 /usr/bin/python3。
#       apt 装的 python3-pyqt5 只进系统 python，conda 环境里 import 不到，
#       所以这里自动挑一个"同时装了 PyQt5 和 pyserial"的解释器再启动。
set -e
cd "$(dirname "$0")"

# ---- 1. 挑解释器
cands=()
[ -n "${PYTHON:-}" ] && cands+=("$PYTHON")
cands+=("$(command -v python3 2>/dev/null)")
cands+=("/usr/bin/python3")
for v in 3.13 3.12 3.11 3.10 3.9 3.8; do
    cands+=("/usr/bin/python$v")
done

pick=""
for p in "${cands[@]}"; do
    [ -z "$p" ] && continue
    [ -x "$p" ] || continue
    if "$p" -c "import PyQt5, serial" >/dev/null 2>&1; then
        pick="$p"
        break
    fi
done

if [ -z "$pick" ]; then
    echo "============================================"
    echo " [x] 没找到同时装了 PyQt5 + pyserial 的 Python"
    echo "============================================"
    echo " 当前 python3 : $(command -v python3 2>/dev/null || echo 无)  $(python3 -V 2>&1)"
    echo " conda 环境  : ${CONDA_PREFIX:-无}"
    echo
    echo " 原因：apt 装的 python3-pyqt5 只对【系统 python】生效，"
    echo "       conda 环境里的 python 看不到它（最常见的一坑）。"
    echo
    echo " 任选一种："
    echo "   A) 用系统 python（推荐，不动 conda 环境）"
    echo "        sudo apt install -y python3-pyqt5 python3-serial fonts-noto-cjk"
    echo "        bash run_linux.sh      # 会自动选中 /usr/bin/python3"
    echo
    echo "   B) 装进当前 conda 环境"
    echo "        conda install -c conda-forge pyqt pyserial"
    echo
    echo " 也可手动指定： PYTHON=/usr/bin/python3 bash run_linux.sh"
    exit 1
fi

echo "[i] 解释器: $pick  ($("$pick" -V 2>&1))"

# ---- 2. 检查图形界面
if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    echo
    echo "[x] 当前没有图形界面（DISPLAY 未设置）。"
    echo "    三种查看方式："
    echo "      1) 接 HDMI 显示器，在桌面终端里运行"
    echo "      2) 电脑上 VNC 连过来："
    echo "         sudo apt install -y x11vnc && x11vnc -display :0 -localhost no -forever"
    echo "      3) SSH 带 X11 转发： ssh -X HwHiAiUser@orangepiaipro 再运行本脚本（慢）"
    exit 1
fi

# ---- 3. 部分板子 Wayland 下 Qt 需要显式指定 xcb
if [ -z "${QT_QPA_PLATFORM:-}" ] && [ -n "${DISPLAY:-}" ]; then
    export QT_QPA_PLATFORM=xcb
fi

exec "$pick" ld19_viewer.py "$@"
