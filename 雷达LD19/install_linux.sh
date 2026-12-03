#!/usr/bin/env bash
# LD19 Viewer —— Linux / Orange Pi AIpro 一键环境安装
# 用法： bash install_linux.sh
set -e

cd "$(dirname "$0")"

echo "============================================"
echo "  LD19 Viewer  环境安装 (Linux / aarch64)"
echo "============================================"
echo

if ! command -v python3 >/dev/null 2>&1; then
    echo "[x] 没找到 python3，先装： sudo apt install -y python3"
    exit 1
fi
echo "[i] Python: $(python3 -V 2>&1)"
echo "[i] 架构  : $(uname -m)"
echo

# ---- 依赖：优先用发行版包（aarch64 上 pip 装 PyQt5 经常没有可用 wheel）
echo "==> 安装系统依赖（需要 sudo 权限）"
sudo apt update
if sudo apt install -y python3-pyqt5 python3-serial fonts-noto-cjk; then
    echo "[ok] apt 安装完成（PyQt5 / pyserial / 中文字体）"
else
    echo "[!] apt 装 PyQt5 失败，改走 pip"
    sudo apt install -y python3-pip python3-dev
    pip3 install --upgrade pyserial
    pip3 install PyQt5 || {
        echo "[x] PyQt5 安装失败。Orange Pi AIpro 建议直接用官方镜像自带的"
        echo "    python3-pyqt5： sudo apt install -y python3-pyqt5"
        exit 1
    }
fi
echo

# ---- 串口权限：/dev/ttyUSB* 属于 dialout 组
if id -nG "$USER" | grep -qw dialout; then
    echo "[ok] 当前用户已在 dialout 组"
else
    echo "==> 把 $USER 加入 dialout 组（访问 /dev/ttyUSB* 需要）"
    sudo usermod -aG dialout "$USER"
    echo "[!] 需要注销重新登录（或重启）才生效"
fi
echo

# ---- 自检：注意 conda 环境和系统 python 是两套包
echo "==> 依赖自检"
echo "    当前 python3  : $(command -v python3 2>/dev/null || echo 无)  $(python3 -V 2>&1)"
echo "    系统 python3  : /usr/bin/python3  $(/usr/bin/python3 -V 2>&1)"
echo "    conda 环境    : ${CONDA_PREFIX:-无}"
echo

CHK='
import sys
print("  解释器   :", sys.executable)
for mod, name in (("PyQt5", "PyQt5"), ("serial", "pyserial")):
    try:
        m = __import__(mod)
        v = getattr(m, "__version__", "")
        if mod == "PyQt5":
            from PyQt5 import QtCore
            v = QtCore.QT_VERSION_STR
        print("  %-9s: %s" % (name, v or "OK"))
    except Exception as e:
        print("  %-9s: 缺失 -> %s" % (name, e))
try:
    import serial.tools.list_ports as lp
    ports = list(lp.comports())
    print("  串口     :", ", ".join(p.device for p in ports) if ports else "无")
    for p in ports:
        if "10C4:EA60" in (p.hwid or "").upper():
            print("  → 发现 CP210x（LD19）:", p.device)
except Exception as e:
    print("  串口枚举失败:", e)
'

echo "-- 系统 python --"
/usr/bin/python3 -c "$CHK" || true
echo
if [ "$(command -v python3)" != "/usr/bin/python3" ]; then
    echo "-- 当前 python3（可能是 conda，apt 的包在这里看不到）--"
    python3 -c "$CHK" || true
    echo
fi

# 判定：至少有一个解释器能同时 import PyQt5 和 serial
okpick=""
for p in "$(command -v python3 2>/dev/null)" /usr/bin/python3; do
    [ -z "$p" ] && continue
    [ -x "$p" ] || continue
    if "$p" -c "import PyQt5, serial" >/dev/null 2>&1; then okpick="$p"; break; fi
done

echo
if [ -n "$okpick" ]; then
    echo "[ok] 可用解释器: $okpick"
    echo "     直接运行： bash run_linux.sh   （会自动挑这个解释器）"
else
    echo "[x] 没有任何解释器同时具备 PyQt5 + pyserial"
    echo "    如果系统 python 那栏的 PyQt5 是「缺失」，说明 apt 没装上："
    echo "      sudo apt install -y python3-pyqt5 python3-serial"
    echo "    如果你只想用 conda 环境，那就装进 conda："
    echo "      conda install -c conda-forge pyqt pyserial"
fi

echo
echo "============================================"
echo " 安装结束。启动方式："
echo "   cd $(pwd)"
echo "   bash run_linux.sh                 # 自动挑可用解释器，推荐"
echo "   bash run_linux.sh --port /dev/ttyUSB0"
echo "============================================"
