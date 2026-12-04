# -*- coding: utf-8 -*-
"""apply91:
   1) 关掉机械臂动作(只跑路线): TASK_ENABLE_ARM_ACTIONS = 0
      dry 模式下跳过"必须有任务码"的拦截, 方便只跑 R1 看朝向
   2) 铁轨仿真器.html: 追加"任务点到达朝向"面板 + 方向箭头
      (不修改原有代码, 只在 </body> 前插入独立脚本)
"""
import os

INC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'inc')
SRC = os.path.join('HAL_H723VGT6_Innovation_Car', 'MDK-ARM', 'USER', 'src')
HTML = r'工创地图\铁轨仿真器.html'


def load(p):
    raw = open(p, 'rb').read()
    return raw, b'\r\n' in raw


def save(p, t, crlf):
    if crlf:
        t = t.replace('\r\n', '\n').replace('\n', '\r\n')
    open(p, 'wb').write(t.encode('gbk'))


def rep(t, a, b, tag):
    if t.count(a) != 1:
        raise SystemExit('%s anchor=%d' % (tag, t.count(a)))
    return t.replace(a, b, 1)


# ---------- 1) Task.h: 关动作 ----------
p = os.path.join(INC, 'Task.h')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
t = rep(t, '#define TASK_ENABLE_ARM_ACTIONS   1',
        '#define TASK_ENABLE_ARM_ACTIONS   0   /* 0 = 只跑路线不动机械臂(调朝向用) */', 'h1')
save(p, t, crlf)
print('Task.h: TASK_ENABLE_ARM_ACTIONS = 0')

# ---------- 2) Task.c: dry 模式跳过任务码拦截 ----------
p = os.path.join(SRC, 'Task.c')
raw, crlf = load(p)
t = raw.replace(b'\r\n', b'\n').decode('gbk')
OLD = '    if ((n == 4u || n == 5u || n == 7u || n == 8u) && !Task_MissionOK())'
NEW = ('#if TASK_ENABLE_ARM_ACTIONS\n'
       '    if ((n == 4u || n == 5u || n == 7u || n == 8u) && !Task_MissionOK())\n'
       '#else\n'
       '    if (0)      /* dry 模式(不动机械臂): 不拦截, 方便只跑路线调朝向 */\n'
       '#endif')
t = rep(t, OLD, NEW, 'c1')
save(p, t, crlf)
print('Task.c: dry 模式跳过任务码拦截')

# ---------- 3) HTML 追加面板 ----------
raw = open(HTML, 'rb').read()
crlf = b'\r\n' in raw
h = raw.replace(b'\r\n', b'\n').decode('utf-8')

SCRIPT = r'''
<!-- ===== 任务点到达朝向(到达时的车头方向) ===== -->
<div style="position:fixed;left:8px;bottom:8px;background:#1b1b28ee;border:1px solid #3a3a55;
            border-radius:6px;padding:6px 8px;font:12px/1.5 Consolas,monospace;color:#cfcfe0;z-index:9999">
  <div style="font-weight:700;margin-bottom:4px;color:#fff">任务点到达朝向 (0°=+X, 逆时针)</div>
  <div id="hxList"></div>
</div>
<script>
(function () {
  function ang(ax, ay, bx, by) {
    var d = Math.atan2(by - ay, bx - ax) * 180 / Math.PI;
    return d;
  }
  function wrap(d) { while (d > 180) d -= 360; while (d <= -180) d += 360; return d; }
  function render() {
    var box = document.getElementById('hxList');
    if (!box || typeof tasks === 'undefined' || !tasks.length) return;
    var out = '', i, n = tasks.length, arriv, leave, t, prev, next;
    for (i = 0; i < n; i++) {
      t = tasks[i];
      prev = tasks[(i - 1 + n) % n];
      next = tasks[(i + 1) % n];
      arriv = (i === 0) ? null : wrap(ang(prev.x, prev.y, t.x, t.y));
      leave = (i === n - 1) ? null : wrap(ang(t.x, t.y, next.x, next.y));
      out += '<div>#' + (i + 1) + ' (' + t.x + ',' + t.y + ')  ' +
             '到达 <b style="color:#7ee">' + (arriv === null ? '—' : arriv.toFixed(1) + '°') + '</b>' +
             '　离开 <span style="color:#ea7">' + (leave === null ? '—' : leave.toFixed(1) + '°') + '</span></div>';
    }
    box.innerHTML = out;
  }
  /* 拖动任务点后自动刷新 */
  setInterval(render, 500);
  render();
})();
</script>
'''

if '任务点到达朝向' not in h:
    if '</body>' in h:
        h = h.replace('</body>', SCRIPT + '\n</body>', 1)
    else:
        h = h + SCRIPT
    open(HTML, 'wb').write(h.replace('\n', '\r\n').encode('utf-8') if crlf else h.encode('utf-8'))
    print('HTML: 已追加"任务点到达朝向"面板')
else:
    print('HTML: 面板已存在')
