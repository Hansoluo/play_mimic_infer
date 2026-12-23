const $ = id => document.getElementById(id);
const all = selector => document.querySelectorAll(selector);
let ws, state, serial = 0, lastState = 0, hold = null;
const pending = new Map();
const fixedDisabled = new Set(all('[data-key="A"],[data-key="D"]'));

const HOLD_KEYS = {KeyQ: 'Q', KeyW: 'W', KeyE: 'E', KeyS: 'S'};
const TAP_KEYS = {
  KeyI: 'I', KeyK: 'K', KeyJ: 'J', KeyL: 'L', KeyU: 'U', KeyO: 'O', KeyG: 'G', Space: 'SPACE',
};
const ACTIONS = {KeyZ: '[data-body=stand]', KeyC: '[data-body=down]'};

function log(text, style = '') {
  const line = document.createElement('div');
  const stamp = document.createElement('time');
  stamp.textContent = new Date().toLocaleTimeString('zh-CN', {hour12: false});
  line.className = style;
  line.append(stamp, text);
  $('log').prepend(line);
  if ($('log').childElementCount > 120) $('log').lastChild.remove();
}

function send(cmd, args = {}, label = '') {
  if (ws?.readyState !== WebSocket.OPEN) return;
  const id = ++serial;
  if (label) pending.set(id, label);
  ws.send(JSON.stringify({id, cmd, args}));
}

function keyDown(name) { send('key', {name, down: true}); }
function keyUp(name) { send('key', {name, down: false}); }

function startHold(name, button = null) {
  if (hold) stopHold();
  if (button) button.classList.add('active');
  keyDown(name);
  const timer = setInterval(() => keyDown(name), 90);
  hold = {key: name, button, timer};
}

function stopHold(sendUp = true) {
  if (!hold) return;
  clearInterval(hold.timer);
  hold.button?.classList.remove('active');
  if (sendUp) keyUp(hold.key);
  hold = null;
}

function render(s) {
  state = s;
  const fault = s.fault || '';
  const phase = s.phase;
  $('conn').textContent = '在线';
  $('conn').className = '';
  $('mode').textContent =
    phase === 'fault' ? (fault === 'estop' ? '急停中' : '故障') :
    phase === 'damped' ? '未站立' :
    s.enabled ? '真机 · 已使能' : '真机 · 已站立';
  $('mode').className = phase === 'fault' ? 'bad' : '';
  const level = s.battery != null ? Math.max(0, Math.min(100, Number(s.battery))) : null;
  $('battery').innerHTML = level == null ? '<i class="batt"></i>—' :
    '<i class="batt"><i style="width:' + level + '%"></i></i>' + level + '%';
  const cam = s.camera || {};
  $('rgb').textContent = cam.connected ? 'RGB · ' + cam.width + '×' + cam.height : 'RGB 离线';
  $('rgb').className = cam.connected ? 'ok' : 'bad';
  const sim = s.sim || {};
  $('sim').textContent = sim.error ? 'MuJoCo 故障' : (sim.ok ? 'MuJoCo ' + (sim.active ? '运行' : '暂停') : 'MuJoCo 加载中');
  $('sim').className = sim.error ? 'bad' : '';
  $('pose').textContent = s.arm_available ? '关节反馈' : ('机械臂静态 · ' + (s.arm_reason || ''));
  $('source').textContent = cam.connected ? 'Go2' : '';
  $('warning').textContent = [...(s.warnings || []), fault].filter(Boolean).join(' · ');
  const v = s.velocity || [0, 0, 0];
  $('velocity').textContent = 'X ' + v[0].toFixed(2) + '   Yaw ' + v[2].toFixed(2) + ' rad/s';
  $('sport').textContent = phase === 'damped' ? '阻尼' : phase === 'fault' ? (fault || '故障') :
    (s.enabled ? '策略使能' : '站立保持');
  const g = s.goal || [0, 0, 0];
  $('tcp').textContent = s.tcp ? ('TCP ' + s.tcp.map(x => (x * 1000).toFixed()).join(' / ') +
    ' mm　目标 ' + g.map(x => (x * 1000).toFixed()).join(' / ') + ' mm') : '无末端反馈';
  $('preset').textContent = s.arm_available ? '在线' : '离线';

  const running = phase === 'running';
  const canDrive = running && s.enabled;
  $('enable').disabled = phase === 'fault';
  $('enable').textContent = s.enabled ? '退出模型控制' : '启动模型控制';
  $('enable').title = phase === 'damped' ? '斜坡站立 → 使能模型推理' : '';
  $('reset').disabled = phase !== 'fault';
  $('estop').disabled = false;

  for (const button of all('#body [data-key]')) {
    if (fixedDisabled.has(button)) continue;
    if (button.dataset.key === 'SPACE') button.disabled = !running;
    else button.disabled = !canDrive;
  }
  for (const button of all('#arm [data-key]')) {
    button.disabled = button.dataset.key === 'G' ?
      !(running && !s.enabled && s.arm_available) :
      !(canDrive && s.arm_available);
  }
  all('[data-body=stand]').forEach(b => b.disabled = phase !== 'damped' || s.enabled);
  all('[data-body=down]').forEach(b => b.disabled = !running || s.enabled);
  $('simreset').disabled = false;
  if (!canDrive) stopHold(false);
}

function offline() {
  stopHold(false);
  state = null;
  pending.clear();
  all('button:not(#clear)').forEach(b => b.disabled = true);
  $('conn').textContent = '已断开';
  $('conn').className = 'bad';
  $('warning').textContent = '连接断开 · 控制已停止';
  for (const id of ['rgb', 'sim', 'sport', 'velocity', 'tcp', 'preset', 'pose', 'mode']) {
    $(id).textContent = '—';
  }
  $('battery').innerHTML = '<i class="batt"></i>—';
}

function connect() {
  ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws');
  const socket = ws;
  socket.onmessage = event => {
    if (socket !== ws || socket.readyState !== WebSocket.OPEN) return;
    const msg = JSON.parse(event.data);
    if (msg.state) {
      lastState = performance.now();
      render(msg.state);
      return;
    }
    const label = pending.get(msg.id);
    pending.delete(msg.id);
    if (msg.ok) { if (label) log(label + ' · 已受理', 'ok'); }
    else log(msg.message || '操作失败', 'bad');
  };
  socket.onclose = () => {
    if (socket !== ws) return;
    offline();
    setTimeout(connect, 1500);
  };
}

for (const button of all('#body [data-key]')) {
  const name = button.dataset.key;
  if (['Q', 'W', 'E', 'S'].includes(name)) {
    button.onpointerdown = e => {
      if (button.disabled || !e.isPrimary || e.button !== 0) return;
      e.preventDefault();
      button.setPointerCapture(e.pointerId);
      startHold(name, button);
    };
    for (const event of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      button.addEventListener(event, () => { if (hold?.button === button) stopHold(); });
    }
  } else {
    button.onclick = () => { if (!button.disabled) send('key', {name, down: true}, button.title || name); };
  }
}

const AXES = [
  ['X', 'I', '+'], ['Y', 'J', '+'], ['Z', 'U', '+'],
  ['X', 'K', '−'], ['Y', 'L', '−'], ['Z', 'O', '−'],
];
for (const [axis, key, sign] of AXES) {
  const button = document.createElement('button');
  button.dataset.key = key;
  button.innerHTML = '<span>' + axis + ' ' + sign + '</span><kbd>' + key + '</kbd>';
  button.onclick = () => {
    if (!button.disabled) send('key', {name: key, down: true}, '末端 ' + axis + ' ' + sign);
  };
  $('axes').append(button);
}

all('[data-body=stand]').forEach(b => b.onclick = () => {
  if (!b.disabled) send('stand', {}, '站立');
});
all('[data-body=down]').forEach(b => b.onclick = () => {
  if (!b.disabled) send('down', {}, '卧倒');
});
$('enable').onclick = () => {
  if (!state) return;
  if (state.enabled) {
    send('disable', {}, '锁定');
  } else if (confirm('确认现场安全、急停可用后启动模型控制（斜坡站立 → 使能模型推理）？')) {
    send('start', {confirm: true}, '启动模型控制');
  }
};
$('estop').onclick = () => send('estop', {}, '软件急停');
$('simreset').onclick = () => send('reset_sim', {}, '重置仿真');
$('reset').onclick = () => {
  if (confirm('确认故障已排除，解除急停并回到阻尼状态？')) {
    send('clear_fault', {confirm: true}, '复位');
  }
};
$('clear').onclick = () => $('log').replaceChildren();

window.addEventListener('keydown', e => {
  if (e.repeat || e.ctrlKey || e.metaKey || e.altKey) return;
  const action = ACTIONS[e.code] && document.querySelector(ACTIONS[e.code]);
  if (action) {
    e.preventDefault();
    if (!action.disabled) action.click();
    return;
  }
  const tap = TAP_KEYS[e.code];
  if (tap) {
    e.preventDefault();
    if (tap === 'G' && document.querySelector('[data-key="G"]')?.disabled) return;
    if (!hold) send('key', {name: tap, down: true}, '按键 ' + tap);
    return;
  }
  const held = HOLD_KEYS[e.code];
  if (!held) return;
  e.preventDefault();
  if (hold || !state) return;
  const button = document.querySelector('[data-key="' + held + '"]');
  if (button?.disabled) return;
  startHold(held, button);
});
window.addEventListener('keyup', e => {
  const held = HOLD_KEYS[e.code];
  if (held && hold?.key === held) {
    e.preventDefault();
    stopHold();
  }
});
for (const event of ['blur', 'pagehide']) {
  window.addEventListener(event, () => {
    if (hold) stopHold();
    if (state?.phase === 'running') send('key', {name: 'SPACE', down: true});
  });
}
document.addEventListener('visibilitychange', () => {
  if (document.hidden) stopHold();
});

async function video() {
  try {
    if (!state?.camera?.connected) throw Error();
    const response = await fetch('/frame', {cache: 'no-store', signal: AbortSignal.timeout(2500)});
    if (!response.ok) throw Error();
    const url = URL.createObjectURL(await response.blob());
    const img = $('cam');
    URL.revokeObjectURL(img.src);
    img.src = url;
    await img.decode();
    img.hidden = false;
    $('offline').hidden = true;
  } catch {
    $('cam').hidden = true;
    $('offline').hidden = false;
  } finally {
    setTimeout(video, 80);
  }
}

setInterval(() => {
  if (state && performance.now() - lastState > 1500) {
    offline();
    ws?.close();
  }
}, 250);

document.querySelector('figure').addEventListener('click', e => {
  e.currentTarget.classList.toggle('zoom');
});

offline();
connect();
video();
