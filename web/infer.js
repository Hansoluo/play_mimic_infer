const $ = id => document.getElementById(id);

$('simreset').onclick = async () => {
  try {
    await fetch('/api/reset_sim', {method: 'POST'});
  } catch {
    // the poll below shows the connection state
  }
};

async function poll() {
  try {
    const state = await (await fetch('/api/state', {cache: 'no-store'})).json();
    const phase = state.phase;
    $('sim').textContent =
      state.sim?.error ? 'MuJoCo 故障' :
      phase === 'fault' ? (state.fault || '故障') :
      phase === 'damped' ? '未站立' :
      state.enabled ? '推理运行中' : '已站立 · 待使能';
    $('sim').className = phase === 'fault' ? 'bad' : (state.enabled ? 'ok' : '');
  } catch {
    $('sim').textContent = '离线';
    $('sim').className = 'bad';
  }
  setTimeout(poll, 500);
}

poll();
