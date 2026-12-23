"""Read a run directory and report where the motion oscillates.

Numbers come from run.mcap; a directory with only trace.npz (50 Hz) still works for the
frequency and peak-to-peak columns, with the delay column left empty. The report is a
diagnostic: it names the joint, the frequency and the delay that a fix has to remove.
"""

import json
from pathlib import Path

import numpy as np

try:
    from mcap.reader import make_reader
except ImportError:
    make_reader = None

ARM = [f"arm{j}" for j in range(1, 7)]
LEGS = ["FL", "FR", "RL", "RR"]
LEG_JOINTS = [f"{leg}_{j}" for leg in LEGS for j in ("hip", "thigh", "calf")]


def _indexed(stream):
    topics = {}
    for _, channel, message in make_reader(stream).iter_messages():
        topics.setdefault(channel.topic, []).append(json.loads(message.data))
    return topics


def _linear(stream):
    """Read a recording whose writer never finished (the run was killed at close).

    Such a file has no footer, so McapReader.get_summary() reads the tail as a record and
    raises; NonSeekingReader walks the chunks from the start and recovers everything
    written. It raises EndOfFile at the truncated tail, after the last complete record.
    """
    from mcap.reader import NonSeekingReader

    topics = {}
    try:
        for _, channel, message in NonSeekingReader(stream).iter_messages(log_time_order=False):
            topics.setdefault(channel.topic, []).append(json.loads(message.data))
    except Exception:  # noqa: BLE001, S110 - the records before the cut are what the report reads
        pass
    return topics


def load(directory):
    directory = Path(directory)
    mcap = directory / "run.mcap"
    if mcap.exists() and make_reader is not None:
        try:
            with mcap.open("rb") as stream:
                topics = _indexed(stream)
        except Exception:  # noqa: BLE001 - unfinished file: fall back to a linear read
            topics = {}
        if not topics:
            with mcap.open("rb") as stream:
                topics = _linear(stream)
        if topics:
            return topics, "run.mcap"
    trace = directory / "trace.npz"
    if not trace.exists():
        raise SystemExit(f"{directory} 里没有 run.mcap 或 trace.npz")
    d = np.load(trace)
    rows = []
    for i in range(len(d["t"])):
        rows.append(
            {
                "t": float(d["t"][i]),
                "enabled": bool(d["enabled"][i]),
                "velocity": d["velocity"][i].tolist(),
                "goal": d["goal"][i].tolist(),
                "target": d["target"][i].tolist(),
                "q": (d["q"][i]).tolist(),
                "dq": (d["dq"][i]).tolist(),
            }
        )
    state = {"t": d["t"], "q": d["q"], "dq": d["dq"]}
    return {"policy": rows, "state": state}, "trace.npz"


def detrend(x):
    x = np.asarray(x, dtype=np.float64)
    if len(x) < 4:
        return x - x.mean()
    return x - np.polyval(np.polyfit(np.arange(len(x)), x, 1), np.arange(len(x)))


def dominant(x, dt):
    x = detrend(x)
    if len(x) < 8:
        return 0.0
    f = np.fft.rfftfreq(len(x), dt)
    p = np.abs(np.fft.rfft(x))
    return float(f[np.argmax(p[1:]) + 1])


def high_band_rms(x, dt, band=(5.0, 50.0)):
    x = detrend(x)
    f = np.fft.rfftfreq(len(x), dt)
    p = np.abs(np.fft.rfft(x)) / len(x)
    mask = (f >= band[0]) & (f <= band[1])
    return float(np.sqrt((p[mask] ** 2).sum() * 2))


def uniform(t, series, dt):
    """Resample each signal (1-D or 2-D, columns are joints) onto a uniform grid."""
    t = np.asarray(t, dtype=np.float64)
    grid = np.arange(t[0], t[-1], dt)
    out = []
    for s in series:
        s = np.asarray(s, dtype=np.float64)
        if s.ndim == 2:
            s = np.stack([np.interp(grid, t, s[:, j]) for j in range(s.shape[1])], axis=1)
        else:
            s = np.interp(grid, t, s)
        out.append(s)
    return grid, out


def hold_window(policy):
    t = np.array([r["t"] for r in policy])
    vel = np.array([r["velocity"] for r in policy])
    goal = np.array([r["goal"] for r in policy])
    enabled = np.array([r["enabled"] for r in policy], dtype=bool)
    change = np.r_[0.0, np.linalg.norm(np.diff(goal, axis=0), axis=1)]
    hold = enabled & (np.abs(vel).sum(1) < 1e-6) & (change < 1e-3)
    idx = np.flatnonzero(hold)
    if len(idx) < 20:
        idx = np.flatnonzero(enabled)[-max(20, len(idx)) :]
        return t[idx[0]], t[idx[-1]], False
    runs = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
    run = max(runs, key=len)[25:]  # skip the moment the goal stopped moving
    return t[run[0]], t[run[-1]], True


def joint_rows(topics):
    """Arm and leg state at 100 Hz, or the 50 Hz trace layout."""
    if "/arm/state" in topics and "/legs/state" in topics:
        arm = topics["/arm/state"]
        legs = topics["/legs/state"]
        ta = np.array([r["t"] for r in arm])
        tl = np.array([r["t"] for r in legs])
        q = np.stack([r["q"] for r in legs])
        dq = np.stack([r["dq"] for r in legs])
        grid, (qa, dqa) = uniform(
            ta, [np.stack([r["q"] for r in arm]), np.stack([r["dq"] for r in arm])], 0.01
        )
        arm_q = np.stack([np.interp(tl, grid, qa[:, j]) for j in range(6)], axis=1)
        arm_dq = np.stack([np.interp(tl, grid, dqa[:, j]) for j in range(6)], axis=1)
        return tl, np.hstack([q, arm_q]), np.hstack([dq, arm_dq]), "mcap"
    state = topics["state"]
    return np.asarray(state["t"]), np.asarray(state["q"]), np.asarray(state["dq"]), "npz"


def command_delay(topics, t_state, q_state):
    if "/arm/command" not in topics:
        return [None] * 6
    cmd = topics["/arm/command"]
    tc = np.array([r["t"] for r in cmd])
    pos = np.stack([r["pos"] for r in cmd])
    moving = np.r_[0.0, np.linalg.norm(np.diff(pos, axis=0), axis=1)] > 1e-4
    if moving.sum() < 20:
        return [None] * 6
    lo, hi = tc[moving][0], tc[moving][-1] + 0.2
    mask = (t_state >= lo) & (t_state <= hi)
    if mask.sum() < 30:
        return [None] * 6
    grid, (qc,) = uniform(tc[moving], [pos[moving]], 0.01)
    lags = []
    for j in range(6):
        a = detrend(qc[:, j])
        b = detrend(np.interp(grid, t_state[mask], q_state[mask, 12 + j]))
        # Below ~0.3 deg of motion the correlation follows drift, not the command, and
        # returns 150-250 ms of nonsense; leave the cell empty instead.
        if a.std() < 0.005 or b.std() < 0.005:
            lags.append(None)
            continue
        c = np.correlate(b, a, "full")
        lag = (np.argmax(c) - (len(a) - 1)) * 0.01
        lags.append(round(float(lag) * 1000.0, 1))
    return lags


def run(args):
    topics, source = load(args.dir)
    policy = topics.get("policy") or topics.get("/policy")
    lo, hi, is_hold = hold_window(policy)
    t, q, dq, kind = joint_rows(topics)
    mask = (t >= lo) & (t <= hi)
    if mask.sum() < 20:
        mask = np.ones(len(t), dtype=bool)
    dt = 0.01 if kind == "mcap" else 0.02
    names = LEG_JOINTS + ARM
    stats = {}
    print(
        f"日志 {args.dir}（{source}，{kind}）  窗口 {lo:.2f}-{hi:.2f} s"
        f"（{'目标静止' if is_hold else '无静止段，用末段'}）"
    )
    period = np.diff([r["t"] for r in policy if r["enabled"]]) * 1000.0
    if len(period):
        latency = [r["latency_ms"] for r in policy if r["enabled"] and "latency_ms" in r]
        tail = f" · 反馈到指令 {np.median(latency):.1f} ms" if latency else ""
        print(
            f"控制周期 中位 {np.median(period):.1f} ms · 95% {np.percentile(period, 95):.1f} ms{tail}"
        )
    print(
        f"{'关节':10s} {'峰峰':>9s} {'主频Hz':>7s} {'dq std':>8s} {'高频dq':>8s} {'跟踪误差':>8s} {'延迟ms':>8s}"
    )
    delays = command_delay(topics, t, q)
    for i, name in enumerate(names):
        x = q[mask, i]
        pp = float(np.ptp(detrend(x)))
        f = dominant(x, dt)
        d = float(dq[mask, i].std())
        hf = high_band_rms(dq[mask, i], dt)
        track = None
        if i >= 12 and policy and all("target" in r for r in policy[:1]):
            tp = np.array([r["t"] for r in policy])
            tg = np.stack([r["target"] for r in policy])
            local = mask & (t >= tp[0]) & (t <= tp[-1])
            if local.sum() > 10:
                target = np.interp(t[local], tp, tg[:, i])
                track = float(np.abs(target - q[local, i]).mean())
        delay = delays[i - 12] if i >= 12 else None
        stats[name] = {
            "pp": pp,
            "hz": f,
            "dq_std": d,
            "hf_dq": hf,
            "track": track,
            "delay_ms": delay,
        }
        track_s = f"{track:8.3f}" if track is not None else "       -"
        delay_s = f"{delay:8.1f}" if delay is not None else "       -"
        print(f"{name:10s} {pp:9.4f} {f:7.2f} {d:8.3f} {hf:8.3f} {track_s} {delay_s}")
    out = Path(args.dir) / "report.json"
    out.write_text(
        json.dumps(
            {"window": [lo, hi], "hold": is_hold, "source": source, "joints": stats}, indent=1
        )
    )
    print(f"\n已写 {out}")
    peak = max((v["hf_dq"], k) for k, v in stats.items() if k in ARM)
    print(f"臂高频速度最大：{peak[1]}（{peak[0]:.3f} rad/s），先查这一路的 dq 与延迟")
    return 0
