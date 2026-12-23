"""Web replay of a run directory: a stick figure and the joint curves, in one page.

No viewer library: the page is a single HTML file with a small canvas renderer, so the
NX can serve it offline and any laptop on the same network can open it. The 3D frames carry
the joint points computed here; the curves carry q and dq at the recording rate.
"""

import json
import socket
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

from .kinematics import ArmKinematics
from .report import load

LEG_Y = (0.0465, -0.0465, 0.0465, -0.0465)  # FL FR RL RR
LEG_X = (0.1934, 0.1934, -0.1934, -0.1934)


def _rot(axis, angle):
    c, s = np.cos(angle), np.sin(angle)
    if axis == "z":
        return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def leg_points(index, q):
    y, x = LEG_Y[index], LEG_X[index]
    p, r = np.array([x, y, 0.0]), np.eye(3)
    points = [p.copy()]
    r = r @ _rot("z", q[0])
    p = p + r @ np.array([0.0, 0.0955 * np.sign(y), 0.0])
    points.append(p.copy())
    r = r @ _rot("y", q[1])
    p = p + r @ np.array([0.0, 0.0, -0.213])
    points.append(p.copy())
    r = r @ _rot("y", q[2])
    p = p + r @ np.array([0.0, 0.0, -0.19])
    points.append(p.copy())
    return points


def frames(topics):
    if "/arm/state" in topics:
        legs, arm = topics["/legs/state"], topics["/arm/state"]
        tl = np.array([r["t"] for r in legs])
        ql = np.stack([r["q"] for r in legs])
        ta = np.array([r["t"] for r in arm])
        qa = np.stack([r["q"] for r in arm])
        qa = np.stack([np.interp(tl, ta, qa[:, j]) for j in range(6)], axis=1)
        return tl, np.hstack([ql, qa])
    state = topics["state"]
    return np.asarray(state["t"], dtype=np.float64), np.asarray(state["q"])


def build(directory):
    topics, source = load(directory)
    t, q = frames(topics)
    t = t - t[0]  # monotonic timestamps start at the run, not at 0
    kin = ArmKinematics()
    step = 2 if len(t) > 4000 else 1  # 100 Hz -> 50 Hz for the 3D frames
    out = []
    for i in range(0, len(t), step):
        pts = []
        for leg in range(4):
            pts.extend(leg_points(leg, q[i, 3 * leg : 3 * leg + 3]))
        origins = kin.evaluate(q[i, 12:])[2]
        pts.extend(list(o) for o in origins)
        pts.append(list(kin.tcp(q[i, 12:])))
        out.append([round(float(t[i]), 3), [[round(float(v), 4) for v in p] for p in pts]])
    curves = {
        "t": [round(float(x), 3) for x in t],
        "q": np.round(q, 4).tolist(),
        "dq": np.round(
            np.gradient(q, 0.01 if "/arm/state" in topics else 0.02, axis=0), 3
        ).tolist(),
    }
    return {"source": source, "frames": out, "curves": curves}


PAGE = """<!doctype html><meta charset="utf-8"><title>play_mimic_infer replay</title>
<style>
body{margin:0;background:#15191e;color:#e9e6df;font:13px/1.4 "Noto Sans CJK SC",system-ui,sans-serif;display:flex;height:100vh}
#left{flex:1;display:flex;flex-direction:column;min-width:0}
canvas{display:block;width:100%;flex:1;min-height:0}
#bar{display:flex;gap:.6em;align-items:center;padding:.55em .9em;border-top:1px solid #3a424c;flex-wrap:wrap}
button{background:#252b33;color:#e9e6df;border:1px solid #4a535e;border-radius:6px;padding:.3em .8em;cursor:pointer}
button.on{background:#e8501f;border-color:#e8501f}
#right{width:300px;border-left:1px solid #3a424c;padding:.6em;overflow:auto}
#right b{color:#ffb597}
#ticks{display:grid;grid-template-columns:repeat(3,1fr);gap:4px}
#ticks button{font-size:11px;padding:.2em}
input[type=range]{flex:1}
</style>
<canvas id="view"></canvas>
<div id="bar">
 <button id="play">▶</button>
 <input id="seek" type="range" min="0" max="1000" value="0">
 <span id="time">0.00 s</span>
 <button data-speed="0.25">0.25×</button><button data-speed="0.5">0.5×</button>
 <button data-speed="1" class="on">1×</button><button data-speed="2">2×</button>
</div>
<div id="right">
 <b>关节</b><div id="ticks"></div>
 <b style="display:block;margin-top:.8em">读数</b>
 <div id="read"></div>
 <b style="display:block;margin-top:.8em">拖动画面旋转，滚轮缩放</b>
</div>
<canvas id="plot" style="position:fixed;left:0;bottom:44px;height:180px;background:#101317"></canvas>
<script>
const NAMES=[...['FL','FR','RL','RR'].map(l=>['hip','thigh','calf'].map(j=>l+'_'+j)).flat(),...Array.from({length:6},(_,i)=>'arm'+(i+1))];
let D=null, i=0, playing=false, speed=1, sel=12, yaw=-0.7, pitch=0.35;
const view=document.getElementById('view'), plot=document.getElementById('plot');
const ctx=view.getContext('2d'), pctx=plot.getContext('2d');
fetch('data.json').then(r=>r.json()).then(d=>{D=d; size(); draw();});
function size(){for(const c of [view,plot]){c.width=c.clientWidth*devicePixelRatio;c.height=c.clientHeight*devicePixelRatio;}}
addEventListener('resize',()=>{size();draw();});
function proj(p){const cy=Math.cos(yaw),sy=Math.sin(yaw),cp=Math.cos(pitch),sp=Math.sin(pitch);
 const x=cy*p[0]-sy*p[1], y=sy*p[0]+cy*p[1]; return [x, y*sp+p[2]*cp];}
function draw(){ if(!D) return; const f=D.frames[i]; const w=view.width,h=view.height,ctx2=ctx;
 ctx2.clearRect(0,0,w,h); const s=Math.min(w,h)*1.6/1.2, ox=w/2, oy=h*0.62;
 const P=f[1].map(p=>{const q=proj(p);return [ox+q[0]*s, oy-q[1]*s];});
 ctx2.strokeStyle='#4a535e';ctx2.lineWidth=2;
 for(let L=0;L<4;L++){ctx2.beginPath();for(let k=0;k<4;k++){const p=P[L*4+k];k?ctx2.lineTo(...p):ctx2.moveTo(...p);}ctx2.stroke();}
 ctx2.strokeStyle='#ffb597';ctx2.beginPath();for(let k=0;k<7;k++){const p=P[16+k];k?ctx2.lineTo(...p):ctx2.moveTo(...p);}ctx2.stroke();
 ctx2.fillStyle='#ffb597';for(let k=16;k<23;k++){ctx2.beginPath();ctx2.arc(...P[k],3,0,7);ctx2.fill();}
 ctx2.fillStyle='#1f3a5f';ctx2.strokeStyle='#6f9ad0';
 const c=[[-0.19,-0.10,0.02],[0.19,-0.10,0.02],[0.19,0.10,0.02],[-0.19,0.10,0.02]].map(p=>{const q=proj(p);return [ox+q[0]*s,oy-q[1]*s];});
 ctx2.beginPath();c.forEach((p,k)=>k?ctx2.lineTo(...p):ctx2.moveTo(...p));ctx2.closePath();ctx2.fill();ctx2.stroke();
 document.getElementById('time').textContent=f[0].toFixed(2)+' s';
 document.getElementById('seek').value=Math.round(1000*i/(D.frames.length-1));
 const cq=D.curves; let j=Math.min(cq.t.length-1, cq.t.findIndex(x=>x>=f[0])); if(j<0)j=cq.t.length-1;
 document.getElementById('read').innerHTML='q <b>'+cq.q[j][sel].toFixed(3)+'</b> rad<br>dq <b>'+cq.dq[j][sel].toFixed(2)+'</b> rad/s';
 plotCurves(j);
}
function plotCurves(cursor){ if(!D) return; const c=D.curves, n=c.t.length, w=plot.width,h=plot.height;
 pctx.clearRect(0,0,w,h); const draw=(arr,color)=>{pctx.strokeStyle=color;pctx.lineWidth=1.2;pctx.beginPath();
  let lo=1e9,hi=-1e9; for(let k=0;k<n;k++){const v=arr[k][sel];lo=Math.min(lo,v);hi=Math.max(hi,v);}
  const span=Math.max(hi-lo,1e-3);
  for(let k=0;k<n;k+=1){const x=k/(n-1)*w, y=h-8-(arr[k][sel]-lo)/span*(h-16);k?pctx.lineTo(x,y):pctx.moveTo(x,y);}pctx.stroke();};
 draw(c.q,'#6f9ad0'); draw(c.dq,'#ffb597');
 const x=cursor/(n-1)*w; pctx.strokeStyle='#e8501f';pctx.beginPath();pctx.moveTo(x,0);pctx.lineTo(x,h);pctx.stroke();
}
document.getElementById('play').onclick=e=>{playing=!playing;e.target.textContent=playing?'❚❚':'▶';};
document.querySelectorAll('[data-speed]').forEach(b=>b.onclick=()=>{speed=+b.dataset.speed;document.querySelectorAll('[data-speed]').forEach(x=>x.classList.remove('on'));b.classList.add('on');});
document.getElementById('seek').oninput=e=>{i=Math.round(e.target.value/1000*(D.frames.length-1));draw();};
for(let k=0;k<18;k++){const b=document.createElement('button');b.textContent=NAMES[k];b.onclick=()=>{sel=k;document.querySelectorAll('#ticks button').forEach(x=>x.classList.remove('on'));b.classList.add('on');draw();};if(k===12)b.classList.add('on');document.getElementById('ticks').appendChild(b);}
view.onpointerdown=e=>{let lx=e.clientX,ly=e.clientY;const move=ev=>{yaw-=(ev.clientX-lx)*0.01;pitch+=(ev.clientY-ly)*0.01;pitch=Math.max(-1.5,Math.min(1.5,pitch));lx=ev.clientX;ly=ev.clientY;draw();};const up=()=>{removeEventListener('pointermove',move);removeEventListener('pointerup',up);};addEventListener('pointermove',move);addEventListener('pointerup',up);};
view.onwheel=e=>{e.preventDefault();};
let last=performance.now();
function tick(now){const dt=(now-last)/1000;last=now;if(D&&playing){i+=dt*speed/(D.frames.length>1?(D.frames[1][0]-D.frames[0][0]):0.02);if(i>=D.frames.length-1)i=0;draw();}requestAnimationFrame(tick);}
requestAnimationFrame(tick);
</script>"""


class Handler(BaseHTTPRequestHandler):
    data = b"{}"

    def do_GET(self):
        body = PAGE.encode() if self.path in ("/", "/index.html") else self.data
        kind = "text/html; charset=utf-8" if body[:1] == b"<" else "application/json"
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


def local_ip():
    """The address a browser on the same network opens.

    On the NX, gethostbyname(hostname) returns 127.0.1.1, which a laptop cannot reach.
    Connecting a UDP socket sends nothing; it only asks the route table for a source,
    first for the default route, then for the robot's internal net.
    """
    for target in ("8.8.8.8", "192.168.123.1"):
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            probe.connect((target, 9))
            ip = probe.getsockname()[0]
            if not ip.startswith("127."):
                return ip
        except OSError:
            pass
        finally:
            probe.close()
    return "127.0.0.1"


def run(args):
    Handler.data = json.dumps(build(args.dir)).encode()
    if not Handler.data or Handler.data == b"{}":
        raise SystemExit(f"{args.dir} 里没有可回放的数据")
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    ip = local_ip()
    print(f"回放：http://{ip}:{args.port}/    （{args.dir}，Ctrl-C 退出）", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0
