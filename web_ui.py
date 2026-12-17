"""Small built-in web page for fpv-osd: live OSD view, status and settings.

Open http://<pi-address>:8080 from a phone or laptop on the same Wi-Fi.
Settings are saved to config.json next to the program; saving restarts the program
(systemd brings it back in ~2 s) so every option takes effect the same way.
"""
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2

CONFIG = Path(__file__).resolve().parent / "config.json"

# options the page may change (argparse dest names); everything else stays command-line only
EDITABLE = ["video", "std", "conf", "classes", "threads", "no_ai", "uart", "baud", "proto", "size", "fps",
            "cells", "horizon", "stream", "stream_kbps", "lock_ch", "sel_ch", "follow", "follow_ch", "follow_speed", "follow_yaw", "follow_pitch"]

GROUPS = [("Camera", ["video", "std", "size", "fps"]),
          ("Video out (Mission Planner / QGC)", ["stream", "stream_kbps"]),
          ("AI detection", ["no_ai", "conf", "classes", "threads"]),
          ("Flight controller", ["uart", "baud", "proto", "cells", "horizon"]),
          ("Target lock & follow", ["lock_ch", "sel_ch", "follow", "follow_ch", "follow_speed", "follow_yaw", "follow_pitch"])]


def load_config():
    try:
        return json.loads(CONFIG.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def schema(parser):
    """Form fields generated from the argparse options."""
    out = {}
    for act in parser._actions:  # noqa: SLF001
        if act.dest not in EDITABLE:
            continue
        if act.nargs == 0:
            kind = "bool"
        elif act.choices:
            kind = "choice"
        elif act.type in (int, float):
            kind = act.type.__name__
        else:
            kind = "str"
        out[act.dest] = {"kind": kind, "choices": list(act.choices or []), "help": act.help or "",
                         "flag": act.option_strings[0], "default": act.default}
    return out


PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#05080d"><title>fpv-osd cockpit</title>
<style>
:root{--bg:#05080d;--panel:rgba(14,22,32,.72);--line:rgba(120,220,255,.18);--cy:#3fe0ff;--cy2:#0aa5c8;
--ok:#4dff9a;--warn:#ffc93d;--bad:#ff4d5e;--txt:#d8f3ff;--dim:#6f8ea0}
*{box-sizing:border-box}html,body{margin:0;height:100%;background:radial-gradient(1200px 700px at 70% -10%,#0c2233 0,#05080d 60%);
color:var(--txt);font:14px/1.35 "Segoe UI",system-ui,sans-serif;-webkit-tap-highlight-color:transparent}
.mono{font-family:"JetBrains Mono","Cascadia Mono",Consolas,monospace;font-variant-numeric:tabular-nums}
header{display:flex;align-items:center;gap:10px;padding:10px 16px;border-bottom:1px solid var(--line);
background:linear-gradient(90deg,rgba(63,224,255,.08),transparent)}
.logo{font-weight:700;letter-spacing:.18em;color:var(--cy);text-shadow:0 0 12px rgba(63,224,255,.6)}
.pill{padding:3px 10px;border:1px solid var(--line);border-radius:99px;font-size:12px;letter-spacing:.06em;color:var(--dim)}
.pill.ok{color:var(--ok);border-color:rgba(77,255,154,.4)}.pill.warn{color:var(--warn);border-color:rgba(255,201,61,.4)}
.pill.bad{color:var(--bad);border-color:rgba(255,77,94,.5);animation:pulse 1s infinite}
@keyframes pulse{50%{opacity:.45}}
.grow{flex:1}
main{display:grid;grid-template-columns:minmax(0,1fr) 360px;gap:14px;padding:14px;max-width:1500px;margin:auto}
@media(max-width:980px){main{grid-template-columns:1fr}}
.stage{position:relative;border-radius:14px;overflow:hidden;border:1px solid var(--line);background:#000;
box-shadow:0 0 0 1px rgba(63,224,255,.05),0 20px 60px rgba(0,0,0,.6)}
.stage img{display:block;width:100%;cursor:crosshair}
.stage:after{content:"";position:absolute;inset:0;pointer-events:none;
background:repeating-linear-gradient(0deg,rgba(255,255,255,.025) 0 1px,transparent 1px 3px)}
.tele{display:grid;grid-template-columns:repeat(8,1fr);gap:8px;margin-top:10px}@media(max-width:700px){.tele{grid-template-columns:repeat(4,1fr)}}
.chip{background:var(--panel);border:1px solid var(--line);border-radius:8px;padding:4px 9px;min-width:64px}
.chip b{display:block;font-size:17px;color:var(--txt)}.chip small{font-size:10px;letter-spacing:.14em;color:var(--dim)}
.ping{position:absolute;width:46px;height:46px;margin:-23px 0 0 -23px;border:2px solid var(--cy);border-radius:50%;
pointer-events:none;animation:ping .6s ease-out forwards}@keyframes ping{from{transform:scale(.3);opacity:1}to{transform:scale(1.6);opacity:0}}
.dock{display:flex;gap:10px;margin-top:12px;flex-wrap:wrap;align-items:center}
.btn{border:1px solid var(--line);background:var(--panel);color:var(--txt);padding:11px 18px;border-radius:10px;font-weight:600;
letter-spacing:.08em;cursor:pointer;transition:.15s}.btn:hover{border-color:var(--cy);box-shadow:0 0 14px rgba(63,224,255,.25)}
.btn.on{background:linear-gradient(180deg,#ff4d5e,#b3172a);border-color:#ff7a86;box-shadow:0 0 22px rgba(255,77,94,.55)}
.btn.rec.on{animation:pulse 1.2s infinite}
.hint{color:var(--dim);font-size:13px}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:14px;backdrop-filter:blur(10px);overflow:hidden}
.tabs{display:flex;border-bottom:1px solid var(--line)}.tabs button{flex:1;background:none;border:0;color:var(--dim);padding:11px;
font-weight:600;letter-spacing:.1em;cursor:pointer}.tabs button.act{color:var(--cy);box-shadow:inset 0 -2px var(--cy)}
.pane{padding:12px 14px;max-height:calc(100vh - 190px);overflow:auto}.pane[hidden]{display:none}
.kv{display:grid;grid-template-columns:auto 1fr;gap:6px 12px}.kv span:nth-child(odd){color:var(--dim)}
.att{display:flex;justify-content:center;margin:4px 0 14px}
h3{font-size:11px;letter-spacing:.2em;color:var(--cy);margin:14px 0 6px}
label{display:block;margin:8px 0 3px;color:var(--dim);font-size:12px}small.h{display:block;color:#4f6b7a;font-size:11px}
input,select{width:100%;padding:8px;background:#03070b;color:var(--txt);border:1px solid var(--line);border-radius:8px}
input[type=checkbox]{width:auto}
a{color:var(--cy)}
.rec-row{display:flex;justify-content:space-between;padding:6px 0;border-bottom:1px solid var(--line)}
</style></head><body>
<header><span class="logo">FPV&#8209;OSD</span><span class="pill mono" id="p-link">LINK</span><span class="pill" id="p-arm">—</span>
<span class="pill" id="p-mode">—</span><span class="pill" id="p-tgt">TARGET</span><span class="pill" id="p-fol">FOLLOW</span>
<span class="grow"></span><span class="pill mono" id="p-up">offline</span></header>
<main><section>
<div class="stage" id="stage"><img id="cam" src="/stream.mjpg" alt="live">
</div>
<div class="tele"><div class="chip mono"><small>SPD km/h</small><b id="h-spd">--</b></div><div class="chip mono"><small>HDG</small><b id="h-hdg">--</b></div><div class="chip mono"><small>ALT m</small><b id="h-alt">--</b></div><div class="chip mono"><small>V/S</small><b id="h-vs">--</b></div><div class="chip mono"><small>BATT</small><b id="h-bat">--</b></div><div class="chip mono"><small>RSSI</small><b id="h-rssi">--</b></div><div class="chip mono"><small>SATS</small><b id="h-sat">--</b></div><div class="chip mono"><small>AI</small><b id="h-ai">--</b></div></div>
<div class="dock"><span class="hint grow">Tap a detected object to lock it.</span>
 <button class="btn" id="b-rel">RELEASE</button>
 <button class="btn" id="b-fol" style="display:none">FOLLOW</button>
 <button class="btn rec" id="b-rec">&#9679; REC</button></div>
</section>
<aside class="panel"><div class="tabs"><button class="act" data-p="st">STATUS</button><button data-p="cfg">SETTINGS</button><button data-p="dvr">DVR</button></div>
 <div class="pane" id="st"><div class="att"><svg id="ai" width="150" height="150" viewBox="-75 -75 150 150">
  <defs><clipPath id="c"><circle r="70"/></clipPath></defs><g clip-path="url(#c)"><g id="hz">
  <rect x="-200" y="-200" width="400" height="200" fill="#0d3a55"/><rect x="-200" y="0" width="400" height="200" fill="#3a2a12"/>
  <line x1="-200" x2="200" stroke="#3fe0ff" stroke-width="1.5"/></g></g>
  <circle r="70" fill="none" stroke="rgba(63,224,255,.4)"/><path d="M-30 0h20l5 6 5-6h20" stroke="#ffc93d" stroke-width="3" fill="none"/></svg></div>
  <div class="kv mono" id="kv"></div></div>
 <div class="pane" id="cfg" hidden><form id="f"></form></div>
 <div class="pane" id="dvr" hidden><div id="recs" class="mono"></div></div>
</aside></main>
<script>
const $=s=>document.querySelector(s);let st={},follow=false;
document.querySelectorAll('.tabs button').forEach(b=>b.onclick=()=>{document.querySelectorAll('.tabs button').forEach(x=>x.classList.toggle('act',x==b));
 document.querySelectorAll('.pane').forEach(p=>p.hidden=p.id!=b.dataset.p);if(b.dataset.p=='dvr')recs()});
const post=(u,b)=>fetch(u,{method:'POST',body:JSON.stringify(b||{})});
$('#cam').onclick=e=>{const r=e.target.getBoundingClientRect(),x=e.clientX-r.left,y=e.clientY-r.top;
 const p=document.createElement('div');p.className='ping';p.style.left=x+'px';p.style.top=y+'px';$('#stage').appendChild(p);setTimeout(()=>p.remove(),700);
 post('/target',{x:x/r.width,y:y/r.height})};
$('#b-rel').onclick=()=>{post('/release');setFollow(false)};
function setFollow(on){follow=on;post('/follow',{on});$('#b-fol').classList.toggle('on',on);$('#b-fol').textContent=on?'FOLLOW ●':'FOLLOW'}
$('#b-fol').onclick=()=>{if(!follow&&!confirm('The drone will turn'+(st.follow_mode=='full'?' and move':'')+' to keep the locked target.\nArduPilot must be in GUIDED. Closing this page stops it within 2.5 s.'))return;setFollow(!follow)};
setInterval(()=>{if(follow)post('/follow',{on:true})},1000);
document.addEventListener('visibilitychange',()=>{if(document.hidden&&follow)setFollow(false)});
$('#b-rec').onclick=()=>post('/rec',{on:!(st.n&&st.n.rec)});
const f1=(v,d=1)=>v==null?'--':(+v).toFixed(d);
function pill(id,txt,cls){const e=$(id);e.textContent=txt;e.className='pill mono '+(cls||'')}
async function status(){try{const s=await (await fetch('/status')).json();st=s;const n=s.n||{};
 pill('#p-link',n.live?s.link:'NO LINK',n.live?'ok':'bad');pill('#p-arm',n.armed?'ARMED':'DISARMED',n.armed?'bad':'ok');pill('#p-mode',s.mode||'—');
 pill('#p-tgt','TGT '+(n.tstate||'off').toUpperCase(),{lock:'bad',lost:'warn',select:'warn'}[n.tstate]);
 pill('#p-fol','FOL '+(n.fstate||'off').toUpperCase(),{follow:'ok',hold:'warn'}[n.fstate]);pill('#p-up',s.uptime);
 $('#h-spd').textContent=n.spd==null?'--':(n.spd*3.6).toFixed(0);$('#h-hdg').textContent=n.hdg==null?'--':String(Math.round(n.hdg)%360).padStart(3,'0');
 $('#h-alt').textContent=f1(n.alt);$('#h-vs').textContent=n.climb==null?'--':(n.climb>=0?'+':'')+n.climb.toFixed(1);
 $('#h-bat').textContent=n.volt?n.volt.toFixed(1)+'V':'--';$('#h-rssi').textContent=n.rssi==null?'--':n.rssi+'%';
 $('#h-sat').textContent=n.sats??'--';$('#h-ai').textContent=s.ai;
 $('#hz').setAttribute('transform',`rotate(${-(n.roll||0)}) translate(0 ${(n.pitch||0)*2})`);
 $('#b-fol').style.display=s.follow_web?'':'none';$('#b-rec').classList.toggle('on',!!n.rec);
 $('#b-rec').innerHTML=n.rec?'&#9679; REC '+String(Math.floor(n.rec_s/60)).padStart(2,'0')+':'+String(n.rec_s%60).padStart(2,'0'):'&#9679; REC';
 $('#kv').innerHTML=[['Video',s.video],['AI',s.ai],['Target',s.target],['Follow',s.follow],['Lock switch',s.lock_sw],['Follow switch',s.follow_sw]]
  .map(([k,v])=>`<span>${k}</span><span>${v??'—'}</span>`).join('');
}catch(e){pill('#p-up','offline','bad')}}
async function recs(){const r=await (await fetch('/recordings')).json();
 $('#recs').innerHTML=r.length?r.map(x=>`<div class=rec-row><a href="/rec/${x.name}" download>${x.name}</a><span>${x.mb} MB</span></div>`).join(''):'<span class=hint>No recordings yet.</span>'}
async function form(){const r=await (await fetch('/config')).json();let h='';
 for(const [g,keys] of r.groups){h+=`<h3>${g.toUpperCase()}</h3>`;
  for(const k of keys){const f=r.schema[k];if(!f)continue;const v=r.values[k];
   if(f.kind=='bool'){h+=`<label><input type=checkbox name=${k} ${v?'checked':''}> ${k.replace(/_/g,' ')}</label>`}
   else if(f.kind=='choice'){h+=`<label>${f.flag}</label><select name=${k}>`+f.choices.map(c=>`<option ${c==v?'selected':''}>${c}</option>`).join('')+'</select>'}
   else{h+=`<label>${f.flag}</label><input name=${k} value="${v??''}"${k=='video'?' list=srcs':''}>`}
   h+=`<small class=h>${f.help}</small>`}}
 h+=`<datalist id=srcs>${r.sources.map(s=>`<option value="${s}">`).join('')}</datalist><p><button class=btn>SAVE &amp; RESTART</button> <span id=msg class=hint></span></p>`;
 $('#f').innerHTML=h;$('#f').onsubmit=async e=>{e.preventDefault();const out={};
  for(const k in r.schema){const el=$('#f').elements[k];if(!el)continue;const f=r.schema[k];
   out[k]=f.kind=='bool'?el.checked:f.kind=='int'?parseInt(el.value):f.kind=='float'?parseFloat(el.value):el.value}
  if(out.follow!='off'&&!confirm('Auto-follow will steer the drone. Test with props off first. Save?'))return;
  const res=await fetch('/config',{method:'POST',body:JSON.stringify(out)});$('#msg').textContent=res.ok?'saved, restarting…':'error';setTimeout(()=>location.reload(),4000)}}
status();form();setInterval(status,700);
</script></body></html>"""


class WebUI(threading.Thread):
    def __init__(self, port, parser, args, state, sources, actions=None):
        super().__init__(daemon=True)
        self.port, self.state, self.sources, self.actions = port, state, sources, actions or {}
        self.schema = schema(parser)
        self.values = {k: getattr(args, k) for k in self.schema}
        self.frame = None
        self.lock = threading.Lock()
        self.t0 = time.monotonic()

    def set_frame(self, img):
        with self.lock:
            self.frame = img

    def jpeg(self):
        with self.lock:
            img = self.frame
        if img is None:
            return None
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        return buf.tobytes() if ok else None

    def run(self):
        ui = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body, ctype="application/json"):
                if isinstance(body, str):
                    body = body.encode()
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path == "/":
                    self._send(200, PAGE, "text/html; charset=utf-8")
                elif self.path == "/status":
                    st = ui.state()
                    up = int(time.monotonic() - ui.t0)
                    st["uptime"] = f"up {up // 60}:{up % 60:02d}"
                    self._send(200, json.dumps(st))
                elif self.path == "/config":
                    self._send(200, json.dumps({"schema": ui.schema, "values": ui.values, "groups": GROUPS,
                                                "sources": ui.sources()}))
                elif self.path == "/recordings":
                    fn = ui.actions.get("recordings")
                    self._send(200, json.dumps(fn() if fn else []))
                elif self.path.startswith("/rec/") and ui.actions.get("rec_dir"):
                    name = os.path.basename(self.path[5:])
                    p = Path(ui.actions["rec_dir"]) / name
                    if not name.endswith(".avi") or not p.is_file():
                        return self._send(404, "{}")
                    self.send_response(200)
                    self.send_header("Content-Type", "video/x-msvideo")
                    self.send_header("Content-Length", str(p.stat().st_size))
                    self.send_header("Content-Disposition", f'attachment; filename="{name}"')
                    self.end_headers()
                    with open(p, "rb") as fh:
                        while chunk := fh.read(1 << 16):
                            self.wfile.write(chunk)
                elif self.path == "/stream.mjpg":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                    self.end_headers()
                    try:
                        while True:
                            jpg = ui.jpeg()
                            if jpg:
                                self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                                 + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                            time.sleep(0.12)          # ~8 fps: enough to aim, light on the Zero's CPU
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                else:
                    self._send(404, "{}")

            def do_POST(self):
                if self.path in ("/target", "/release", "/follow", "/rec"):
                    try:
                        body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                        if self.path == "/target":
                            ui.actions["pick"](body["x"], body["y"])
                        elif self.path == "/release":
                            ui.actions["release"]()
                        elif self.path == "/rec":
                            ui.actions["rec"](bool(body.get("on")))
                        else:
                            fn = ui.actions.get("follow")
                            if not fn:
                                return self._send(409, '{"error":"follow uses the radio switch"}')
                            fn(bool(body.get("on")))
                    except (ValueError, KeyError, TypeError):
                        return self._send(400, '{"error":"bad request"}')
                    return self._send(200, '{"ok":true}')
                if self.path != "/config":
                    return self._send(404, "{}")
                try:
                    new = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
                    cfg = {}
                    for k, v in new.items():
                        f = ui.schema.get(k)
                        if not f:
                            continue
                        if f["kind"] == "choice" and v not in f["choices"]:
                            raise ValueError(k)
                        cfg[k] = {"bool": bool, "int": int, "float": float}.get(f["kind"], str)(v)
                except (ValueError, TypeError):
                    return self._send(400, '{"error":"bad value"}')
                CONFIG.write_text(json.dumps(cfg, indent=1), encoding="utf-8")
                self._send(200, '{"ok":true}')
                print("config saved, restarting", flush=True)
                threading.Timer(0.5, lambda: os._exit(3)).start()   # systemd Restart=always brings it back

        ThreadingHTTPServer(("0.0.0.0", self.port), H).serve_forever()
