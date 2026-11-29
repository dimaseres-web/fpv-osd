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


PAGE = r"""<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>fpv-osd</title>
<style>
body{font:15px system-ui,sans-serif;margin:0;background:#111;color:#ddd}
header{padding:10px 14px;background:#1c1c1c;display:flex;gap:12px;align-items:center}
h1{font-size:17px;margin:0}main{display:flex;flex-wrap:wrap;gap:14px;padding:14px}
#view{flex:1 1 480px;max-width:760px}#view img{width:100%;background:#000;border-radius:6px}
#side{flex:1 1 320px;max-width:520px}
.card{background:#1c1c1c;border-radius:6px;padding:10px 12px;margin-bottom:12px}
.card h2{font-size:14px;margin:0 0 8px;color:#9cf}
table{width:100%;border-collapse:collapse}td{padding:3px 4px;vertical-align:top}td:first-child{color:#999;width:45%}
label{display:block;margin:7px 0 2px}small{color:#888;display:block}
input,select{width:100%;box-sizing:border-box;padding:6px;background:#0d0d0d;color:#eee;border:1px solid #333;border-radius:4px}
input[type=checkbox]{width:auto}
.bar{display:flex;gap:8px;align-items:center;margin-top:8px;flex-wrap:wrap}.bar small{flex:1}
button.gray{background:#444}button.on{background:#c33}
button{padding:9px 16px;border:0;border-radius:4px;background:#2a6;color:#fff;font-size:15px;cursor:pointer}
.warn{color:#fc5}.ok{color:#6d6}.bad{color:#f66}
</style></head><body>
<header><h1>fpv-osd</h1><span id="hdr"></span></header>
<main><div id="view"><img id="cam" src="/stream.mjpg" alt="OSD" style="cursor:crosshair">
<div class="bar"><small>Tap a detected object to lock it.</small>
<button type=button id="rel" class=gray>Release</button>
<button type=button id="fol" class=gray style="display:none">FOLLOW: off</button></div></div>
<div id="side"><div class="card"><h2>Status</h2><table id="st"></table></div>
<form id="f"></form></div></main>
<script>
const $=s=>document.querySelector(s);
const rows=[["Video","video"],["AI","ai"],["Telemetry","link"],["Armed","armed"],["Mode","mode"],
 ["Battery","batt"],["RSSI","rssi"],["GPS","gps"],["Target","target"],["Follow","follow"],["Lock switch","lock_sw"],["Follow switch","follow_sw"]];
let follow=false,st={};
$('#cam').onclick=e=>{const r=e.target.getBoundingClientRect();
 fetch('/target',{method:'POST',body:JSON.stringify({x:(e.clientX-r.left)/r.width,y:(e.clientY-r.top)/r.height})})};
$('#rel').onclick=()=>{fetch('/release',{method:'POST',body:'{}'});setFollow(false)};
function setFollow(on){follow=on;fetch('/follow',{method:'POST',body:JSON.stringify({on})});
 $('#fol').textContent='FOLLOW: '+(on?'ON':'off');$('#fol').className=on?'on':'gray'}
$('#fol').onclick=()=>{if(!follow&&!confirm('The drone will turn'+(st.follow_mode=='full'?' and move':'')+' to keep the locked target. '+
 'ArduPilot must be in GUIDED. Closing this page stops it within 2.5 s. Start?'))return;setFollow(!follow)};
setInterval(()=>{if(follow)fetch('/follow',{method:'POST',body:'{"on":true}'})},1000);   // keep-alive
document.addEventListener('visibilitychange',()=>{if(document.hidden&&follow)setFollow(false)});
async function status(){
 try{const s=await (await fetch('/status')).json();st=s;
  $('#fol').style.display=s.follow_web?'':'none';
  $('#st').innerHTML=rows.map(([n,k])=>`<tr><td>${n}</td><td>${s[k]??'—'}</td></tr>`).join('');
  $('#hdr').textContent=s.uptime;}catch(e){$('#hdr').innerHTML='<span class=bad>offline</span>';}
}
async function form(){
 const r=await (await fetch('/config')).json();let h='';
 for(const [g,keys] of r.groups){h+=`<div class=card><h2>${g}</h2>`;
  for(const k of keys){const f=r.schema[k];if(!f)continue;const v=r.values[k];
   if(f.kind=="bool"){h+=`<label><input type=checkbox name=${k} ${v?"checked":""}> ${k.replace("_"," ")}</label>`}
   else if(f.kind=='choice'){h+=`<label>${f.flag}</label><select name=${k}>`+f.choices.map(c=>`<option ${c==v?'selected':''}>${c}</option>`).join('')+'</select>'}
   else{const opts=k=='video'?' list=srcs':'';h+=`<label>${f.flag}</label><input name=${k} value="${v??''}"${opts}>`}
   h+=`<small>${f.help}</small>`}
  h+='</div>'}
 h+=`<datalist id=srcs>${r.sources.map(s=>`<option value="${s}">`).join('')}</datalist>`;
 h+='<button>Save & restart</button> <span id=msg></span>';$('#f').innerHTML=h;
 $('#f').onsubmit=async e=>{e.preventDefault();const out={};
  for(const k in r.schema){const el=$('#f').elements[k];if(!el)continue;const f=r.schema[k];
   out[k]=f.kind=='bool'?el.checked:f.kind=='int'?parseInt(el.value):f.kind=='float'?parseFloat(el.value):el.value}
  if(out.follow!='off'&&!confirm('Auto-follow will steer the drone when the FOLLOW switch is on. Test with props off first. Save?'))return;
  const res=await fetch('/config',{method:'POST',body:JSON.stringify(out)});
  $('#msg').textContent=res.ok?'saved, restarting…':'error';setTimeout(()=>location.reload(),4000)};
}
status();form();setInterval(status,1000);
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
                if self.path in ("/target", "/release", "/follow"):
                    try:
                        body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
                        if self.path == "/target":
                            ui.actions["pick"](body["x"], body["y"])
                        elif self.path == "/release":
                            ui.actions["release"]()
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
