"""A small control page for a phone on the same Wi-Fi."""

from __future__ import annotations

import json
import secrets
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = """<!doctype html><meta name=viewport content="width=device-width,initial-scale=1">
<title>LevelBot</title><style>
body{font:17px system-ui;margin:0;background:#f6f4ef;color:#222}main{max-width:640px;margin:auto;padding:16px}
svg{width:100%;height:auto;border-radius:10px}button{font:600 20px system-ui;padding:16px;border:0;border-radius:10px;color:#fff}
#row{display:grid;grid-template-columns:1fr 1fr;gap:10px;margin:14px 0}#go{background:#2b6e3f}#hold{background:#5b6670}
#stop{grid-column:1/3;background:#c92a2a}progress{width:100%;height:18px}</style>
<main><h1>LevelBot</h1><p><b>Stairs and holes blocked? Children and pets out?</b></p><div id=pic></div><p id=msg>Connecting…</p><progress id=bar max=1 value=0></progress>
<div id=row><button id=go>Start</button><button id=hold>Pause after this one</button><button id=stop>STOP</button></div></main>
<script>
const key=location.hash.slice(1);
const ask=(p,m='GET')=>fetch(p,{method:m,headers:{'X-LevelBot-Key':key}}).then(r=>{if(!r.ok)throw r.status;return r.json()});
for(const b of['go','hold','stop'])document.getElementById(b).onclick=()=>ask('/'+b,'POST').catch(e=>msg.textContent='Not sent ('+e+')');
ask('/picture').then(r=>pic.innerHTML=r.svg).catch(()=>msg.textContent='Open the full link that the robot printed.');
setInterval(()=>ask('/status').then(s=>{msg.textContent=s.state+(s.lines?` · ${s.line} of ${s.lines}`:'')+(s.message?' · '+s.message:'');
bar.value=s.total_mm?s.drawn_mm/s.total_mm:0}).catch(()=>{}),700);
</script>"""


def serve(ctl, start, svg: str, host: str = "0.0.0.0", port: int = 8080):
    """start() begins the job in its own thread. Every request needs the
    random key in the printed link, so other web pages can't drive the robot."""
    key = secrets.token_urlsafe(8)

    class H(BaseHTTPRequestHandler):
        def _send(self, code, body, kind="application/json"):
            self.send_response(code)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _ok(self):
            if secrets.compare_digest(self.headers.get("X-LevelBot-Key", ""), key):
                return True
            self._send(403, b'{"error":"key"}')
            return False

        def do_GET(self):
            if self.path == "/":
                return self._send(200, PAGE.encode(), "text/html")
            if not self._ok():
                return
            if self.path == "/picture":
                return self._send(200, json.dumps({"svg": svg}).encode())
            if self.path == "/status":
                p = ctl.progress
                return self._send(200, json.dumps({k: getattr(p, k) for k in (
                    "state", "line", "lines", "drawn_mm", "total_mm", "message")}).encode())
            self._send(404, b"{}")

        def do_POST(self):
            if not self._ok():
                return
            if self.path == "/go":
                ctl.go_flag.set()
                start()
            elif self.path == "/hold":
                ctl.go_flag.clear()
            elif self.path == "/stop":
                ctl.stop_flag.set()
                ctl.go_flag.set()
                halt = getattr(ctl.link, "halt", None)
                if halt:
                    halt()
            else:
                return self._send(404, b"{}")
            self._send(200, b"{}")

        def log_message(self, *a):
            pass

    return ThreadingHTTPServer((host, port), H), key
