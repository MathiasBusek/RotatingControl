"""Loopback-only read-only monitor for the rotation GUI."""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit


PAGE = r'''<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Rotation monitor</title><style>
:root{color-scheme:dark;font-family:system-ui,-apple-system,sans-serif;background:#0e1723;color:#eaf1f8}
body{margin:0}main{max-width:1050px;margin:auto;padding:clamp(20px,4vw,48px)}
header{display:flex;justify-content:space-between;align-items:start;gap:12px;flex-wrap:wrap;margin-bottom:28px}
.eyebrow{font-size:.72rem;text-transform:uppercase;letter-spacing:.16em;color:#6ed4c5;font-weight:700}
h1{font-size:clamp(1.7rem,5vw,2.7rem);margin:.35rem 0}p{color:#a1b5c8;line-height:1.45;margin:.4rem 0}
.badge{padding:.5rem .75rem;border-radius:20px;background:#283b4b;color:#c5d5e0;font-size:.85rem}
.live{background:#154c42;color:#a6f1db}.stale{background:#603e25;color:#ffe1b3}
.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(210px,1fr));gap:14px}
.card,.panel{background:#192838;border:1px solid #2b4051;border-radius:14px;padding:20px}
.label{color:#a8bed0;text-transform:uppercase;font-size:.72rem;letter-spacing:.1em;font-weight:700}
.value{font-size:clamp(1.6rem,4vw,2.3rem);font-weight:700;margin:.5rem 0 .1rem;overflow-wrap:anywhere}
.unit{font-size:.9rem;color:#9eb4c7;font-weight:400}.panel{margin-top:16px}.row{display:flex;justify-content:space-between;gap:12px;padding:8px 0;border-bottom:1px solid #2b4051}.row:last-child{border:0}.row span:first-child{color:#a8bed0}
.event{padding:10px 0;border-bottom:1px solid #2b4051}.event:last-child{border:0}.small{font-size:.86rem;color:#a8bed0}
</style></head><body><main><header><div><div class="eyebrow">Read-only dashboard</div><h1>Rotation monitor</h1><p>Live information from the machine's local control application.</p></div><div id="health" class="badge stale">Connecting…</div></header>
<section class="cards"><div class="card"><div class="label">Motor angle</div><div class="value"><span id="angle">—</span> <span class="unit">°</span></div><p>Relative to last GUI start</p></div>
<div class="card"><div class="label">Average speed</div><div class="value"><span id="velocity">—</span> <span class="unit">rpm</span></div><p>Measured, averaged</p></div>
<div class="card"><div class="label">Encoder position</div><div class="value"><span id="encoder">—</span> <span class="unit">counts</span></div><p>Motor encoder</p></div>
<div class="card"><div class="label">Runtime</div><div class="value" id="runtime">—</div><p>Since last GUI start request</p></div></section>
<section class="panel"><div class="label">Machine status</div><div class="row"><span>Controller connection</span><strong id="connection">—</strong></div><div class="row"><span>NanoJ</span><strong id="nanoj">—</strong></div><div class="row"><span>Cycle request</span><strong id="cycle">—</strong></div><div class="row"><span>Last reading</span><strong id="updated">—</strong></div><div class="row"><span>Message</span><strong id="status">—</strong></div><p class="small">Cycle state is based on GUI requests and is not confirmed by NanoJ. Physical-button starts may not be reflected.</p></section>
<section class="panel"><div class="label">Speed settings</div><div class="row"><span>Speed 1 / Speed 2</span><strong id="speeds">—</strong></div><div class="row"><span>Switch angle</span><strong id="switchangle">—</strong></div><p class="small">Settings are the last values sent by this GUI. Segment changes can take effect later; a mode or start request is not confirmed by NanoJ.</p></section>
<section class="panel"><div class="label">Recent log entries</div><div id="events"><p>No entries recorded during this GUI session.</p></div><p class="small">Entries are also stored in daily CSV files on the Pi.</p></section>
</main><script>
const put=(id,v)=>{document.getElementById(id).textContent=(v===null||v===undefined||v==='')?'—':String(v)};
async function update(){try{const r=await fetch('/api/status',{cache:'no-store'});if(!r.ok)throw Error('http');const d=await r.json();let b=document.getElementById('health');let good=d.connected&&d.feedback_active&&d.age_seconds!==null&&d.age_seconds<3;b.className='badge '+(good?'live':'stale');b.textContent=good?'Live':'Offline or stale';
for(const k of ['angle','velocity','encoder','runtime','nanoj','status'])put(k,d[k]);put('connection',d.connected?'Connection open':'Disconnected');put('cycle',d.cycle_request==='started'?'Start requested — unconfirmed':d.cycle_request==='stopped'?'Stop requested or stopped at connection — unconfirmed':'Unknown');put('updated',d.age_seconds===null?'No reading':`${d.last_sample_time} · ${d.age_seconds.toFixed(1)} s ago`);put('speeds',d.applied_speeds?`${d.applied_speeds[0].toFixed(1)} / ${d.applied_speeds[1].toFixed(1)} rpm`:'Not sent this session');put('switchangle',d.applied_switch_angle===null?'Not sent this session':`${d.applied_switch_angle.toFixed(1)}°`);
const e=document.getElementById('events');e.replaceChildren();if(!d.events.length){let p=document.createElement('p');p.textContent='No entries recorded during this GUI session.';e.appendChild(p)}for(const x of d.events){let row=document.createElement('div');row.className='event';let title=document.createElement('div');title.textContent=x.timestamp+' · '+x.event;let sub=document.createElement('div');sub.className='small';sub.textContent=`${x.speed1.toFixed(1)} / ${x.speed2.toFixed(1)} rpm · ${x.encoder} counts`;row.append(title,sub);e.appendChild(row)}}catch(e){let b=document.getElementById('health');b.className='badge stale';b.textContent='Connection lost';}finally{setTimeout(update,2000)}}update();
</script></body></html>'''


class Snapshot:
    def __init__(self):
        self.lock = threading.Lock()
        self.data = {}

    def update(self, data):
        with self.lock:
            self.data = dict(data)

    def read(self):
        with self.lock:
            data = dict(self.data)
        sample = data.pop('_sample_monotonic', None)
        data['age_seconds'] = max(0.0, time.monotonic() - sample) if sample is not None else None
        return data


class WebMonitor:
    """Serve only a static page and snapshots; never access Tk or NanoLib here."""
    def __init__(self, snapshot, port=8765):
        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = urlsplit(self.path).path
                if path == '/':
                    payload, content_type = PAGE.encode('utf-8'), 'text/html; charset=utf-8'
                elif path == '/api/status':
                    payload = json.dumps(snapshot.read(), ensure_ascii=False).encode('utf-8')
                    content_type = 'application/json; charset=utf-8'
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(payload)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.send_header('Content-Security-Policy', "default-src 'self'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; frame-ancestors 'none'")
                self.end_headers()
                self.wfile.write(payload)

            def log_message(self, format, *args):
                pass

        self.httpd = ThreadingHTTPServer(('127.0.0.1', port), Handler)
        self.httpd.daemon_threads = True
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.thread.start()

    @property
    def port(self):
        return self.httpd.server_address[1]

    def stop(self):
        self.httpd.shutdown()
        self.httpd.server_close()
