#!/usr/bin/env python3
"""Offline live viewer for Nav2 routes converted to WGS84 GPS coordinates.

Run separately from Nav2:
    ros2 run nav2_dry_run gps_route_viewer

Then open:
    http://127.0.0.1:8765

No external JavaScript, map service, or Python plotting package is required.
The page plots latitude/longitude as a local ENU-style metric view and also
shows the exact WGS84 coordinates in a table.
"""

from __future__ import annotations

import json
import math
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, List, Optional
from urllib.parse import urlparse

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix

from nav2_dry_run_msgs.msg import StableGpsPath


HTML = r'''<!doctype html>
<html lang="tr">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Nav2 GPS Rota Görüntüleyici</title>
<style>
  :root { color-scheme: dark; font-family: system-ui, sans-serif; }
  body { margin:0; background:#11151a; color:#e8edf2; }
  header { padding:12px 16px; background:#171d24; border-bottom:1px solid #2d3742; display:flex; gap:18px; align-items:center; flex-wrap:wrap; }
  h1 { font-size:18px; margin:0; }
  .pill { padding:5px 9px; border-radius:999px; background:#26313c; font-size:12px; }
  main { display:grid; grid-template-columns:minmax(420px,1fr) 430px; height:calc(100vh - 58px); }
  #plotWrap { position:relative; min-height:440px; }
  canvas { width:100%; height:100%; display:block; background:#0e1217; }
  .legend { position:absolute; left:12px; top:12px; background:#111a; border:1px solid #394754; border-radius:8px; padding:8px 10px; font-size:12px; line-height:1.6; }
  .line { display:inline-block; width:20px; height:3px; vertical-align:middle; margin-right:7px; }
  aside { border-left:1px solid #2d3742; overflow:auto; background:#151a20; }
  section { padding:12px 14px; border-bottom:1px solid #2d3742; }
  h2 { font-size:14px; margin:0 0 8px; }
  .kv { display:grid; grid-template-columns:135px 1fr; gap:4px 10px; font:12px ui-monospace,monospace; }
  select,button { background:#222b34; color:#e8edf2; border:1px solid #3a4855; border-radius:6px; padding:6px 8px; }
  table { width:100%; border-collapse:collapse; font:11px ui-monospace,monospace; }
  th,td { padding:5px 6px; border-bottom:1px solid #27313a; text-align:right; white-space:nowrap; }
  th:first-child,td:first-child { text-align:center; }
  #coords { max-height:45vh; overflow:auto; }
  .muted { color:#8d9aa6; }
  @media(max-width:900px){ main{grid-template-columns:1fr;height:auto} #plotWrap{height:58vh} aside{border-left:0;border-top:1px solid #2d3742} }
</style>
</head>
<body>
<header>
  <h1>Nav2 GPS Rota Görüntüleyici</h1>
  <span id="status" class="pill">ROS verisi bekleniyor</span>
  <span class="pill">WGS84 / canlı</span>
</header>
<main>
  <div id="plotWrap">
    <canvas id="c"></canvas>
    <div class="legend">
      <div><span class="line" style="background:#4da3ff"></span>Stable GPS rota</div>
      <div><span class="line" style="background:#ffb347"></span>Kaçış GPS rotası</div>
      <div><span style="color:#ff5570">●</span> Anlık RTK/GPS</div>
    </div>
  </div>
  <aside>
    <section>
      <h2>Canlı durum</h2>
      <div class="kv">
        <div class="muted">GPS</div><div id="fix">-</div>
        <div class="muted">Stable route</div><div id="stable">-</div>
        <div class="muted">Escape route</div><div id="escape">-</div>
        <div class="muted">Görünen alan</div><div id="extent">-</div>
      </div>
    </section>
    <section>
      <h2>Koordinatlar</h2>
      <div style="display:flex;gap:8px;margin-bottom:8px">
        <select id="routeSel"><option value="escape">Kaçış rotası</option><option value="stable">Stable rota</option></select>
        <button onclick="copyCsv()">CSV kopyala</button>
      </div>
      <div id="coords"><table><thead><tr><th>#</th><th>Latitude</th><th>Longitude</th><th>Alt</th></tr></thead><tbody id="rows"></tbody></table></div>
    </section>
  </aside>
</main>
<script>
let state={stable:null,escape:null,fix:null};
const canvas=document.getElementById('c'), ctx=canvas.getContext('2d');
const sel=document.getElementById('routeSel');
sel.addEventListener('change',renderTable);

function resize(){ const r=canvas.getBoundingClientRect(); const d=devicePixelRatio||1; canvas.width=Math.max(1,Math.round(r.width*d)); canvas.height=Math.max(1,Math.round(r.height*d)); ctx.setTransform(d,0,0,d,0,0); draw(); }
window.addEventListener('resize',resize);

function routePoints(r){return r&&Array.isArray(r.points)?r.points:[]}
function allPoints(){let a=[]; a=a.concat(routePoints(state.stable),routePoints(state.escape)); if(state.fix)a.push(state.fix); return a;}
function localXY(p,lat0,lon0){ const rad=Math.PI/180; const x=(p.lon-lon0)*111320*Math.cos(lat0*rad); const y=(p.lat-lat0)*110540; return [x,y]; }
function bounds(){const pts=allPoints(); if(!pts.length)return null; let lat0=pts.reduce((s,p)=>s+p.lat,0)/pts.length, lon0=pts.reduce((s,p)=>s+p.lon,0)/pts.length; let xy=pts.map(p=>localXY(p,lat0,lon0)); let xs=xy.map(p=>p[0]), ys=xy.map(p=>p[1]); let minx=Math.min(...xs), maxx=Math.max(...xs), miny=Math.min(...ys), maxy=Math.max(...ys); let span=Math.max(maxx-minx,maxy-miny,4); let pad=Math.max(1,span*.12); return {lat0,lon0,minx:minx-pad,maxx:maxx+pad,miny:miny-pad,maxy:maxy+pad};}
function sx(x,b,w){return 36+(x-b.minx)/(b.maxx-b.minx)*(w-72)} function sy(y,b,h){return h-36-(y-b.miny)/(b.maxy-b.miny)*(h-72)}
function drawGrid(b,w,h){ctx.strokeStyle='#26313a';ctx.lineWidth=1;const span=Math.max(b.maxx-b.minx,b.maxy-b.miny); let step=1; for(const s of [0.5,1,2,5,10,20,50,100]){if(span/s<=10){step=s;break}}; let x0=Math.ceil(b.minx/step)*step; for(let x=x0;x<=b.maxx;x+=step){let X=sx(x,b,w);ctx.beginPath();ctx.moveTo(X,20);ctx.lineTo(X,h-20);ctx.stroke()} let y0=Math.ceil(b.miny/step)*step; for(let y=y0;y<=b.maxy;y+=step){let Y=sy(y,b,h);ctx.beginPath();ctx.moveTo(20,Y);ctx.lineTo(w-20,Y);ctx.stroke()} ctx.fillStyle='#7f8b96';ctx.font='11px ui-monospace,monospace';ctx.fillText('grid '+step+' m',12,h-12);}
function drawRoute(r,color,b,w,h){const pts=routePoints(r); if(!pts.length)return;ctx.strokeStyle=color;ctx.lineWidth=3;ctx.beginPath();pts.forEach((p,i)=>{let [x,y]=localXY(p,b.lat0,b.lon0),X=sx(x,b,w),Y=sy(y,b,h);i?ctx.lineTo(X,Y):ctx.moveTo(X,Y)});ctx.stroke(); const marks=[[pts[0],'S'],[pts[pts.length-1],'H']];marks.forEach(([p,t])=>{let [x,y]=localXY(p,b.lat0,b.lon0),X=sx(x,b,w),Y=sy(y,b,h);ctx.fillStyle=color;ctx.beginPath();ctx.arc(X,Y,6,0,Math.PI*2);ctx.fill();ctx.fillStyle='#fff';ctx.font='bold 10px sans-serif';ctx.fillText(t,X-3,Y+3)});}
function draw(){const w=canvas.clientWidth,h=canvas.clientHeight;ctx.clearRect(0,0,w,h);const b=bounds();if(!b){ctx.fillStyle='#8d9aa6';ctx.font='16px sans-serif';ctx.fillText('GPS rota verisi bekleniyor…',30,50);return} drawGrid(b,w,h);drawRoute(state.stable,'#4da3ff',b,w,h);drawRoute(state.escape,'#ffb347',b,w,h);if(state.fix){let [x,y]=localXY(state.fix,b.lat0,b.lon0),X=sx(x,b,w),Y=sy(y,b,h);ctx.fillStyle='#ff5570';ctx.beginPath();ctx.arc(X,Y,6,0,Math.PI*2);ctx.fill();ctx.strokeStyle='#fff';ctx.lineWidth=1;ctx.stroke()} document.getElementById('extent').textContent=(b.maxx-b.minx).toFixed(1)+' × '+(b.maxy-b.miny).toFixed(1)+' m';}
function fmtRoute(r){if(!r)return '-'; return '#'+r.route_id+' · '+r.points.length+' nokta · '+r.total_length_m.toFixed(2)+' m';}
function renderInfo(){document.getElementById('status').textContent=state.fix?'CANLI':'GPS bekleniyor';document.getElementById('fix').textContent=state.fix?(state.fix.lat.toFixed(8)+', '+state.fix.lon.toFixed(8)):'-';document.getElementById('stable').textContent=fmtRoute(state.stable);document.getElementById('escape').textContent=fmtRoute(state.escape);}
function activeRoute(){return sel.value==='stable'?state.stable:state.escape}
function renderTable(){const r=activeRoute(), body=document.getElementById('rows');body.innerHTML='';if(!r)return; r.points.forEach((p,i)=>{let tr=document.createElement('tr');tr.innerHTML='<td>'+(i+1)+'</td><td>'+p.lat.toFixed(9)+'</td><td>'+p.lon.toFixed(9)+'</td><td>'+p.alt.toFixed(2)+'</td>';body.appendChild(tr)});}
function copyCsv(){const r=activeRoute();if(!r)return;let text='index,latitude,longitude,altitude\n'+r.points.map((p,i)=>`${i+1},${p.lat.toFixed(9)},${p.lon.toFixed(9)},${p.alt.toFixed(3)}`).join('\n');navigator.clipboard.writeText(text);}
async function poll(){try{let r=await fetch('/api/state',{cache:'no-store'});state=await r.json();renderInfo();renderTable();draw()}catch(e){document.getElementById('status').textContent='SUNUCU YOK'}setTimeout(poll,500)}
resize();poll();
</script>
</body></html>'''


class SharedState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.stable: Optional[Dict[str, Any]] = None
        self.escape: Optional[Dict[str, Any]] = None
        self.fix: Optional[Dict[str, float]] = None

    @staticmethod
    def _route(msg: StableGpsPath) -> Dict[str, Any]:
        return {
            'route_id': int(msg.route_id),
            'total_length_m': float(msg.total_length_m),
            'source_frame': str(msg.source_frame),
            'points': [
                {
                    'lat': float(p.latitude),
                    'lon': float(p.longitude),
                    'alt': float(p.altitude) if math.isfinite(float(p.altitude)) else 0.0,
                }
                for p in msg.points
                if math.isfinite(float(p.latitude)) and math.isfinite(float(p.longitude))
            ],
            'rx_unix': time.time(),
        }

    def set_stable(self, msg: StableGpsPath) -> None:
        with self.lock:
            self.stable = self._route(msg)

    def set_escape(self, msg: StableGpsPath) -> None:
        with self.lock:
            self.escape = self._route(msg)

    def set_fix(self, msg: NavSatFix) -> None:
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        with self.lock:
            self.fix = {
                'lat': float(msg.latitude),
                'lon': float(msg.longitude),
                'alt': float(msg.altitude) if math.isfinite(msg.altitude) else 0.0,
                'rx_unix': time.time(),
            }

    def json_bytes(self) -> bytes:
        with self.lock:
            payload = {'stable': self.stable, 'escape': self.escape, 'fix': self.fix}
        return json.dumps(payload, separators=(',', ':')).encode('utf-8')


class GpsRouteViewer(Node):
    def __init__(self) -> None:
        super().__init__('gps_route_viewer')
        self.declare_parameter('stable_topic', '/nav2_dry_run/stable_gps_path')
        self.declare_parameter('escape_topic', '/nav2_avoidance/escape_gps_path')
        self.declare_parameter('gps_topic', '/mavros/global_position/raw/fix')
        self.declare_parameter('bind_address', '127.0.0.1')
        self.declare_parameter('port', 8765)
        self.declare_parameter('auto_open_browser', True)

        self.state = SharedState()
        latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(
            StableGpsPath,
            str(self.get_parameter('stable_topic').value),
            self.state.set_stable,
            latched,
        )
        self.create_subscription(
            StableGpsPath,
            str(self.get_parameter('escape_topic').value),
            self.state.set_escape,
            latched,
        )
        self.create_subscription(
            NavSatFix,
            str(self.get_parameter('gps_topic').value),
            self.state.set_fix,
            sensor,
        )

        bind = str(self.get_parameter('bind_address').value)
        port = int(self.get_parameter('port').value)
        state = self.state

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):  # noqa: N802
                path = urlparse(self.path).path
                if path == '/api/state':
                    data = state.json_bytes()
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json; charset=utf-8')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                    return
                if path in ('/', '/index.html'):
                    data = HTML.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                    return
                self.send_error(404)

            def log_message(self, fmt, *args):
                return

        self.httpd = ThreadingHTTPServer((bind, port), Handler)
        self.http_thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.http_thread.start()

        display_host = '127.0.0.1' if bind in ('0.0.0.0', '::') else bind
        self.url = f'http://{display_host}:{port}'
        self.get_logger().info(
            'GPS rota viewer hazir.\n'
            f'  Stable: {self.get_parameter("stable_topic").value}\n'
            f'  Escape: {self.get_parameter("escape_topic").value}\n'
            f'  Current GPS: {self.get_parameter("gps_topic").value}\n'
            f'  Tarayici: {self.url}'
        )

        if bool(self.get_parameter('auto_open_browser').value):
            threading.Timer(0.8, lambda: webbrowser.open(self.url)).start()

    def destroy_node(self):
        try:
            self.httpd.shutdown()
            self.httpd.server_close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GpsRouteViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
