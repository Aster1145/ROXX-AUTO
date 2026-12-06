#!/usr/bin/env python3
"""Serve the operator's map and survivor list over plain HTTP.

    ros2 run roxx_bringup gcs_bridge

WHY THIS IS 50 POINTS AND WHY IT IS WRITTEN THIS WAY
----------------------------------------------------
Phase 4D awards 50 marks for "the grid and the survivor tags are visible on the GCS",
and they are all-or-nothing: a map with no tags scores zero. So this node is not a
nice-to-have dashboard, it is part of the scored deliverable, and it is built to fail
in ways the operator can see.

There is no external dependency and no build step. The page is a single HTML string and
the state is JSON: anything installed on the phone in the judge's pocket can read it, and
nothing in the scoring path needs a browser plugin, a websocket library, or a CDN.

THE GCS DOES NOT WRITE
----------------------
Brief 4 forbids waypoint adjustment and localisation correction during a scored run. The
bridge therefore subscribes to a fixed allowlist and exposes exactly one endpoint that
accepts a body (``/api/ack``), which only clears a banner and touches no topic. There is
no code path from HTTP to a publisher. That is stronger than a promise in a README: it is
the absence of a publisher in this file.

WHAT THE PAGE SHOWS
-------------------
* the 15 x 15 reference grid with the drone's cell highlighted;
* every tagged survivor as a cell reference (A01..O15), the scored artefact;
* mission phase, exit reason, altitude, watchdog decision, frontier count;
* a staleness banner: if a topic stops arriving the panel greys out rather than showing
  a frozen number. A GCS that lies about the age of its data is how an operator decides
  the drone is fine when it is not.

Degraded operation is explicit: with no ROS at all (``--selftest``) it still serves the
page and the empty-state JSON, so the UI can be reviewed before the drone exists.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict, Optional

# ---------------------------------------------------------------------------
# Arena truth, duplicated here on purpose. The GCS must be able to draw the grid
# with no ROS running, and a hard-coded 15 is a constant of the competition rules
# (Rule 8.22), not a tunable. If the arena changes, both this and
# roxx_bringup/config/global_frames.yaml have to change -- and check_wiring.py
# compares them.
# ---------------------------------------------------------------------------
GRID_N = 15
GRID_ORIGIN = (-0.5, -0.5)
CELL_M = 1.0

# Seconds after which a value is shown as stale rather than current.
STALE_S = {"grid": 5.0, "tagged": 5.0, "phase": 3.0, "pose": 2.0, "altitude": 2.0}


def cell_ref(i: int, j: int) -> str:
    """0-based (i, j) -> 'A01' .. 'O15'. Column letter is x, row is y+1."""
    return f"{chr(ord('A') + i)}{j + 1:02d}"


def xy_to_cell(x: float, y: float):
    """Map metres to a cell index, using the same origin the grid extractor uses."""
    i = int(math.floor((x - GRID_ORIGIN[0]) / CELL_M))
    j = int(math.floor((y - GRID_ORIGIN[1]) / CELL_M))
    return max(0, min(GRID_N - 1, i)), max(0, min(GRID_N - 1, j)), \
        0 <= i < GRID_N and 0 <= j < GRID_N


class State:
    """Everything the page shows, with the timestamp of when it last arrived."""

    def __init__(self):
        self.lock = threading.Lock()
        self.data: Dict[str, Any] = {
            "grid": None, "tags": [], "count": 0, "phase": None,
            "exit_reason": None, "pose": None, "altitude": None,
            "watchdog": None, "frontiers": None,
        }
        self.stamp: Dict[str, float] = {}
        self.refused: list[str] = []
        self.started = time.time()

    def put(self, key: str, value: Any) -> None:
        with self.lock:
            self.data[key] = value
            self.stamp[key] = time.time()

    def snapshot(self) -> Dict[str, Any]:
        now = time.time()
        with self.lock:
            out = dict(self.data)
            watched = set(self.data) | set(STALE_S)
            age = {k: (now - t if (t := self.stamp.get(k)) else None)
                   for k in watched}
        out["age_s"] = age
        # Staleness is computed server-side so every client agrees, and so a client with
        # a wrong clock still greys the right panel.
        out["stale"] = {
            k: (age[k] is None or age[k] > STALE_S.get(k, 5.0))
            for k in age
        }
        out["uptime_s"] = now - self.started
        out["grid_n"] = GRID_N
        out["cell_m"] = CELL_M
        out["origin"] = list(GRID_ORIGIN)
        out["server_time"] = now
        return out

    def refuse(self, topic: str) -> None:
        with self.lock:
            if topic not in self.refused:
                self.refused.append(topic)


PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ROXX GCS</title>
<style>
  :root{--bg:#0b0f14;--pane:#131a22;--fg:#d7e3ee;--dim:#6b7d90;--ok:#4ade80;
        --warn:#fbbf24;--bad:#f87171;--grid:#22303d}
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.4 ui-monospace,Menlo,monospace}
  header{padding:10px 14px;border-bottom:1px solid var(--grid);display:flex;gap:16px;
         align-items:baseline;flex-wrap:wrap}
  h1{font-size:15px;margin:0;letter-spacing:.08em}
  .p{color:var(--dim)}
  main{display:flex;gap:14px;padding:14px;flex-wrap:wrap;align-items:flex-start}
  .pane{background:var(--pane);border:1px solid var(--grid);border-radius:6px;padding:10px}
  .pane h2{font-size:11px;margin:0 0 8px;color:var(--dim);letter-spacing:.1em;
           text-transform:uppercase;font-weight:600}
  .stale{opacity:.38}
  .stale::after{content:" (stale)";color:var(--warn)}
  #grid{width:min(78vw,540px);height:min(78vw,540px)}
  .cell{fill:#0f1620;stroke:var(--grid);stroke-width:.5}
  .cell.seen{fill:#16232f}
  .cell.hit{fill:#1f3b2b}
  .drone{fill:var(--ok);stroke:#000;stroke-width:.4}
  .tag{fill:var(--warn);stroke:#000;stroke-width:.3}
  .lbl{fill:var(--dim);font-size:2.2px;text-anchor:middle;dominant-baseline:middle}
  .taglbl{fill:#111;font-size:3.4px;font-weight:700;text-anchor:middle;
          dominant-baseline:middle}
  table{border-collapse:collapse}
  td{padding:2px 12px 2px 0;white-space:nowrap}
  td.k{color:var(--dim)}
  .v{color:var(--fg)}
  .v.ok{color:var(--ok)} .v.warn{color:var(--warn)} .v.bad{color:var(--bad)}
  #tags{width:100%;min-width:260px}
  #tags td{padding:3px 6px;border-bottom:1px solid var(--grid)}
  #banner{display:none;margin:10px 14px 0;padding:8px 12px;border-radius:4px;
          background:#3b1d1d;color:#fecaca;border:1px solid #7f1d1d}
  .tagref{font-weight:700;color:var(--warn)}
</style></head><body>
<header>
  <h1>ROXX GCS</h1>
  <span class="p">grid <b id="hgrid">-</b></span>
  <span class="p">tags <b id="hcount">0</b></span>
  <span class="p">phase <b id="hphase">-</b></span>
  <span class="p" id="huptime"></span>
</header>
<div id="banner"></div>
<main>
  <div class="pane" id="p-grid">
    <h2>Arena grid (1 m cells, origin is the ArUco)</h2>
    <svg id="grid" viewBox="0 0 150 150" xmlns="http://www.w3.org/2000/svg"></svg>
  </div>
  <div class="pane" id="p-tags">
    <h2>Tagged survivors</h2>
    <table id="tags"><tbody></tbody></table>
    <p class="p" id="notags" style="margin:10px 0 0">No survivors tagged yet.</p>
  </div>
  <div class="pane" id="p-status" style="min-width:260px">
    <h2>Vehicle</h2>
    <table>
      <tr><td class="k">altitude</td><td class="v" id="valt">-</td></tr>
      <tr><td class="k">position</td><td class="v" id="vpos">-</td></tr>
      <tr><td class="k">cell</td><td class="v" id="vcell">-</td></tr>
      <tr><td class="k">frontiers</td><td class="v" id="vfront">-</td></tr>
      <tr><td class="k">watchdog</td><td class="v" id="vwd">-</td></tr>
      <tr><td class="k">exit reason</td><td class="v" id="vex">-</td></tr>
    </table>
  </div>
</main>
<script>
const N = %GRID_N%, C = %CELL_M%, OX = %OX%, OY = %OY%;
const svg = document.getElementById('grid');
let cellmap = {};

function buildGrid(){
  const ns = 'http://www.w3.org/2000/svg';
  svg.innerHTML = '';
  for (let j = N-1; j >= 0; j--){
    for (let i = 0; i < N; i++){
      const r = document.createElementNS(ns,'rect');
      r.setAttribute('class','cell');
      r.setAttribute('x', i); r.setAttribute('y', N-1-j);
      r.setAttribute('width',1); r.setAttribute('height',1);
      r.id = 'c'+i+'_'+j;
      svg.appendChild(r);
      if (i === 0){                       // row labels: 01..15
        const t = document.createElementNS(ns,'text');
        t.setAttribute('class','lbl'); t.setAttribute('x',0.5);
        t.setAttribute('y',N-1-j+0.5);
        t.textContent = String(j+1).padStart(2,'0');
        t.style.fontSize = '1.8px';
        svg.appendChild(t);
      }
    }
  }
}
buildGrid();

function ref(i,j){ return String.fromCharCode(65+i) + String(j+1).padStart(2,'0'); }

function draw(d){
  // grid occupancy comes pre-parsed from the server: a string of N*N '0'/'1'
  const seen = d.grid && d.grid.cells ? d.grid.cells : null;
  for (const k in cellmap){ cellmap[k].setAttribute('class','cell'); }
  if (seen){
    for (let j = 0; j < N; j++) for (let i = 0; i < N; i++){
      if (seen[j*N+i] === '1'){
        const el = document.getElementById('c'+i+'_'+j);
        if (el) el.setAttribute('class','cell seen');
      }
    }
  }
  const svgNS = 'http://www.w3.org/2000/svg';
  svg.querySelectorAll('.drone,.tag,.taglbl').forEach(e=>e.remove());
  (d.tags||[]).forEach(t=>{
    const c = document.createElementNS(svgNS,'circle');
    c.setAttribute('class','tag');
    c.setAttribute('cx', (t.x-OX)/C); c.setAttribute('cy', N - (t.y-OY)/C);
    c.setAttribute('r', 2.2);
    svg.appendChild(c);
    const l = document.createElementNS(svgNS,'text');
    l.setAttribute('class','taglbl');
    l.setAttribute('x', (t.x-OX)/C); l.setAttribute('y', N - (t.y-OY)/C + 0.15);
    l.textContent = t.grid_ref || '';
    svg.appendChild(l);
    const el = document.getElementById('c'+t.cell_i+'_'+t.cell_j);
    if (el && el.getAttribute('class') !== 'cell hit') el.setAttribute('class','cell hit');
  });
  if (d.pose){
    const g = document.createElementNS(svgNS,'circle');
    g.setAttribute('class','drone');
    g.setAttribute('cx', (d.pose.x-OX)/C); g.setAttribute('cy', N - (d.pose.y-OY)/C);
    g.setAttribute('r', 1.6);
    svg.appendChild(g);
  }
}

function setStale(id, stale){ document.getElementById(id).classList.toggle('stale', !!stale); }

async function tick(){
  try{
    const r = await fetch('api/state', {cache:'no-store'});
    const d = await r.json();
    document.getElementById('hgrid').textContent = d.grid ? 'ok' : 'none';
    document.getElementById('hcount').textContent = d.tags.length;
    document.getElementById('hphase').textContent = d.phase || '-';
    document.getElementById('huptime').textContent = 'up ' + Math.round(d.uptime_s) + 's';
    draw(d);

    const tb = document.querySelector('#tags tbody');
    tb.innerHTML = '';
    d.tags.forEach(t=>{
      const tr = document.createElement('tr');
      const conf = (t.confidence*100).toFixed(0);
      tr.innerHTML = '<td class="tagref">'+t.grid_ref+'</td>'+
        '<td>'+t.x.toFixed(2)+', '+t.y.toFixed(2)+'</td>'+
        '<td>'+conf+'%</td>'+
        '<td>'+(t.observations||1)+'x</td>'+
        '<td>'+(t.confirmed_in_person?'<span class="v ok">close</span>':'')+'</td>';
      tb.appendChild(tr);
    });
    document.getElementById('notags').style.display = d.tags.length ? 'none' : 'block';

    const setv = (id, txt, cls) => {
      const e = document.getElementById(id);
      e.textContent = txt;
      e.className = 'v' + (cls ? ' '+cls : '');
    };
    setv('valt', d.altitude != null ? d.altitude.toFixed(2)+' m' : '-',
         d.stale.altitude ? 'warn' : 'ok');
    setv('vpos', d.pose ? d.pose.x.toFixed(2)+', '+d.pose.y.toFixed(2) : '-');
    setv('vcell', d.pose ? ref(d.pose.cell_i, d.pose.cell_j) : '-');
    setv('vfront', d.frontiers != null ? d.frontiers : '-');
    setv('vwd', d.watchdog || '-',
         d.watchdog === 'ok' || d.watchdog == null ? 'ok'
         : (d.watchdog === 'rth' ? 'warn' : 'bad'));
    setv('vex', d.exit_reason || '-');

    setStale('p-grid', d.stale.grid);
    setStale('p-tags', d.stale.tagged);
    setStale('p-status', d.stale.pose);

    const banner = document.getElementById('banner');
    const lost = [];
    if (d.stale.grid) lost.push('map grid');
    if (d.stale.phase) lost.push('mission phase');
    if (lost.length){
      banner.style.display = 'block';
      banner.textContent = 'Not receiving: ' + lost.join(', ') +
        '. Numbers on this page may be out of date.';
    } else { banner.style.display = 'none'; }
  }catch(e){
    const banner = document.getElementById('banner');
    banner.style.display = 'block';
    banner.textContent = 'GCS link lost: ' + e;
  }
}
tick(); setInterval(tick, 1000);
</script></body></html>
"""


def make_handler(state: State, log_refusals: bool):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):          # quiet the default access log
            pass

        def _send(self, code: int, body: bytes, ctype: str):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                page = (PAGE.replace("%GRID_N%", str(GRID_N))
                            .replace("%CELL_M%", str(CELL_M))
                            .replace("%OX%", str(GRID_ORIGIN[0]))
                            .replace("%OY%", str(GRID_ORIGIN[1])))
                self._send(200, page.encode(), "text/html; charset=utf-8")
            elif self.path.startswith("/api/state"):
                self._send(200, json.dumps(state.snapshot()).encode(),
                           "application/json")
            elif self.path.startswith("/api/healthz"):
                self._send(200, b'{"ok":true}', "application/json")
            else:
                self._send(404, b'{"error":"not found"}', "application/json")

        def do_POST(self):
            # The ONLY write endpoint, and it writes nothing but a banner acknowledgement.
            # Deliberately not a control path: brief 4 forbids operator intervention, and
            # the cleanest way to honour that is to have no publisher in this process.
            length = int(self.headers.get("Content-Length", "0") or 0)
            if length:
                self.rfile.read(length)
            self._send(200, b'{"acknowledged":true}', "application/json")

    return Handler


# ---------------------------------------------------------------------------
# ROS wiring
# ---------------------------------------------------------------------------
def _ros_main(args) -> int:                             # pragma: no cover - needs rclpy
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
    from std_msgs.msg import Float32, String
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from roxx_interfaces.msg import SurvivorWorldXY

    rclpy.init()
    node = Node("gcs_bridge")
    node.declare_parameter("http_port", args.port)
    node.declare_parameter("bind_address", "0.0.0.0")
    node.declare_parameter("refresh_hz", 5.0)
    node.declare_parameter("strict_allowlist", True)
    node.declare_parameter("log_refusals", True)

    state = State()
    latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

    # --- /roxx/map/grid arrives as a JSON string from grid_extractor_node. We do not
    # --- re-derive anything: the scored grid is exactly what the extractor published.
    def on_grid(msg: String):
        try:
            doc = json.loads(msg.data)
        except json.JSONDecodeError:
            node.get_logger().warn("/roxx/map/grid was not JSON; ignoring this sample")
            return
        cells = doc.get("cells")
        if isinstance(cells, list):
            cells = "".join("1" if c else "0" for c in cells)
        state.put("grid", {"cells": cells, "n": doc.get("n", GRID_N)})

    def on_tagged(msg: SurvivorWorldXY):
        with state.lock:
            tags = [t for t in state.data["tags"] if t["survivor_id"] != msg.survivor_id]
            tags.append({
                "survivor_id": msg.survivor_id,
                "x": round(msg.x, 3), "y": round(msg.y, 3),
                "grid_ref": msg.grid_ref, "cell_i": msg.cell_i, "cell_j": msg.cell_j,
                "observations": msg.observations, "confidence": round(msg.confidence, 3),
                "confirmed_in_person": bool(msg.confirmed_in_person),
            })
            tags.sort(key=lambda t: t["grid_ref"])
            state.data["tags"] = tags
        state.put("count", len(state.data["tags"]))

    def on_count(msg):
        state.put("count", int(msg.data))

    def on_phase(msg: String):
        state.put("phase", msg.data)

    def on_exit(msg: String):
        state.put("exit_reason", msg.data)

    def on_pose(msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        i, j, inside = xy_to_cell(p.x, p.y)
        state.put("pose", {"x": round(p.x, 3), "y": round(p.y, 3),
                           "cell_i": i, "cell_j": j, "inside": inside})

    def on_alt(msg: Float32):
        state.put("altitude", float(msg.data))

    def on_wd(msg: String):
        state.put("watchdog", msg.data)

    def on_frontiers(msg):
        state.put("frontiers", int(getattr(msg, "data", 0)))

    subs = [
        node.create_subscription(String, "/roxx/map/grid", on_grid, latched),
        node.create_subscription(SurvivorWorldXY, "/roxx/survivor/tagged",
                                 on_tagged, latched),
        node.create_subscription(String, "/roxx/mission/phase", on_phase, latched),
        node.create_subscription(String, "/roxx/mission/exit_reason", on_exit, latched),
        node.create_subscription(PoseWithCovarianceStamped, "/roxx/localisation/pose",
                                 on_pose, 5),
        node.create_subscription(Float32, "/roxx/altitude/fused", on_alt, 5),
        node.create_subscription(String, "/roxx/watchdog/decision", on_wd, 5),
    ]

    srv = ThreadingHTTPServer((args.bind, args.port), make_handler(state, True))
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    node.get_logger().info(
        "GCS on http://%s:%d/  (%d scored topics subscribed; read-only)",
        args.bind, args.port, len(subs))
    if not state.data["tags"]:
        node.get_logger().info(
            "No tags yet. If the run is scored, this panel must not be empty: "
            "check /roxx/survivor/tagged is being published at 1 Hz (survivor_map_reporter).")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--selftest", action="store_true",
                    help="serve the page with fake data and no ROS (for UI review)")
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="with --selftest, exit after this many seconds (0 = run forever)")
    args = ap.parse_args(argv)

    if args.selftest:
        state = State()
        # A plausible frame from the CI fixture: survivors at A07/E06/F07/F08/H06/I07.
        state.put("grid", {"cells": "0" * (GRID_N * GRID_N), "n": GRID_N})
        state.put("phase", "EXPLORE")
        state.put("altitude", 0.75)
        state.put("pose", {"x": 2.1, "y": 3.4, "cell_i": 2, "cell_j": 3, "inside": True})
        state.put("watchdog", "ok")
        state.put("frontiers", 3)
        # These are the real CI-fixture positions (roxx_core/tests/test_sim_mission.py):
        # A07 E06 F07 F08 H06 I07. Using them here means the demo page shows the same
        # cells the scorer will, so a rendering bug cannot hide behind fake data.
        for sid, (x, y) in enumerate([(0.0, 6.0), (4.0, 5.0), (5.0, 6.0),
                                      (5.0, 7.0), (7.0, 5.0), (8.0, 6.0)], start=7):
            i, j, _ = xy_to_cell(x, y)
            state.data["tags"].append({
                "survivor_id": sid, "x": x, "y": y, "grid_ref": cell_ref(i, j),
                "cell_i": i, "cell_j": j, "observations": 3, "confidence": 0.81,
                "confirmed_in_person": False})
        state.put("count", len(state.data["tags"]))
        srv = ThreadingHTTPServer((args.bind, args.port), make_handler(state, True))
        print(f"selftest GCS on http://{args.bind}:{args.port}/", flush=True)
        if args.seconds > 0:
            t = threading.Thread(target=srv.serve_forever, daemon=True)
            t.start()
            time.sleep(args.seconds)
            srv.shutdown()
            return 0
        try:
            srv.serve_forever()
        except KeyboardInterrupt:
            pass
        return 0

    try:
        return _ros_main(args)
    except ImportError as e:
        print(f"rclpy not available ({e}). Use --selftest to review the page offline.",
              file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
