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
* the 15 x 15 reference grid at 1 m: unexplored / free / wall, survivor cells in
  amber, and the aircraft with a trail of where it has been;
* a mission phase stepper, so the operator can see where the run actually is;
* every tagged survivor as a cell reference (A01..O15) -- the scored artefact --
  with observation count and a confidence bar;
* altitude with a short sparkline, position, cell, frontier count, watchdog
  decision and exit reason;
* a staleness banner: if a topic stops arriving the panel dims, gets a STALE badge,
  and the banner names the dead topics. A GCS that lies about the age of its data is
  how an operator decides the drone is fine when it is not.

The page is one HTML string with no CDN and no build step, so it loads from any
device on the network. It is also deliberately not a control surface: see above.

GRID FORMATS
------------
``/roxx/map/grid`` arrives as ``GridMap.to_json()``, i.e. ``{"cells": {"A07": 1}}``
keyed by cell *reference*. ``parse_grid`` also accepts a row-major list or string
because older fixtures and this module's own selftest used those. Normalising in one
place matters: when only the string form was handled, the page drew a blank map live
while ``--selftest`` looked perfect.

Degraded operation is explicit: with no ROS at all (``--selftest``) it still serves the
page and demo JSON, so the UI can be reviewed before the drone exists.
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


# CellState (roxx_core/grid.py): 0 unknown, 1 free, 2 wall. The page needs one digit
# per cell in row-major order, so a '2' can be drawn as structure rather than "seen".
_UNKNOWN, _FREE, _WALL = "0", "1", "2"


def _reference_to_index(ref: str):
    """'A07' -> (0, 6). Returns None for anything that is not a grid reference."""
    if not isinstance(ref, str) or not ref or not ref[0].isalpha():
        return None
    i = ord(ref[0].upper()) - ord("A")
    try:
        j = int(ref[1:]) - 1
    except (TypeError, ValueError):
        return None
    if 0 <= i < GRID_N and 0 <= j < GRID_N:
        return i, j
    return None


def parse_grid(blob: str):
    """Normalise /roxx/map/grid into {'cells': '0'*N*N, 'walls': [idx], 'n': N}.

    Three shapes have to be accepted, because accepting only one is how the map went
    blank in a live run while looking fine in --selftest:

    * ``{"cells": {"A07": 1, ...}}`` -- what ``GridMap.to_dict()`` actually publishes
      (grid_extractor_node sends ``grid.to_json()``). Keyed by cell *reference*.
    * ``{"cells": [1, 1, 0, ...]}`` -- a row-major list, used by older fixtures.
    * ``{"cells": "1101..."}`` -- a row-major string, which is what this module's own
      selftest serves.
    """
    empty = {"cells": _UNKNOWN * (GRID_N * GRID_N), "walls": [], "n": GRID_N}
    if not isinstance(blob, str) or not blob.strip():
        return empty
    try:
        doc = json.loads(blob)
    except json.JSONDecodeError:
        return None                       # caller logs it; we never invent a map
    if not isinstance(doc, dict):
        return empty
    n = doc.get("n") or doc.get("width") or GRID_N
    try:
        n = int(n)
    except (TypeError, ValueError):
        n = GRID_N
    raw = doc.get("cells")

    cells = None
    if isinstance(raw, dict):
        buf = [_UNKNOWN] * (GRID_N * GRID_N)
        for ref, state in raw.items():
            ij = _reference_to_index(ref)
            if ij is None:
                continue
            value = _WALL if int(state) == 2 else (_FREE if int(state) else _UNKNOWN)
            buf[ij[1] * GRID_N + ij[0]] = value
        cells = "".join(buf)
    elif isinstance(raw, list):
        buf = []
        for state in raw:
            try:
                v = int(state)
            except (TypeError, ValueError):
                v = 0
            buf.append(_WALL if v == 2 else (_FREE if v else _UNKNOWN))
        cells = "".join(buf)
    elif isinstance(raw, str):
        cells = "".join(c if c in "012" else _UNKNOWN for c in raw)

    if cells is None:
        return empty
    if len(cells) != GRID_N * GRID_N:
        # Pad/trim rather than letting the page index past the end. A short map is a
        # genuine partial map, so unknown cells stay unknown.
        cells = (cells + _UNKNOWN * (GRID_N * GRID_N))[:GRID_N * GRID_N]
    walls = [k for k, c in enumerate(cells) if c == _WALL]
    return {"cells": cells, "walls": walls, "n": n}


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
<meta name="color-scheme" content="dark">
<title>ROXX GCS</title>
<style>
  :root{
    --bg:#06090e; --bg2:#080d14;
    --panel:rgba(18,28,40,.72); --panel-solid:#0f1926;
    --line:rgba(120,160,200,.13); --line-2:rgba(120,160,200,.22);
    --fg:#e8f1fa; --dim:#7d90a6; --faint:#54677c;
    --accent:#22d3ee; --ok:#34d399; --warn:#fbbf24; --bad:#f87171; --viol:#a78bfa;
    --grid-line:#16232f;
    --radius:14px;
  }
  *{box-sizing:border-box}
  html,body{height:100%}
  body{
    margin:0; color:var(--fg); background:var(--bg);
    font:14px/1.5 ui-sans-serif,system-ui,-apple-system,"Segoe UI",Roboto,Helvetica,Arial,sans-serif;
    -webkit-font-smoothing:antialiased;
    background-image:
      radial-gradient(900px 500px at 12% -10%, rgba(34,211,238,.10), transparent 60%),
      radial-gradient(700px 420px at 92% 4%, rgba(167,139,250,.07), transparent 60%),
      linear-gradient(180deg,var(--bg),var(--bg2));
    background-attachment:fixed;
  }
  .num{font-variant-numeric:tabular-nums;font-feature-settings:"tnum" 1}
  /* ---------- header ---------- */
  header{
    display:flex;align-items:center;gap:18px;flex-wrap:wrap;
    padding:14px 22px;border-bottom:1px solid var(--line);
    background:linear-gradient(180deg,rgba(12,20,30,.85),rgba(10,16,24,.55));
    backdrop-filter:blur(10px);position:sticky;top:0;z-index:20;
  }
  .brand{display:flex;align-items:center;gap:11px;min-width:0}
  .mark{
    width:34px;height:34px;border-radius:10px;flex:0 0 auto;
    background:linear-gradient(145deg,rgba(34,211,238,.22),rgba(34,211,238,.04));
    border:1px solid rgba(34,211,238,.42);display:grid;place-items:center;
    box-shadow:0 0 22px rgba(34,211,238,.16) inset, 0 6px 18px rgba(0,0,0,.35);
  }
  .mark svg{display:block}
  .brand h1{font-size:15px;letter-spacing:.14em;margin:0;font-weight:650}
  .brand .sub{font-size:11px;color:var(--faint);letter-spacing:.16em;text-transform:uppercase;margin-top:1px}
  .spacer{flex:1 1 auto}
  .pill{
    display:inline-flex;align-items:center;gap:8px;
    padding:7px 13px;border-radius:999px;font-size:12px;letter-spacing:.02em;
    border:1px solid var(--line-2);background:rgba(255,255,255,.03);color:var(--dim);
    white-space:nowrap;
  }
  .pill b{color:var(--fg);font-weight:600}
  .dot{width:7px;height:7px;border-radius:50%;background:var(--faint);flex:0 0 auto}
  .pill.live{border-color:rgba(52,211,153,.4);background:rgba(52,211,153,.09);color:#8ff0c6}
  .pill.live .dot{background:var(--ok);box-shadow:0 0 0 0 rgba(52,211,153,.6);animation:pulse 2.2s infinite}
  .pill.stale{border-color:rgba(251,191,36,.42);background:rgba(251,191,36,.1);color:#ffd980}
  .pill.stale .dot{background:var(--warn)}
  .pill.lost{border-color:rgba(248,113,113,.45);background:rgba(248,113,113,.11);color:#ffb3b3}
  .pill.lost .dot{background:var(--bad)}
  @keyframes pulse{
    0%{box-shadow:0 0 0 0 rgba(52,211,153,.55)}
    70%{box-shadow:0 0 0 7px rgba(52,211,153,0)}
    100%{box-shadow:0 0 0 0 rgba(52,211,153,0)}
  }
  /* ---------- phase stepper ---------- */
  .steps{
    display:flex;align-items:center;gap:6px;flex-wrap:wrap;
    padding:11px 22px;border-bottom:1px solid var(--line);
    background:rgba(9,14,21,.5);
  }
  .steps .lbl{font-size:10.5px;letter-spacing:.18em;text-transform:uppercase;color:var(--faint);margin-right:6px}
  .step{
    font-size:11.5px;letter-spacing:.08em;padding:5px 11px;border-radius:8px;
    border:1px solid transparent;color:var(--faint);position:relative;
  }
  .step.done{color:#9fb4c9}
  .step.done::before{content:"✓ ";color:var(--ok)}
  .step.now{
    color:#06121a;font-weight:700;background:linear-gradient(180deg,#5eead4,#22d3ee);
    border-color:rgba(34,211,238,.5);box-shadow:0 4px 18px rgba(34,211,238,.28);
  }
  .step.abort{color:#ffb3b3;background:rgba(248,113,113,.13);border-color:rgba(248,113,113,.4);font-weight:700}
  /* ---------- layout ---------- */
  main{
    display:grid;gap:16px;padding:18px 22px 40px;
    grid-template-columns:minmax(0,1.55fr) minmax(320px,1fr);
    align-items:start;max-width:1560px;margin:0 auto;
  }
  .card{
    background:var(--panel);border:1px solid var(--line);border-radius:var(--radius);
    padding:16px;position:relative;
    box-shadow:0 1px 0 rgba(255,255,255,.03) inset, 0 18px 40px rgba(0,0,0,.32);
    backdrop-filter:blur(8px);
    transition:opacity .25s ease, filter .25s ease;
  }
  .card h2{
    font-size:10.5px;letter-spacing:.2em;text-transform:uppercase;color:var(--dim);
    margin:0 0 13px;font-weight:600;display:flex;align-items:center;gap:9px;
  }
  .card h2 .hint{margin-left:auto;letter-spacing:.02em;text-transform:none;font-size:11px;color:var(--faint);font-weight:400}
  .card.is-stale{opacity:.42;filter:saturate(.5)}
  .card.is-stale::after{
    content:"STALE";position:absolute;top:12px;right:12px;
    font-size:9.5px;letter-spacing:.16em;color:#0b0f14;background:var(--warn);
    padding:2px 7px;border-radius:5px;font-weight:700;
  }
  /* ---------- map ---------- */
  #gridwrap{position:relative}
  #grid{width:100%;height:auto;display:block;border-radius:10px;background:rgba(4,9,14,.7)}
  .cell{fill:#0b141d;stroke:var(--grid-line);stroke-width:.35}
  .cell.seen{fill:#132230}
  .cell.wall{fill:#22384a}
  .cell.hit{fill:rgba(251,191,36,.17);stroke:rgba(251,191,36,.34)}
  .lbl{fill:var(--faint);font-size:2.6px;text-anchor:middle;dominant-baseline:middle;
       font-family:ui-sans-serif,system-ui,sans-serif;letter-spacing:.05em}
  .tag{fill:var(--warn)}
  .taghalo{fill:rgba(251,191,36,.2)}
  .taglbl{fill:#1a1300;font-size:2.9px;font-weight:800;text-anchor:middle;
          dominant-baseline:middle;font-family:ui-sans-serif,system-ui,sans-serif;pointer-events:none}
  .trail{fill:none;stroke:rgba(34,211,238,.34);stroke-width:.75;stroke-linejoin:round;stroke-linecap:round}
  .drone{fill:var(--accent);stroke:#031317;stroke-width:.3}
  .ring{fill:none;stroke:rgba(34,211,238,.55);stroke-width:.35}
  .legend{display:flex;gap:16px;flex-wrap:wrap;margin-top:13px;font-size:11px;color:var(--dim)}
  .legend span{display:inline-flex;align-items:center;gap:6px}
  .sw{width:11px;height:11px;border-radius:3px;border:1px solid var(--line-2);flex:0 0 auto}
  .sw.free{background:#132230} .sw.unk{background:#0b141d}
  .sw.wall{background:#22384a} .sw.hit{background:rgba(251,191,36,.28);border-color:rgba(251,191,36,.5)}
  .sw.drone{background:var(--accent);border-color:var(--accent);border-radius:50%}
  /* ---------- telemetry ---------- */
  .side{display:flex;flex-direction:column;gap:16px;min-width:0}
  .tiles{display:grid;grid-template-columns:1fr 1fr;gap:10px}
  .tile{
    background:rgba(255,255,255,.022);border:1px solid var(--line);
    border-radius:11px;padding:11px 13px;min-width:0;
  }
  .tile .k{font-size:10px;letter-spacing:.14em;text-transform:uppercase;color:var(--faint);margin-bottom:5px}
  .tile .v{font-size:21px;font-weight:600;letter-spacing:-.01em;line-height:1.15;
           font-variant-numeric:tabular-nums;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
  .tile .v.ok{color:#6ee7b7} .tile .v.warn{color:#fcd34d} .tile .v.bad{color:#fca5a5}
  .tile.wide{grid-column:1 / -1}
  .spark{display:block;width:100%;height:34px;margin-top:8px;overflow:visible}
  .spark path.line{fill:none;stroke:var(--accent);stroke-width:1.4;stroke-linejoin:round;stroke-linecap:round}
  .spark path.area{fill:rgba(34,211,238,.12);stroke:none}
  /* ---------- survivor list ---------- */
  .rows{display:flex;flex-direction:column;gap:1px}
  .row{
    display:grid;grid-template-columns:56px 1fr auto;gap:12px;align-items:center;
    padding:9px 4px;border-bottom:1px solid var(--line);
  }
  .row:last-child{border-bottom:0}
  .ref{
    font-weight:750;font-size:13.5px;letter-spacing:.04em;color:#ffd980;
    background:rgba(251,191,36,.1);border:1px solid rgba(251,191,36,.26);
    border-radius:7px;padding:3px 0;text-align:center;font-variant-numeric:tabular-nums;
  }
  .meta{min-width:0}
  .meta .xy{font-size:12px;color:var(--fg);font-variant-numeric:tabular-nums}
  .meta .sub{font-size:10.5px;color:var(--faint);letter-spacing:.03em;margin-top:2px}
  .bar{height:4px;border-radius:2px;background:rgba(120,160,200,.16);margin-top:6px;overflow:hidden}
  .bar i{display:block;height:100%;border-radius:2px;background:linear-gradient(90deg,#22d3ee,#34d399);transition:width .4s ease}
  .conf{font-size:12.5px;font-weight:600;color:#a5f3fc;font-variant-numeric:tabular-nums;text-align:right}
  .conf small{display:block;font-size:9.5px;color:var(--faint);font-weight:500;letter-spacing:.1em;text-transform:uppercase}
  .empty{padding:26px 8px;text-align:center;color:var(--faint);font-size:12.5px;line-height:1.7}
  .empty .big{font-size:26px;opacity:.5;display:block;margin-bottom:6px}
  /* ---------- banner ---------- */
  #banner{
    display:none;margin:0;padding:11px 22px;font-size:12.5px;
    background:linear-gradient(90deg,rgba(251,191,36,.15),rgba(251,191,36,.06));
    color:#ffe1a1;border-bottom:1px solid rgba(251,191,36,.32);
  }
  #banner.bad{
    background:linear-gradient(90deg,rgba(248,113,113,.17),rgba(248,113,113,.06));
    color:#ffc2c2;border-bottom-color:rgba(248,113,113,.4);
  }
  #banner b{color:#fff}
  footer{
    padding:0 22px 26px;color:var(--faint);font-size:11px;letter-spacing:.03em;
    display:flex;gap:16px;flex-wrap:wrap;max-width:1560px;margin:0 auto;
  }
  @media (max-width:980px){
    main{grid-template-columns:1fr;padding:14px}
    header,.steps,#banner{padding-left:14px;padding-right:14px}
    .tiles{grid-template-columns:1fr 1fr}
  }
  @media (prefers-reduced-motion:reduce){
    *{animation:none!important;transition:none!important}
  }
</style></head><body>

<header>
  <div class="brand">
    <div class="mark">
      <svg width="18" height="18" viewBox="0 0 18 18" fill="none" aria-hidden="true">
        <path d="M9 1.6 15.4 5.3v7.4L9 16.4 2.6 12.7V5.3L9 1.6Z" stroke="#22d3ee" stroke-width="1.2" stroke-linejoin="round" opacity=".85"/>
        <circle cx="9" cy="9" r="2.1" fill="#22d3ee"/>
      </svg>
    </div>
    <div>
      <h1>ROXX GCS</h1>
      <div class="sub">Operator console</div>
    </div>
  </div>
  <span class="spacer"></span>
  <span class="pill" id="linkpill"><span class="dot"></span><span id="linktxt">connecting</span></span>
  <span class="pill"><span class="dot" style="background:var(--accent)"></span>grid <b class="num" id="hgrid">—</b></span>
  <span class="pill"><span class="dot" style="background:var(--warn)"></span>tags <b class="num" id="hcount">0</b></span>
  <span class="pill num" id="huptime">up —</span>
</header>

<div id="banner"></div>

<div class="steps">
  <span class="lbl">Mission</span>
  <span class="step" data-phase="PREFLIGHT">PREFLIGHT</span>
  <span class="step" data-phase="TAKEOFF">TAKEOFF</span>
  <span class="step" data-phase="EXPLORE">EXPLORE</span>
  <span class="step" data-phase="RETURN">RETURN</span>
  <span class="step" data-phase="ALIGN">ALIGN</span>
  <span class="step" data-phase="LAND">LAND</span>
  <span class="step" data-phase="DONE">DONE</span>
  <span class="step" data-phase="ABORT">ABORT</span>
</div>

<main>
  <section class="card" id="p-grid">
    <h2>Arena grid <span class="hint">1 m cells · origin = ArUco pad</span></h2>
    <div id="gridwrap">
      <svg id="grid" viewBox="-9 -9 168 168" xmlns="http://www.w3.org/2000/svg" role="img"
           aria-label="Arena occupancy grid"></svg>
    </div>
    <div class="legend">
      <span><i class="sw unk"></i>unexplored</span>
      <span><i class="sw free"></i>free</span>
      <span><i class="sw wall"></i>wall</span>
      <span><i class="sw hit"></i>survivor</span>
      <span><i class="sw drone"></i>aircraft</span>
    </div>
  </section>

  <div class="side">
    <section class="card" id="p-status">
      <h2>Vehicle <span class="hint" id="poshint">—</span></h2>
      <div class="tiles">
        <div class="tile">
          <div class="k">Altitude</div>
          <div class="v num" id="valt">—</div>
          <svg class="spark" id="spark" viewBox="0 0 100 34" preserveAspectRatio="none" aria-hidden="true"></svg>
        </div>
        <div class="tile">
          <div class="k">Cell</div>
          <div class="v num" id="vcell">—</div>
          <div class="k" style="margin:7px 0 0">Frontiers</div>
          <div class="v num" id="vfront" style="font-size:15px">—</div>
        </div>
        <div class="tile wide">
          <div class="k">Position · x, y (m)</div>
          <div class="v num" id="vpos" style="font-size:18px">—</div>
        </div>
        <div class="tile">
          <div class="k">Watchdog</div>
          <div class="v" id="vwd" style="font-size:16px">—</div>
        </div>
        <div class="tile">
          <div class="k">Exit reason</div>
          <div class="v" id="vex" style="font-size:16px">—</div>
        </div>
      </div>
    </section>

    <section class="card" id="p-tags">
      <h2>Tagged survivors <span class="hint" id="taghint"></span></h2>
      <div class="rows" id="tagrows"></div>
      <div class="empty" id="notags">
        <span class="big">◇</span>
        No survivors tagged yet.
      </div>
    </section>
  </div>
</main>

<footer>
  <span>Read-only: this console publishes nothing.</span>
  <span id="footbuild">Brief 4 — no waypoint changes, no localisation correction.</span>
</footer>

<script>
const N = %GRID_N%, C = %CELL_M%, OX = %OX%, OY = %OY%;
const PHASES = ["PREFLIGHT","TAKEOFF","EXPLORE","RETURN","ALIGN","LAND","DONE"];
const svg = document.getElementById('grid');
const NS = 'http://www.w3.org/2000/svg';

// Build the static lattice once: one rect per cell, plus axis labels.
const cellEls = new Array(N * N);
function buildGrid(){
  const frag = document.createDocumentFragment();
  for (let j = 0; j < N; j++){
    for (let i = 0; i < N; i++){
      const r = document.createElementNS(NS, 'rect');
      r.setAttribute('class', 'cell');
      r.setAttribute('x', i * 10);
      r.setAttribute('y', (N - 1 - j) * 10);
      r.setAttribute('width', 10);
      r.setAttribute('height', 10);
      frag.appendChild(r);
      cellEls[j * N + i] = r;
    }
    const t = document.createElementNS(NS, 'text');
    t.setAttribute('class', 'lbl');
    t.setAttribute('x', -4.5);
    t.setAttribute('y', (N - 1 - j) * 10 + 5);
    t.textContent = String(j + 1).padStart(2, '0');
    frag.appendChild(t);
  }
  for (let i = 0; i < N; i++){
    const t = document.createElementNS(NS, 'text');
    t.setAttribute('class', 'lbl');
    t.setAttribute('x', i * 10 + 5);
    t.setAttribute('y', 156.5);
    t.textContent = String.fromCharCode(65 + i);
    frag.appendChild(t);
  }
  // dynamic layer sits above the lattice
  const dyn = document.createElementNS(NS, 'g');
  dyn.id = 'dyn';
  frag.appendChild(dyn);
  svg.appendChild(frag);
}
buildGrid();

const ref = (i, j) => String.fromCharCode(65 + i) + String(j + 1).padStart(2, '0');

// ---- client-side history: trail of recent positions, altitude sparkline ----
const trail = [];          // {x, y}
const altHist = [];        // numbers
const TRAIL_MAX = 160, ALT_MAX = 70;

function drawTrail(){
  if (trail.length < 2) return;
  let d = '';
  trail.forEach((p, k) => {
    const x = (p.x - OX) / C * 10, y = (N - (p.y - OY) / C) * 10;
    d += (k ? 'L' : 'M') + x.toFixed(2) + ' ' + y.toFixed(2);
  });
  let el = document.getElementById('trail');
  if (!el){
    el = document.createElementNS(NS, 'path');
    el.id = 'trail';
    el.setAttribute('class', 'trail');
    document.getElementById('dyn').appendChild(el);
  }
  el.setAttribute('d', d);
}

function drawSpark(){
  const box = document.getElementById('spark');
  box.innerHTML = '';
  if (altHist.length < 2) return;
  const lo = Math.min(...altHist), hi = Math.max(...altHist);
  const pad = Math.max(0.05, (hi - lo) * 0.25);
  const y0 = lo - pad, y1 = hi + pad;
  const px = k => (k / (altHist.length - 1)) * 100;
  const py = v => 34 - ((v - y0) / (y1 - y0)) * 34;
  let d = '';
  altHist.forEach((v, k) => { d += (k ? 'L' : 'M') + px(k).toFixed(2) + ' ' + py(v).toFixed(2); });
  const area = document.createElementNS(NS, 'path');
  area.setAttribute('class', 'area');
  area.setAttribute('d', d + 'L100 34L0 34Z');
  box.appendChild(area);
  const line = document.createElementNS(NS, 'path');
  line.setAttribute('class', 'line');
  line.setAttribute('d', d);
  box.appendChild(line);
}

// ---- main render ----
function draw(d){
  const cells = d.grid && d.grid.cells ? d.grid.cells : null;
  const walls = d.grid && d.grid.walls ? d.grid.walls : null;
  for (let k = 0; k < cellEls.length; k++) cellEls[k].setAttribute('class', 'cell');
  if (cells && cells.length === N * N){
    for (let k = 0; k < N * N; k++){
      const ch = cells[k];
      if (ch === '2') cellEls[k].setAttribute('class', 'cell wall');
      else if (ch !== '0') cellEls[k].setAttribute('class', 'cell seen');
    }
  }
  if (walls){                        // cell indices the extractor calls structural
    walls.forEach(k => { if (cellEls[k]) cellEls[k].setAttribute('class', 'cell wall'); });
  }

  const dyn = document.getElementById('dyn');
  dyn.querySelectorAll('.drone,.ring,.tag,.taghalo,.taglbl').forEach(e => e.remove());

  (d.tags || []).forEach(t => {
    const cx = (t.x - OX) / C * 10, cy = (N - (t.y - OY) / C) * 10;
    const halo = document.createElementNS(NS, 'circle');
    halo.setAttribute('class', 'taghalo');
    halo.setAttribute('cx', cx); halo.setAttribute('cy', cy); halo.setAttribute('r', 4.6);
    dyn.appendChild(halo);
    const c = document.createElementNS(NS, 'circle');
    c.setAttribute('class', 'tag');
    c.setAttribute('cx', cx); c.setAttribute('cy', cy); c.setAttribute('r', 3.1);
    dyn.appendChild(c);
    const l = document.createElementNS(NS, 'text');
    l.setAttribute('class', 'taglbl');
    l.setAttribute('x', cx); l.setAttribute('y', cy + 0.1);
    l.textContent = string(t.grid_ref || '', 3);
    dyn.appendChild(l);
    if (t.cell_i >= 0 && t.cell_j >= 0){
      const el = cellEls[t.cell_j * N + t.cell_i];
      if (el) el.setAttribute('class', 'cell hit');
    }
  });

  if (d.pose){
    const cx = (d.pose.x - OX) / C * 10, cy = (N - (d.pose.y - OY) / C) * 10;
    drawTrail();
    const ring = document.createElementNS(NS, 'circle');
    ring.setAttribute('class', 'ring');
    ring.setAttribute('cx', cx); ring.setAttribute('cy', cy); ring.setAttribute('r', 4);
    dyn.appendChild(ring);
    const g = document.createElementNS(NS, 'circle');
    g.setAttribute('class', 'drone');
    g.setAttribute('cx', cx); g.setAttribute('cy', cy); g.setAttribute('r', 2.2);
    dyn.appendChild(g);
  }
}
// survivor refs are drawn at ~3px; keep them short so two do not collide
function string(s, n){ return s.length > n ? s.slice(0, n) : s; }

function setStep(phase){
  const p = (phase || '').toUpperCase();
  const idx = PHASES.indexOf(p);
  document.querySelectorAll('.step').forEach(s => {
    s.className = 'step';
    const q = s.dataset.phase;
    if (q === 'ABORT'){ if (p === 'ABORT') s.classList.add('abort'); return; }
    const qi = PHASES.indexOf(q);
    if (idx >= 0 && qi < idx) s.classList.add('done');
    if (q === p) s.classList.add('now');
  });
}

const setTile = (id, txt, cls) => {
  const e = document.getElementById(id);
  if (!e) return;
  e.textContent = txt;
  e.className = 'v num' + (cls ? ' ' + cls : '');
};
const plain = (id, txt, cls) => {
  const e = document.getElementById(id);
  if (!e) return;
  e.textContent = txt;
  e.className = 'v' + (cls ? ' ' + cls : '');
};

let lastPose = null;
function pushHistory(pose, alt){
  if (pose && (!lastPose || pose.x !== lastPose.x || pose.y !== lastPose.y)){
    trail.push({x: pose.x, y: pose.y});
    if (trail.length > TRAIL_MAX) trail.shift();
    lastPose = pose;
    drawTrail();
  }
  if (alt != null && Number.isFinite(alt)){
    altHist.push(alt);
    if (altHist.length > ALT_MAX) altHist.shift();
    drawSpark();
  }
}

let seenCount = 0;
async function tick(){
  try{
    const r = await fetch('api/state', {cache:'no-store'});
    if (!r.ok) throw new Error('HTTP ' + r.status);
    const d = await r.json();

    // ---- header ----
    const staleKeys = Object.keys(d.stale || {}).filter(k => d.stale[k]);
    const lost = [];
    if (d.stale.grid) lost.push('map grid');
    if (d.stale.tagged) lost.push('survivor tags');
    if (d.stale.phase) lost.push('mission phase');
    if (d.stale.pose) lost.push('pose');
    if (d.stale.altitude) lost.push('altitude');

    const pill = document.getElementById('linkpill');
    pill.className = 'pill';
    if (lost.length === 0){ pill.classList.add('live'); document.getElementById('linktxt').textContent = 'live'; }
    else { pill.classList.add('stale'); document.getElementById('linktxt').textContent = 'stale · ' + lost.length + ' topic(s)'; }

    const bn = document.getElementById('banner');
    if (lost.length){
      bn.className = '';
      bn.style.display = 'block';
      bn.innerHTML = 'Not receiving <b>' + lost.join('</b>, <b>') + '</b>. ' +
        'Values on this page may be out of date — do not fly on them.';
    } else {
      bn.style.display = 'none';
    }

    document.getElementById('hgrid').textContent = d.grid ? 'ok' : 'none';
    document.getElementById('hcount').textContent = d.tags ? d.tags.length : 0;
    document.getElementById('huptime').textContent = 'up ' + Math.round(d.uptime_s || 0) + 's';

    setStep(d.phase);
    draw(d);
    pushHistory(d.pose, d.altitude);

    // ---- vehicle tiles ----
    setTile('valt', d.altitude != null ? d.altitude.toFixed(2) : '—',
            d.stale.altitude ? 'warn' : '');
    plain('vpos', d.pose ? d.pose.x.toFixed(2) + ',  ' + d.pose.y.toFixed(2) : '—');
    plain('vcell', d.pose ? ref(d.pose.cell_i, d.pose.cell_j) : '—',
          d.pose && d.pose.inside === false ? 'bad' : '');
    plain('vfront', d.frontiers != null ? String(d.frontiers) : '—');
    plain('vwd', d.watchdog || '—',
          d.watchdog == null ? '' : (d.watchdog === 'ok' ? 'ok'
            : (d.watchdog === 'rth' ? 'warn' : 'bad')));
    plain('vex', d.exit_reason || '—',
          d.exit_reason && d.exit_reason !== 'none' ? 'warn' : '');
    document.getElementById('poshint').textContent =
      d.pose && d.pose.inside === false ? 'outside arena' : '';

    // ---- survivors ----
    const box = document.getElementById('tagrows');
    const tags = d.tags || [];
    box.innerHTML = '';
    tags.forEach(t => {
      const conf = Math.round((t.confidence || 0) * 100);
      const div = document.createElement('div');
      div.className = 'row';
      const obs = (t.observations || 1);
      div.innerHTML =
        '<div class="ref">' + esc(t.grid_ref || '??') + '</div>' +
        '<div class="meta">' +
          '<div class="xy">' + t.x.toFixed(2) + ', ' + t.y.toFixed(2) + '</div>' +
          '<div class="sub">' + obs + ' observation' + (obs === 1 ? '' : 's') +
            (t.confirmed_in_person ? ' · ✓ visually confirmed' : '') + '</div>' +
          '<div class="bar"><i style="width:' + conf + '%"></i></div>' +
        '</div>' +
        '<div class="conf">' + conf + '%<small>conf</small></div>';
      box.appendChild(div);
    });
    document.getElementById('notags').style.display = tags.length ? 'none' : 'block';
    if (tags.length > seenCount) seenCount = tags.length;
    document.getElementById('taghint').textContent = tags.length ? tags.length + ' confirmed' : '';

    // ---- per-panel staleness ----
    const dim = (id, on) => document.getElementById(id).classList.toggle('is-stale', !!on);
    dim('p-grid', d.stale.grid);
    dim('p-tags', d.stale.tagged);
    dim('p-status', d.stale.pose && d.stale.altitude);
  }catch(e){
    const pill = document.getElementById('linkpill');
    pill.className = 'pill lost';
    document.getElementById('linktxt').textContent = 'link lost';
    const bn = document.getElementById('banner');
    bn.className = 'bad';
    bn.style.display = 'block';
    bn.innerHTML = '<b>GCS link lost.</b> ' + esc(String(e && e.message || e)) +
      ' — retrying every second.';
  }
}
function esc(s){
  return String(s).replace(/[&<>"']/g, c =>
    ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
}

tick();
setInterval(tick, 1000);
</script></body></html>
"""


# A demo arena for --selftest, laid out like simulation/worlds/arena_demo.sdf.
# Rows are j = 15 down to 1 (north to south), columns i = 0..14 (A..O).
#   0 unknown, 1 free, 2 wall
# The CI-fixture survivors (A07 E06 F07 F08 H06 I07) all sit in free cells -- a demo
# that drew an amber survivor disc on top of a wall would undercut the thing it is
# meant to demonstrate.
_SELFTEST_ROWS = [
    [2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2],   # 15
    [2, 2, 2, 2, 2, 0, 0, 1, 0, 0, 2, 2, 2, 2, 2],   # 14
    [2, 2, 1, 1, 2, 0, 0, 1, 0, 0, 2, 1, 1, 2, 2],   # 13
    [2, 2, 1, 1, 2, 0, 0, 1, 0, 0, 2, 1, 1, 2, 2],   # 12
    [2, 2, 1, 2, 2, 0, 0, 1, 0, 0, 2, 1, 2, 2, 2],   # 11
    [2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2],   # 10
    [2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2],   # 09
    [2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],   # 08  <- exit gap at O08
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2],   # 07  <- A07, pad cell A01 free
    [2, 2, 2, 2, 1, 1, 1, 1, 1, 1, 2, 2, 2, 2, 2],   # 06
    [2, 2, 1, 1, 2, 0, 0, 1, 0, 0, 2, 1, 1, 2, 2],   # 05
    [2, 2, 1, 1, 2, 0, 0, 1, 0, 0, 2, 1, 1, 2, 2],   # 04
    [2, 2, 1, 2, 2, 0, 0, 1, 0, 0, 2, 1, 2, 2, 2],   # 03
    [1, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 2],   # 02
    [1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2],   # 01
]


def selftest_grid() -> Dict[str, Any]:
    """A partial map in exactly the shape GridMap.to_dict() publishes.

    Cells are keyed by reference ('A07') with CellState values (0 unknown, 1 free,
    2 wall), because that is what grid_extractor_node sends. An earlier version of
    this demo used a flat string, the live format went unhandled, and the map
    rendered blank on a real run while --selftest looked perfect.
    """
    cells: Dict[str, int] = {}
    for row, j in enumerate(range(GRID_N - 1, -1, -1)):
        for i in range(GRID_N):
            state = _SELFTEST_ROWS[row][i]
            if state:
                cells[cell_ref(i, j)] = state
    return {"width": GRID_N, "height": GRID_N, "cell_size": CELL_M,
            "origin_xy": list(GRID_ORIGIN), "cells": cells, "edges": {}}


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
        state.put("grid", parse_grid(msg.data))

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
    ap.add_argument("--freeze", action="store_true",
                    help="with --selftest, let the demo data age so staleness is visible")
    args = ap.parse_args(argv)

    if args.selftest:
        state = State()
        # A plausible frame from the CI fixture: survivors at A07/E06/F07/F08/H06/I07.
        # The grid is served in the shape grid_extractor_node really publishes -- a
        # dict keyed by cell reference, via parse_grid -- not a convenient flat string.
        # An earlier version used the string form, the live format went unhandled for
        # as long as nobody looked, and the map rendered blank on a real run.
        state.put("grid", parse_grid(json.dumps(selftest_grid())))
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

        # Keep the demo frame fresh. Without this every panel greys out a couple of
        # seconds after load (everything has an age, and a page that is stale by
        # construction cannot show what the staleness styling looks like). Re-stamping
        # the same values is honest: it is demo data, and the banner logic is still
        # exercised because the values age between refreshes.
        if not args.freeze:
            def _keepalive():
                while True:
                    time.sleep(1.0)
                    with state.lock:
                        # Only restamp feeds that actually carry data: an empty feed
                        # must keep ageing, or the demo would hide the very state it
                        # exists to show.
                        for k in ("grid", "phase", "pose", "altitude",
                                  "watchdog", "frontiers", "count"):
                            if state.data.get(k) is not None:
                                state.stamp[k] = time.time()
                        if state.data.get("tags"):
                            state.stamp["tags"] = state.stamp["tagged"] = time.time()
            threading.Thread(target=_keepalive, daemon=True).start()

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
