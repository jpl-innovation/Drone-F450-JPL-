#!/usr/bin/env python3
"""drone_dashboard.py v2 - read-only glass-cockpit dashboard for the F450 (JPL Innovation).

Data sources (in order of preference):
  1. drone_telemetry v2 sends JSON datagrams to 127.0.0.1:14650 (attitude ~50 Hz,
     battery/motors/RC/IMU/altitude/status ~8-10 Hz).
  2. If no datagram arrives for 2 s, it falls back to the old journal line (5 Hz, fewer fields),
     so the page still works with the v1 reader.
Pi health (CPU temperature, under-voltage, load, network) is read locally every 2 s.

Safety: it never opens the flight controller's serial port and never sends anything to the FC.
It answers GET requests, plus two guarded POSTs that only start/stop the video recording. The video comes straight from MediaMTX (port 8889) to the browser.

Usage on the Pi:   python3 drone_dashboard.py            -> http://<pi>:8080
Options:           --port 8080 --host 0.0.0.0 --udp-port 14650 --cells 3
                   --lte-iface usb0 --data-file /var/lib/drone-dashboard/data.json (4G data counter)
                   --journal-cmd "journalctl -fu drone-telemetry -n 1 -o cat --no-pager"
"""
import argparse
import json
import os
import re
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

INDEX_HTML = r'''<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<title>F450 Ground Station</title>
<style>
:root{
  --bg:#0a0e13; --panel:#11171e; --panel2:#0d1218; --edge:#1f2a35; --edge2:#2a3744;
  --text:#e7eef5; --mute:#8696a6; --dim:#5b6977;
  --hud:#7dffb2; --hud-dim:rgba(125,255,178,.55);
  --accent:#4cc3ff; --ok:#3fd07a; --warn:#f2b230; --bad:#ff5a4f;
  --sky:#2a6db4; --sky2:#173f6e; --ground:#7a5430; --ground2:#4a311a;
  --m1:#4cc3ff; --m2:#f2b230; --m3:#c58cff; --m4:#ff7a6b;
  --mono:ui-monospace,"JetBrains Mono","SFMono-Regular",Menlo,Consolas,"Liberation Mono",monospace;
  --sans:system-ui,-apple-system,"Segoe UI",Roboto,"Helvetica Neue",Arial,sans-serif;
  color-scheme:dark;
}
*{box-sizing:border-box}
html,body{margin:0;background:var(--bg);color:var(--text);font-family:var(--sans)}
body{padding-block:12px 20px;padding-inline:max(14px,env(safe-area-inset-left)) max(14px,env(safe-area-inset-right))}
.wrap{max-width:1500px;margin:0 auto;display:grid;gap:12px}
/* ---------- header ---------- */
header{display:flex;flex-wrap:wrap;gap:10px 16px;align-items:center;justify-content:space-between;
  background:var(--panel);border:1px solid var(--edge);border-radius:12px;padding:10px 14px}
.brand{display:flex;align-items:center;gap:10px;min-width:0}
.brand .logo{height:34px;width:auto;flex:none}
.brand b{font:700 16px var(--mono);letter-spacing:.12em}
.brand span{font:12px var(--mono);color:var(--mute);letter-spacing:.06em}
.hstat{display:flex;flex-wrap:wrap;gap:8px;align-items:center}
.pill{font:700 12px var(--mono);letter-spacing:.08em;padding:6px 11px;border-radius:999px;border:1px solid var(--edge2);
  background:var(--panel2);color:var(--mute);white-space:nowrap}
.pill.ok{color:var(--ok);border-color:#1f5a35}.pill.warn{color:var(--warn);border-color:#6a4d0e}
.pill.bad{color:var(--bad);border-color:#6e2622}.pill.armed{background:var(--bad);color:#fff;border-color:var(--bad)}
.timer{font:700 20px var(--mono);font-variant-numeric:tabular-nums;letter-spacing:.04em}
.timer small{font:600 10px var(--mono);color:var(--mute);letter-spacing:.1em;margin-right:6px}
.modes{display:flex;flex-wrap:wrap;gap:6px}
.chip{font:600 11px var(--mono);letter-spacing:.06em;padding:4px 8px;border-radius:6px;background:#16303f;color:#9fe0ff;border:1px solid #23506a}
.chip.arm{background:#3a1512;color:#ffb3ad;border-color:#6e2622}
.ctrls{display:flex;flex-wrap:wrap;gap:8px;align-items:center}
.ctrls select,.ctrls button{font:600 12px var(--mono);background:var(--panel2);color:var(--text);border:1px solid var(--edge2);
  border-radius:8px;padding:6px 9px;cursor:pointer}
.ctrls button[aria-pressed=true]{border-color:var(--accent);color:var(--accent)}
.ctrls label{font:12px var(--mono);color:var(--mute);display:flex;gap:6px;align-items:center;cursor:pointer;user-select:none}
input[type=checkbox]{accent-color:var(--accent)}
/* ---------- grid ---------- */
.grid{display:grid;gap:12px;grid-template-columns:repeat(12,minmax(0,1fr));grid-auto-flow:row dense}
.pfd{grid-column:1/9;grid-row:1/3}
.c-bat{grid-column:9/13}.c-mot{grid-column:9/13}
.c-sticks{grid-column:1/5}.c-sens{grid-column:5/9}.c-pi{grid-column:9/13}
.c-link{grid-column:9/13}.c-graph{grid-column:1/9;grid-row:span 2}.c-ev{grid-column:9/13}
@media (max-width:1150px){
  .pfd{grid-column:1/-1;grid-row:auto}
  .c-bat,.c-mot,.c-sticks,.c-sens,.c-pi,.c-link{grid-column:span 6}
  .c-graph{grid-column:1/-1;grid-row:auto}.c-ev{grid-column:1/-1}
}
@media (max-width:720px){
  .c-bat,.c-mot,.c-sticks,.c-sens,.c-pi,.c-link,.c-ev,.c-graph{grid-column:1/-1}
}
.card{background:var(--panel);border:1px solid var(--edge);border-radius:12px;padding:12px 14px;min-width:0;position:relative}
.card h2{margin:0 0 10px;font:700 11px var(--mono);letter-spacing:.14em;text-transform:uppercase;color:var(--mute);
  display:flex;justify-content:space-between;gap:8px}
.card h2 em{font-style:normal;font-weight:600;letter-spacing:.06em;color:var(--dim)}
.card.stale{opacity:.5}
.card.stale h2 em{color:var(--warn)}
/* ---------- PFD ---------- */
.pfd{padding:0;overflow:hidden;background:#000;border-color:var(--edge2);display:flex;flex-direction:column}
@media (min-width:1151px){.pfd .screen{flex:1 1 auto;aspect-ratio:auto;min-height:440px}}
.screen{position:relative;width:100%;aspect-ratio:16/9;background:#05080b;overflow:hidden}
@media (max-width:720px){.screen{aspect-ratio:4/3}}
.screen>*{position:absolute;inset:0;width:100%;height:100%}
#vid{object-fit:cover;background:#000}
.recbtn{font:700 11px var(--mono);letter-spacing:.08em;padding:3px 10px;border-radius:6px;border:1px solid var(--edge2);background:var(--panel2);color:var(--text);cursor:pointer}
.recbtn.on{background:#4a1a1a;border-color:var(--bad);color:#ffb4b4}.recbtn:disabled{opacity:.5;cursor:default}
.recbtn.on::before{content:"";display:inline-block;width:8px;height:8px;border-radius:50%;background:var(--bad);margin-right:6px;animation:recblink 1s infinite}
@keyframes recblink{50%{opacity:.25}}
#vframe{border:0;background:#000}
#vframe[hidden]{display:none}
#synth,#hud{display:block}
#hud{pointer-events:none}
#hud text{font-family:var(--mono);paint-order:stroke;stroke:#000;stroke-width:3px;stroke-linejoin:round}
.hudline{stroke:var(--hud);fill:none;stroke-width:2}
#hud>g{filter:drop-shadow(0 0 1.2px #000) drop-shadow(0 0 1px #000)}
.pfdbar{display:flex;flex-wrap:wrap;gap:6px 14px;justify-content:space-between;align-items:center;padding:8px 12px;
  background:var(--panel);border-top:1px solid var(--edge);font:12px var(--mono);color:var(--mute)}
.pfdbar b{color:var(--text);font-weight:600}
.pfdbar a{color:var(--accent)}
/* ---------- numbers ---------- */
.big{font:700 40px/1 var(--mono);font-variant-numeric:tabular-nums;letter-spacing:-.01em}
.big small{font-size:16px;color:var(--mute);margin-left:4px;font-weight:600}
.kv{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}
.kv div{background:var(--panel2);border:1px solid var(--edge);border-radius:8px;padding:7px 9px;min-width:0}
.kv>div>span{display:block;font:600 10px var(--mono);letter-spacing:.1em;color:var(--mute);text-transform:uppercase}
.kv b{display:block;font:700 18px var(--mono);font-variant-numeric:tabular-nums;margin-top:2px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.kv b small{font-size:11px;color:var(--mute);font-weight:600;margin-left:3px}
.row{display:flex;justify-content:space-between;align-items:baseline;gap:10px;flex-wrap:wrap}
.meter{height:12px;border-radius:6px;background:var(--panel2);border:1px solid var(--edge);overflow:hidden;position:relative}
.meter i{position:absolute;left:0;top:0;bottom:0;width:0;background:var(--ok);transition:width .2s,background .2s}
.scale{display:flex;justify-content:space-between;font:10px var(--mono);color:var(--dim);margin-top:3px}
.scale.abs{display:block;position:relative;height:13px}
.scale.abs span{position:absolute;top:0;transform:translateX(-50%);white-space:nowrap}
.scale.abs span:first-child{transform:none}.scale.abs span:last-child{transform:translateX(-100%)}
.meter b.mark{position:absolute;top:0;bottom:0;width:1px;background:var(--edge2)}
.hint{font:11px var(--mono);color:var(--mute);margin-top:6px;max-width:22ch;margin-left:auto}
.tag{font:700 10px var(--mono);letter-spacing:.08em;padding:3px 6px;border-radius:5px;border:1px solid var(--edge2);color:var(--mute)}
.tag.ok{color:var(--ok);border-color:#1f5a35}.tag.warn{color:var(--warn);border-color:#6a4d0e}.tag.bad{color:var(--bad);border-color:#6e2622}
/* motors */
.motwrap{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:10px;align-items:center}
@media (max-width:420px){.motwrap{grid-template-columns:1fr}}
.mrow{display:grid;grid-template-columns:28px minmax(0,1fr) 62px;gap:8px;align-items:center;font:12px var(--mono);margin:5px 0}
.mrow .meter{height:14px}
.mrow b{text-align:right;font-variant-numeric:tabular-nums}
/* sensors */
.axis{display:grid;grid-template-columns:22px minmax(0,1fr) 66px;gap:8px;align-items:center;font:12px var(--mono);margin:4px 0}
.cbar{height:10px;background:var(--panel2);border:1px solid var(--edge);border-radius:5px;position:relative;overflow:hidden}
.cbar::after{content:"";position:absolute;left:50%;top:0;bottom:0;width:1px;background:var(--edge2)}
.cbar i{position:absolute;top:0;bottom:0;background:var(--accent)}
.axis b{text-align:right;font-variant-numeric:tabular-nums}
.sub{font:700 10px var(--mono);letter-spacing:.12em;color:var(--dim);margin:10px 0 4px;text-transform:uppercase}
/* sticks */
.sticks{display:grid;grid-template-columns:1fr 1fr;gap:12px}
.gimbal{aspect-ratio:1;max-width:150px;width:100%;margin:0 auto;position:relative;background:var(--panel2);border:1px solid var(--edge2);border-radius:10px}
.gimbal::before,.gimbal::after{content:"";position:absolute;background:var(--edge2)}
.gimbal::before{left:50%;top:8%;bottom:8%;width:1px}.gimbal::after{top:50%;left:8%;right:8%;height:1px}
.gimbal i{position:absolute;width:18px;height:18px;margin:-9px 0 0 -9px;border-radius:50%;background:var(--accent);
  box-shadow:0 0 0 3px rgba(76,195,255,.25);left:50%;top:50%}
.gcap{text-align:center;font:11px var(--mono);color:var(--mute);margin-top:6px;font-variant-numeric:tabular-nums}
.aux{display:grid;grid-template-columns:40px minmax(0,1fr) 92px;gap:8px;align-items:center;font:12px var(--mono);margin:5px 0}
.aux .track{height:12px;background:var(--panel2);border:1px solid var(--edge);border-radius:6px;position:relative}
.aux .track i{position:absolute;top:-3px;width:6px;height:16px;margin-left:-3px;border-radius:2px;background:var(--accent)}
.aux b{text-align:right;font-variant-numeric:tabular-nums}
/* pi */
.nets{display:flex;flex-wrap:wrap;gap:6px;margin-top:8px}
/* graphs */
.graphs{display:grid;gap:10px}
.gbox{background:var(--panel2);border:1px solid var(--edge);border-radius:8px;padding:6px 8px}
.ghead{display:flex;justify-content:space-between;gap:8px;font:11px var(--mono);color:var(--mute);flex-wrap:wrap}
.ghead i{font-style:normal}
canvas{display:block;width:100%;height:110px}
.key{display:inline-flex;align-items:center;gap:4px;margin-left:8px}
.key::before{content:"";width:10px;height:3px;border-radius:2px;background:currentColor}
/* events */
.evlist{list-style:none;margin:0;padding:0;max-height:330px;overflow:auto;font:12px var(--mono)}
.evlist li{display:grid;grid-template-columns:64px 10px minmax(0,1fr);gap:8px;align-items:baseline;padding:5px 2px;border-bottom:1px solid var(--edge)}
.evlist time{color:var(--dim)}
.evlist .dot{width:8px;height:8px;border-radius:50%;background:var(--accent);align-self:center}
.evlist .warn .dot{background:var(--warn)}.evlist .bad .dot{background:var(--bad)}.evlist .bad span{color:#ffc2bd}
.empty{color:var(--dim);font:12px var(--mono);padding:8px 2px}
footer{font:11px var(--mono);color:var(--dim);display:flex;flex-wrap:wrap;gap:6px 16px;justify-content:space-between}
</style>
</head>
<body>
<div class="wrap">
<header>
  <div class="brand"><img class="logo" src="data:image/webp;base64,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" alt="JPL Innovation" width="480" height="173"><b>F450</b><span>ground station</span></div>
  <div class="hstat">
    <span class="pill" id="pLink">CONNECTING</span>
    <span class="pill" id="pRx" title="Radio link: MC6C transmitter to receiver">RX —</span>
    <span class="pill" id="pArm">—</span>
    <span class="timer"><small>ARMED</small><span id="tArm">0:00</span></span>
    <div class="modes" id="modes"></div>
  </div>
  <div class="ctrls">
    <label title="How often the browser receives data. Use 10 Hz or less on 4G.">Data
      <select id="rate">
        <option value="50">50 Hz · Wi-Fi</option>
        <option value="25" selected>25 Hz</option>
        <option value="10">10 Hz · 4G</option>
        <option value="4">4 Hz · weak 4G</option>
      </select></label>
    <button type="button" id="bVideo" aria-pressed="true">VIDEO</button>
    <label><input type="checkbox" id="cSynth"> synthetic sky</label>
    <label><input type="checkbox" id="cInv"> invert pitch</label>
  </div>
</header>

<div class="grid">
  <section class="card pfd">
    <div class="screen" id="screen">
      <svg id="synth" aria-hidden="true"></svg>
      <video id="vid" muted playsinline autoplay></video>
      <iframe id="vframe" hidden title="Public live video" allow="autoplay" referrerpolicy="no-referrer"></iframe>
      <svg id="hud" role="img" aria-label="Head-up display: attitude, heading, altitude, throttle and battery"></svg>
    </div>
    <div class="pfdbar">
      <span>VIDEO <b id="vState">off</b> <span id="vStats"></span></span>
      <span>SOURCE <b id="srcName">—</b></span>
      <span>ATT <b id="rAtt">—</b> Hz · DATA <b id="rAll">—</b></span>
      <span><button type="button" class="recbtn" id="bRec">&#9679; REC</button> <span id="recNote" style="color:var(--mute)"></span></span>
      <span><a id="vLink" href="#" target="_blank" rel="noopener">open camera page ↗</a></span>
    </div>
  </section>

  <section class="card c-bat" id="cardBat">
    <h2>Battery <em id="batSrc">—</em></h2>
    <div class="row">
      <div class="big"><span id="bV">—</span><small>V</small></div>
      <div style="text-align:right">
        <div style="font:700 18px var(--mono)"><span id="bCell">—</span><small style="font-size:11px;color:var(--mute)"> V/cell</small></div>
        <span class="tag" id="bState">—</span>
      </div>
    </div>
    <div style="margin:10px 0 2px" class="meter"><i id="bBar"></i></div>
    <div class="scale"><span>3.30</span><span>3.50 warn</span><span>3.70</span><span>4.20 V/cell</span></div>
    <div class="kv" style="margin-top:10px">
      <div><span>Current</span><b><span id="bA">—</span><small>A</small></b></div>
      <div><span>Power</span><b><span id="bW">—</span><small>W</small></b></div>
      <div><span>Used</span><b><span id="bMah">—</span><small>mAh</small></b></div>
      <div><span>Energy</span><b><span id="bWh">—</span><small>Wh</small></b></div>
      <div><span>FC estimate</span><b><span id="bPct">—</span><small>%</small></b></div>
      <div><span>Time left (est.)</span><b><span id="bTime">—</span></b></div>
    </div>
  </section>

  <section class="card c-mot" id="cardMot">
    <h2>Motors <em id="motAge">—</em></h2>
    <div class="motwrap">
      <svg viewBox="0 0 240 230" id="quad" role="img" aria-label="Motor outputs on the quad layout, nose up"></svg>
      <div>
        <div id="mRows"></div>
        <div class="kv" style="margin-top:8px">
          <div><span>Average</span><b><span id="mAvg">—</span><small>%</small></b></div>
          <div><span>Spread</span><b><span id="mSpread">—</span><small>%</small></b></div>
        </div>
      </div>
    </div>
  </section>

  <section class="card c-sticks" id="cardRc">
    <h2>Sticks &amp; switches <em id="rcAge">—</em></h2>
    <div class="sticks">
      <div><div class="gimbal" id="gL"><i></i></div><div class="gcap">YAW <span id="cY">—</span> · THR <span id="cT">—</span></div></div>
      <div><div class="gimbal" id="gR"><i></i></div><div class="gcap">ROLL <span id="cR">—</span> · PITCH <span id="cP">—</span></div></div>
    </div>
    <div id="auxRows" style="margin-top:10px"></div>
  </section>

  <section class="card c-sens" id="cardSens">
    <h2>Sensors <em id="sensAge">—</em></h2>
    <div class="sub">Gyro · °/s</div>
    <div id="gyroRows"></div>
    <div class="sub">Accelerometer · g</div>
    <div id="accRows"></div>
    <div class="kv" style="margin-top:10px">
      <div><span>Baro altitude</span><b><span id="sAlt">—</span><small>m</small></b></div>
      <div><span>Climb rate</span><b><span id="sVs">—</span><small>m/s</small></b></div>
      <div><span>FC loop</span><b><span id="sLoop">—</span><small>µs</small></b></div>
      <div><span>FC CPU load</span><b><span id="sLoad">—</span><small>%</small></b></div>
    </div>
    <div class="sub">Data rates · Hz</div>
    <div style="font:12px var(--mono);color:var(--mute);line-height:1.7" id="rates">—</div>
  </section>

  <section class="card c-pi" id="cardPi">
    <h2>Raspberry Pi <em id="piUp">—</em></h2>
    <div class="row">
      <div class="big"><span id="pTemp">—</span><small>°C</small></div>
      <span class="tag" id="pPower">power —</span>
    </div>
    <div style="margin:10px 0 2px" class="meter"><i id="pTempBar"></i></div>
    <div class="scale"><span>40</span><span>60</span><span>80 °C throttles</span></div>
    <div class="kv" style="margin-top:10px">
      <div><span>CPU</span><b><span id="pCpu">—</span><small>%</small></b></div>
      <div><span>RAM</span><b><span id="pRam">—</span><small>%</small></b></div>
    </div>
    <div class="nets" id="pNet"></div>
    <div class="sub">4G data <em id="dIf" style="font-style:normal;color:var(--mute)">usb0</em></div>
    <div class="kv">
      <div><span>Sending now</span><b><span id="dTx">—</span><small>Mb/s</small></b></div>
      <div><span>Receiving now</span><b><span id="dRx">—</span><small>Mb/s</small></b></div>
      <div><span>Today</span><b id="dToday">—</b></div>
      <div><span>Since Pi boot</span><b id="dSess">—</b></div>
      <div><span>Total</span><b id="dTotal">—</b></div>
      <div><span>At this rate</span><b id="dHour">—</b></div>
    </div>
    <div class="gbox" style="margin-top:8px"><div class="ghead"><span>Last 2 min · Mb/s</span><span><i style="color:var(--accent)">&#9632; sending</i> <i style="color:var(--mute)">&#9632; receiving</i></span></div><canvas id="dGraph" style="height:70px"></canvas></div>
    <div style="font:11px var(--mono);color:var(--mute);margin-top:6px;line-height:1.5" id="dNote">—</div>
  </section>

  <section class="card c-link" id="cardLink">
    <h2>Radio link <em id="lkSub">—</em></h2>
    <div class="row">
      <div class="big"><span id="lkLq">—</span><small>%</small></div>
      <div style="text-align:right">
        <span class="tag" id="lkState">—</span>
        <div class="hint" id="lkHint">waiting for telemetry</div>
      </div>
    </div>
    <div style="margin:10px 0 2px" class="meter"><i id="lkBar"></i><b class="mark" style="left:70%"></b><b class="mark" style="left:90%"></b></div>
    <div class="scale abs"><span style="left:0">0 lost</span><span style="left:70%">70 turn back</span><span style="left:100%">100 %</span></div>
    <div class="kv" style="margin-top:10px">
      <div><span>Lowest this flight</span><b><span id="lkMin">—</span><small>%</small></b></div>
      <div><span>Signal losses</span><b><span id="lkLoss">—</span></b></div>
      <div><span>Last loss</span><b><span id="lkLast">—</span></b></div>
      <div title="Needs a GPS module on the FC"><span>Distance</span><b><span id="lkDist">no GPS</span></b></div>
    </div>
    <div class="sub">Ground link · Pi to this screen</div>
    <div class="kv">
      <div><span>Updates</span><b><span id="glRate">—</span><small>/s</small></b></div>
      <div><span>Round trip</span><b><span id="glRtt">—</span><small>ms</small></b></div>
      <div><span>Pi ↔ FC</span><b><span id="glFc">—</span><small>req/s</small></b></div>
      <div><span>Data age</span><b><span id="glAge">—</span><small>s</small></b></div>
    </div>
  </section>

  <section class="card c-graph">
    <h2>Last 2 minutes</h2>
    <div class="graphs">
      <div class="gbox"><div class="ghead"><span>Battery <span class="key" style="color:var(--accent)">V</span><span class="key" style="color:var(--warn)">A</span></span><i id="gBatTxt"></i></div><canvas id="gBat"></canvas></div>
      <div class="gbox"><div class="ghead"><span>Motors
        <span class="key" style="color:var(--m1)">M1</span><span class="key" style="color:var(--m2)">M2</span><span class="key" style="color:var(--m3)">M3</span><span class="key" style="color:var(--m4)">M4</span></span><i id="gMotTxt"></i></div><canvas id="gMot"></canvas></div>
      <div class="gbox"><div class="ghead"><span>Radio link <span class="key" style="color:var(--ok)">% frames</span></span><i id="gLqTxt"></i></div><canvas id="gLq"></canvas></div>
      <div class="gbox"><div class="ghead"><span>Altitude <span class="key" style="color:var(--hud)">m</span></span><i id="gAltTxt"></i></div><canvas id="gAlt"></canvas></div>
    </div>
  </section>

  <section class="card c-ev">
    <h2>Event log <em id="evCount"></em></h2>
    <ul class="evlist" id="evList"><li class="empty">No events yet.</li></ul>
  </section>
</div>

<footer>
  <span>Read-only: this page never sends commands to the flight controller. Fly with the MC6C, by line of sight.</span>
  <span id="fVer">dashboard —</span>
</footer>
</div>

<script>
(function(){
'use strict';
var $ = function(id){ return document.getElementById(id); };
var NS = 'http://www.w3.org/2000/svg';
function store(k, v){ try { if (v === undefined) return localStorage.getItem(k); localStorage.setItem(k, v); } catch(e){ return null; } }
var recBusy = false, recMsg = '';
function renderRec(){
  var R = D.rec, b = $('bRec'), note = $('recNote');
  if (!R) return;
  var on = R.on, mm = function(s){ return Math.floor(s / 60) + ':' + ('0' + (s % 60)).slice(-2); };
  b.classList.toggle('on', on);
  b.textContent = on ? 'STOP ' + mm(R.secs) + ' · ' + fmtBytes(R.size) : '\u25CF REC';
  b.disabled = recBusy || (!R.ok && !on);
  var t = '';
  if (recMsg) t = recMsg;
  else if (!R.ok && !on) t = 'ffmpeg missing on the Pi';
  else if (R.err && !on) t = R.err;
  else if (on) t = 'saving to the Pi, sent to your laptop after STOP';
  else if (R.pending && R.pending.length) t = R.pending.length + ' file' + (R.pending.length > 1 ? 's' : '') + ' waiting for your laptop (' + fmtBytes(R.pending.reduce(function(a, f){ return a + f.size; }, 0)) + ')';
  else if (R.last) t = 'last: ' + R.last.name + ' (' + fmtBytes(R.last.size) + ') sent';
  note.textContent = t;
}
$('bRec').addEventListener('click', function(){
  var on = D.rec && D.rec.on; recBusy = true; recMsg = ''; renderRec();
  fetch('api/rec/' + (on ? 'stop' : 'start'), { method:'POST', headers:{ 'Content-Type':'application/json', 'X-Drone-Rec':'1' }, body:'{}' })
    .then(function(r){ return r.json(); })
    .then(function(j){ if (j.rec) D.rec = j.rec; recMsg = j.ok ? '' : j.msg; })
    .catch(function(){ recMsg = 'could not reach the dashboard'; })
    .then(function(){ recBusy = false; renderRec(); });
});
function drawLte(hist){
  var cv = $('dGraph'); if (!cv) return;
  var w = cv.clientWidth, hh = cv.clientHeight, dpr = window.devicePixelRatio || 1;
  if (!w) return;
  if (cv.width !== Math.round(w * dpr)){ cv.width = Math.round(w * dpr); cv.height = Math.round(hh * dpr); }
  var g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, hh);
  var mx = 0.5; hist.forEach(function(p){ mx = Math.max(mx, p[0] * 8 / 1e6, p[1] * 8 / 1e6); });
  mx = Math.ceil(mx * 1.15 * 2) / 2;
  g.strokeStyle = '#1f2a35'; g.lineWidth = 1; g.beginPath(); g.moveTo(0, hh - 0.5); g.lineTo(w, hh - 0.5); g.moveTo(0, hh / 2); g.lineTo(w, hh / 2); g.stroke();
  g.fillStyle = '#6b7c8c'; g.font = '10px monospace'; g.fillText(mx.toFixed(1), 2, 10);
  [[0, '#4dd0e1', 2], [1, '#7d8b99', 1.5]].forEach(function(sr){
    g.strokeStyle = sr[1]; g.lineWidth = sr[2]; g.beginPath();
    hist.forEach(function(p, i){
      var x = w - (hist.length - 1 - i) * (w / 119), y = hh - 2 - (p[sr[0]] * 8 / 1e6) / mx * (hh - 14);
      if (i === 0) g.moveTo(x, y); else g.lineTo(x, y);
    });
    g.stroke();
  });
}
function fmtBytes(n){
  if (n == null || !isFinite(n)) return '—';
  if (n < 1e6) return Math.round(n / 1e3) + ' KB';
  if (n < 1e9) return (n / 1e6).toFixed(n < 1e8 ? 1 : 0) + ' MB';
  return (n / 1e9).toFixed(2) + ' GB';
}
function fmt(x, n){ return (x == null || !isFinite(x)) ? '—' : Number(x).toFixed(n); }
function clamp(x, a, b){ return Math.max(a, Math.min(b, x)); }
function css(name){ return getComputedStyle(document.documentElement).getPropertyValue(name).trim(); }

/* ================= state ================= */
var D = { msg:null, tele:null, meta:null, pi:null, lte:null, rec:null, lastRx:0, age:null, src:null, flight:null, rc:null };
var GL = { n:0, rate:null, rtt:null, t0:Date.now() };
var disp = { roll:0, pitch:0, yaw:0, alt:0, has:false };
var prefs = {
  rate: store('gs.rate') || '25',
  video: store('gs.video') !== '0',
  synth: store('gs.synth') === '1',
  inv: store('gs.inv') === '1'
};
$('rate').value = prefs.rate;
$('cSynth').checked = prefs.synth;
$('cInv').checked = prefs.inv;

/* ================= telemetry stream ================= */
var es = null;
function connect(){
  if (es) es.close();
  es = new EventSource('events?hz=' + encodeURIComponent(prefs.rate));
  es.onmessage = function(ev){
    var m; try { m = JSON.parse(ev.data); } catch(e){ return; }
    D.lastRx = Date.now(); D.msg = m; D.age = m.age; D.src = m.src; D.flight = m.flight; D.rc = m.rc || null; GL.n++;
    if (m.tele) D.tele = m.tele;
    if (m.meta) D.meta = m.meta;
    if (m.pi) D.pi = m.pi;
    if (m.lte) D.lte = m.lte;
    if (m.rec) D.rec = m.rec;
    if (m.ver) $('fVer').textContent = 'dashboard v' + m.ver;
    if (m.events) addEvents(m.events);
    if (m.tele && m.seq !== lastHistSeq) sampleHist(m);
  };
}
$('rate').addEventListener('change', function(){ prefs.rate = this.value; store('gs.rate', this.value); connect(); });
$('cSynth').addEventListener('change', function(){ prefs.synth = this.checked; store('gs.synth', this.checked ? '1':'0'); });
$('cInv').addEventListener('change', function(){ prefs.inv = this.checked; store('gs.inv', this.checked ? '1':'0'); });

/* ================= helpers on telemetry ================= */
function armIndex(){ var n = D.meta && D.meta.boxnames; var i = n ? n.indexOf('ARM') : -1; return i < 0 ? 0 : i; }
function modeOn(st, i){ if (!st) return false; var w = i < 32 ? st.modes_lo : st.modes_hi; return !!(((w >>> 0) >>> (i % 32)) & 1); }
function activeModes(){
  var t = D.tele, n = D.meta && D.meta.boxnames, out = [];
  if (!t || !t.status) return out;
  if (!n){ return modeOn(t.status, 0) ? ['ARM'] : []; }
  for (var i = 0; i < n.length && i < 64; i++) if (modeOn(t.status, i)) out.push(n[i]);
  return out;
}
function armed(){ return D.tele ? modeOn(D.tele.status, armIndex()) : false; }
function cells(){ var b = D.tele && D.tele.bat; return (b && b.cells > 0) ? b.cells : 3; }
function linkState(){
  if (!D.lastRx) return 'connecting';
  if (Date.now() - D.lastRx > 3500) return 'offline';
  if (D.age == null) return 'nodata';
  if (D.age > 1.5) return 'stale';
  return 'live';
}
/* radio link as judged by the server (INAV failsafe, RC-link flag, frame quality) */
function rx(){
  var r = D.rc, ls = linkState();
  if (!r || ls !== 'live' || r.state === 'unknown') return { s:'unknown', lq:null, cls:'', pill:'RX ?', hud:'' };
  var lq = r.lq;
  if (r.state === 'failsafe') return { s:'failsafe', lq:lq, cls:'bad', pill:'RX LOST · FAILSAFE', hud:'RX LOST' };
  if (r.state === 'lost') return { s:'lost', lq:lq, cls:'bad', pill:'RX LOST', hud:'RX LOST' };
  if (r.state === 'nolq') return { s:'nolq', lq:null, cls:'ok', pill:'RX ON', hud:'RX ON' };
  var cls = lq < 70 ? 'bad' : lq < 90 ? 'warn' : 'ok';
  return { s: lq < 70 ? 'weak' : 'ok', lq:lq, cls:cls, pill:'RX ' + lq + '%', hud:'RX ' + lq + '%' };
}
function ago(s){ if (s == null) return '—'; s = Math.round(s); return s < 60 ? s + ' s ago' : s < 3600 ? Math.floor(s / 60) + ' min ago' : Math.floor(s / 3600) + ' h ago'; }
function rcPct(v){ return v ? clamp((v - 1000) / 10, 0, 100) : null; }
function motPct(v){ return v ? clamp((v - 1000) / 10, 0, 100) : null; }

/* ================= video (WHEP from MediaMTX) ================= */
var V = { pc:null, retry:null, state:'off', lastBytes:0, lastT:0, playing:false };
var camBase = location.protocol + '//' + location.hostname + ':8889/cam';
/* Public (Tailscale Funnel, https) viewers cannot use WebRTC: they get the HLS player MediaMTX serves on :8443. */
var PUBLIC = location.protocol === 'https:' || /[?&]public=1/.test(location.search);
var hlsBase = 'https://' + location.hostname + ':8443/cam';
$('vLink').href = PUBLIC ? hlsBase : camBase;
function vState(s){ V.state = s; $('vState').textContent = s; }
function waitIce(pc, ms){
  return new Promise(function(res){
    if (pc.iceGatheringState === 'complete') return res();
    var t = setTimeout(res, ms);
    pc.addEventListener('icegatheringstatechange', function(){ if (pc.iceGatheringState === 'complete'){ clearTimeout(t); res(); } });
  });
}
function videoStop(){
  clearTimeout(V.retry);
  if (V.pc){ try { V.pc.close(); } catch(e){} V.pc = null; }
  $('vid').srcObject = null; V.playing = false; $('vStats').textContent = '';
  if ($('vframe').getAttribute('src')){ $('vframe').removeAttribute('src'); }
  $('vframe').hidden = true; $('vid').hidden = false;
}
function videoRetry(ms){ clearTimeout(V.retry); if (prefs.video) V.retry = setTimeout(videoStart, ms); }
function videoStart(){
  videoStop();
  if (!prefs.video){ vState('off'); return; }
  if (PUBLIC){
    $('vid').hidden = true; $('vframe').hidden = false; $('vframe').src = hlsBase;
    vState('public stream (a few seconds behind)'); return;
  }
  if (!window.RTCPeerConnection){ vState('not supported by this browser'); return; }
  vState('connecting…');
  var pc = new RTCPeerConnection({ iceServers: [] });
  V.pc = pc;
  pc.addTransceiver('video', { direction: 'recvonly' });
  pc.ontrack = function(e){
    var v = $('vid');
    if (v.srcObject !== e.streams[0]){ v.srcObject = e.streams[0]; var p = v.play(); if (p && p.catch) p.catch(function(){}); }
  };
  pc.onconnectionstatechange = function(){
    if (pc !== V.pc) return;
    var s = pc.connectionState;
    if (s === 'connected') vState('live');
    else if (s === 'failed' || s === 'disconnected' || s === 'closed'){ vState('lost · retrying'); V.playing = false; videoRetry(3000); }
  };
  pc.createOffer().then(function(o){ return pc.setLocalDescription(o); })
    .then(function(){ return waitIce(pc, 1500); })
    .then(function(){
      return fetch(camBase + '/whep', { method:'POST', headers:{ 'Content-Type':'application/sdp' }, body: pc.localDescription.sdp });
    })
    .then(function(r){
      if (r.status !== 201){ var e = new Error('HTTP ' + r.status); e.http = r.status; throw e; }
      return r.text();
    })
    .then(function(sdp){ if (pc === V.pc) return pc.setRemoteDescription({ type:'answer', sdp: sdp }); })
    .catch(function(err){ if (pc === V.pc){
      var why = !err || !err.http ? 'camera server unreachable' : err.http === 404 ? 'camera stream not running' : err.http === 400 ? 'browser cannot decode the stream' : 'HTTP ' + err.http;
      vState(why + ' · retrying'); try { pc.close(); } catch(e){} V.pc = null; videoRetry(8000); } });
}
function videoStats(){
  if (!V.pc || V.state !== 'live') return;
  V.pc.getStats().then(function(rep){
    rep.forEach(function(s){
      if (s.type === 'inbound-rtp' && s.kind === 'video'){
        var now = s.timestamp, kbps = '';
        if (V.lastT && now > V.lastT) kbps = ((s.bytesReceived - V.lastBytes) * 8 / (now - V.lastT)).toFixed(0) + ' kb/s';
        V.lastBytes = s.bytesReceived; V.lastT = now;
        var buf = (s.jitterBufferDelay && s.jitterBufferEmittedCount) ? Math.round(1000 * s.jitterBufferDelay / s.jitterBufferEmittedCount) + ' ms buffer' : '';
        $('vStats').textContent = [s.frameWidth && (s.frameWidth + '×' + s.frameHeight), s.framesPerSecond && (Math.round(s.framesPerSecond) + ' fps'), kbps, buf].filter(Boolean).join(' · ');
      }
    });
  }).catch(function(){});
}
function setVideoBtn(){ $('bVideo').setAttribute('aria-pressed', prefs.video ? 'true' : 'false'); $('bVideo').textContent = prefs.video ? 'VIDEO ON' : 'VIDEO OFF'; }
$('bVideo').addEventListener('click', function(){ prefs.video = !prefs.video; store('gs.video', prefs.video ? '1' : '0'); setVideoBtn(); videoStart(); });
setVideoBtn();

/* ================= HUD ================= */
var H = { W:0, H:0, built:false };
var screen = $('screen'), hud = $('hud'), synth = $('synth');
function svg(tag, attrs, parent, text){
  var e = document.createElementNS(NS, tag);
  for (var k in attrs) e.setAttribute(k, attrs[k]);
  if (text != null) e.textContent = text;
  if (parent) parent.appendChild(e);
  return e;
}
function hudBuild(){
  var W = screen.clientWidth, Hh = screen.clientHeight;
  if (!W || !Hh) return;
  H.W = W; H.H = Hh; H.cx = W / 2; H.cy = Hh / 2;
  H.small = W < 600;
  H.fs = H.small ? 11 : 14;            // base font size (px)
  H.ppd = Hh / 46;                     // pitch: px per degree (about ±20° visible)
  [hud, synth].forEach(function(s){ s.setAttribute('viewBox', '0 0 ' + W + ' ' + Hh); s.innerHTML = ''; });

  /* synthetic sky (behind video) */
  var sg = svg('g', { id:'sGround' }, synth);
  var big = Math.max(W, Hh) * 4;
  svg('rect', { x:-big, y:-big, width:2*big, height:big, fill:css('--sky') }, sg);
  svg('rect', { x:-big, y:0, width:2*big, height:big, fill:css('--ground') }, sg);
  svg('rect', { x:-big, y:-big, width:2*big, height:big*0.98, fill:css('--sky2'), opacity:.35 }, sg);

  var fs = H.fs, hudc = css('--hud');
  /* clip for the ladder */
  var defs = svg('defs', {}, hud);
  var cpL = svg('clipPath', { id:'cLad' }, defs);
  svg('rect', { x: W*0.18, y: Hh*0.16, width: W*0.64, height: Hh*0.66 }, cpL);
  var tapeW = H.small ? W * 0.56 : Math.min(W * 0.46, 520), tapeH = H.small ? 26 : 30;
  H.tape = { x: H.cx - tapeW/2, y: 10, w: tapeW, h: tapeH, ppd: tapeW / 70 };
  H.R = Math.min(Math.min(W, Hh) * 0.40, H.cy - (H.tape.y + H.tape.h + fs + 30));   // bank arc clears the heading box
  var cpH = svg('clipPath', { id:'cHdg' }, defs);
  svg('rect', { x: H.tape.x, y: H.tape.y, width: tapeW, height: tapeH + 4 }, cpH);
  var altH = Hh * 0.56, altW = H.small ? 46 : 58;
  H.alt = { x: W - altW - (H.small ? 8 : 16), y: H.cy - altH/2, w: altW, h: altH, ppm: altH / 10 };
  var cpA = svg('clipPath', { id:'cAlt' }, defs);
  svg('rect', { x: H.alt.x - 4, y: H.alt.y, width: altW + 8, height: altH }, cpA);
  H.thr = { x: H.small ? 10 : 18, y: H.cy - altH/2, w: H.small ? 12 : 16, h: altH };

  /* pitch ladder (rotates + translates) */
  var lad = svg('g', { 'clip-path':'url(#cLad)' }, hud);
  H.ladder = svg('g', {}, lad);
  svg('line', { x1: -W, x2: 2*W, y1: H.cy, y2: H.cy, class:'hudline', 'stroke-width': 2 }, H.ladder);
  for (var p = -60; p <= 60; p += 5){
    if (p === 0) continue;
    var y = H.cy - p * H.ppd, major = p % 10 === 0, w = major ? W * 0.11 : W * 0.05, gap = W * 0.045;
    var dash = p < 0 ? '8 6' : null;
    var a1 = { x1: H.cx - gap - w, x2: H.cx - gap, y1: y, y2: y, class:'hudline', 'stroke-width': major ? 2 : 1.4 };
    var a2 = { x1: H.cx + gap, x2: H.cx + gap + w, y1: y, y2: y, class:'hudline', 'stroke-width': major ? 2 : 1.4 };
    if (dash){ a1['stroke-dasharray'] = dash; a2['stroke-dasharray'] = dash; }
    svg('line', a1, H.ladder); svg('line', a2, H.ladder);
    var tick = p > 0 ? 8 : -8;
    svg('line', { x1: H.cx - gap - w, x2: H.cx - gap - w, y1: y, y2: y + tick, class:'hudline' }, H.ladder);
    svg('line', { x1: H.cx + gap + w, x2: H.cx + gap + w, y1: y, y2: y + tick, class:'hudline' }, H.ladder);
    if (major){
      svg('text', { x: H.cx - gap - w - 8, y: y + fs*0.35, 'text-anchor':'end', fill: hudc, 'font-size': fs - 1 }, H.ladder, Math.abs(p));
      svg('text', { x: H.cx + gap + w + 8, y: y + fs*0.35, fill: hudc, 'font-size': fs - 1 }, H.ladder, Math.abs(p));
    }
  }

  /* bank arc (fixed) + pointer (rotates) */
  var arc = svg('g', {}, hud);
  var R = H.R;
  function pol(a, r){ var t = (a - 90) * Math.PI / 180; return [H.cx + r * Math.cos(t), H.cy + r * Math.sin(t)]; }
  var s0 = pol(-60, R), s1 = pol(60, R);
  svg('path', { d: 'M' + s0[0] + ',' + s0[1] + ' A' + R + ',' + R + ' 0 0 1 ' + s1[0] + ',' + s1[1], class:'hudline', 'stroke-width':1.6 }, arc);
  [-60,-45,-30,-20,-10,0,10,20,30,45,60].forEach(function(a){
    var len = (a % 30 === 0) ? 14 : (Math.abs(a) === 45 ? 10 : 7);
    var p1 = pol(a, R), p2 = pol(a, R + len);
    svg('line', { x1:p1[0], y1:p1[1], x2:p2[0], y2:p2[1], class:'hudline', 'stroke-width': a === 0 ? 2.5 : 1.6 }, arc);
  });
  H.bankPtr = svg('g', {}, hud);
  var bp = pol(0, R - 2);
  svg('path', { d: 'M' + bp[0] + ',' + bp[1] + ' l-8,14 h16 z', fill: hudc, stroke:'#000', 'stroke-width':1 }, H.bankPtr);
  H.bankTxt = svg('text', { x: H.cx, y: H.cy - R + 34, 'text-anchor':'middle', fill: hudc, 'font-size': fs - 1 }, hud, '');

  /* aircraft symbol (fixed) */
  var sym = 'M' + (H.cx - W*0.13) + ',' + H.cy + ' h' + (W*0.07) + ' l' + (W*0.018) + ',' + (W*0.016) + ' l' + (W*0.018) + ',-' + (W*0.016) +
            ' M' + (H.cx + W*0.13) + ',' + H.cy + ' h-' + (W*0.07) + ' l-' + (W*0.018) + ',' + (W*0.016) + ' l-' + (W*0.018) + ',-' + (W*0.016);
  svg('path', { d: sym, stroke:'#000', 'stroke-width':6, fill:'none', 'stroke-linejoin':'round', opacity:.7 }, hud);
  svg('path', { d: sym, stroke:'#ffd24a', 'stroke-width':3, fill:'none', 'stroke-linejoin':'round' }, hud);
  svg('circle', { cx: H.cx, cy: H.cy, r: 3.5, fill:'#ffd24a', stroke:'#000' }, hud);

  /* heading tape */
  var ht = svg('g', { 'clip-path':'url(#cHdg)' }, hud);
  svg('rect', { x:H.tape.x, y:H.tape.y, width:H.tape.w, height:H.tape.h, fill:'rgba(0,0,0,.35)', rx:4 }, ht);
  H.hdgStrip = svg('g', {}, ht);
  var card = { 0:'N', 90:'E', 180:'S', 270:'W', 360:'N', '-90':'W', 450:'E', 540:'S', 630:'W', 720:'N', '-180':'S', '-270':'E', '-360':'N' };
  for (var d = -360; d <= 720; d += 5){
    var x = d * H.tape.ppd, major = d % 10 === 0;
    svg('line', { x1:x, x2:x, y1:H.tape.y + H.tape.h, y2:H.tape.y + H.tape.h - (major ? 10 : 5), class:'hudline', 'stroke-width':1.4 }, H.hdgStrip);
    if (d % 30 === 0){
      var hd = ((d % 360) + 360) % 360;
      var lab = card[d] || (hd / 10 < 10 ? '0' + hd / 10 : String(hd / 10));
      svg('text', { x:x, y:H.tape.y + 15, 'text-anchor':'middle', fill: card[d] ? '#fff' : hudc, 'font-size': fs, 'font-weight': card[d] ? 700 : 400 }, H.hdgStrip, lab);
    }
  }
  var hb = svg('g', {}, hud);
  svg('path', { d:'M' + H.cx + ',' + (H.tape.y + H.tape.h + 2) + ' l-7,9 h14 z', fill: hudc, stroke:'#000' }, hb);
  svg('rect', { x:H.cx - 30, y:H.tape.y + H.tape.h + 11, width:60, height:fs + 9, rx:4, fill:'rgba(0,0,0,.75)', stroke: hudc }, hb);
  H.hdgTxt = svg('text', { x:H.cx, y:H.tape.y + H.tape.h + 11 + fs + 2, 'text-anchor':'middle', fill:'#fff', 'font-size': fs + 1, 'font-weight':700 }, hb, '—');

  /* altitude tape (ticks rebuilt each frame) */
  var at = svg('g', {}, hud);
  svg('rect', { x:H.alt.x, y:H.alt.y, width:H.alt.w, height:H.alt.h, fill:'rgba(0,0,0,.35)', rx:4 }, at);
  H.altTicks = svg('g', { 'clip-path':'url(#cAlt)' }, at);
  svg('text', { x:H.alt.x + H.alt.w/2, y:H.alt.y - 8, 'text-anchor':'middle', fill:hudc, 'font-size':fs - 2 }, at, 'ALT m');
  svg('rect', { x:H.alt.x - 6, y:H.cy - (fs + 10)/2, width:H.alt.w + 12, height:fs + 10, rx:4, fill:'rgba(0,0,0,.8)', stroke:hudc }, at);
  H.altTxt = svg('text', { x:H.alt.x + H.alt.w/2, y:H.cy + fs*0.38, 'text-anchor':'middle', fill:'#fff', 'font-size':fs + 1, 'font-weight':700 }, at, '—');
  H.vsBar = svg('rect', { x:H.alt.x - 12, y:H.cy, width:5, height:0, fill:hudc }, at);
  H.vsTxt = svg('text', { x:H.alt.x + H.alt.w/2, y:H.alt.y + H.alt.h + fs + 6, 'text-anchor':'middle', fill:hudc, 'font-size':fs - 1 }, at, '');

  /* throttle tape */
  var tt = svg('g', {}, hud);
  svg('rect', { x:H.thr.x, y:H.thr.y, width:H.thr.w, height:H.thr.h, fill:'rgba(0,0,0,.4)', stroke:hudc, 'stroke-width':1.2, rx:3 }, tt);
  H.thrFill = svg('rect', { x:H.thr.x + 2, y:H.thr.y + H.thr.h, width:H.thr.w - 4, height:0, fill:hudc, opacity:.85 }, tt);
  H.motFill = svg('rect', { x:H.thr.x + H.thr.w + 4, y:H.thr.y + H.thr.h, width:4, height:0, fill:'#ffd24a' }, tt);
  svg('text', { x:H.thr.x, y:H.thr.y - 8, fill:hudc, 'font-size':fs - 2 }, tt, 'THR');
  H.thrTxt = svg('text', { x:H.thr.x, y:H.thr.y + H.thr.h + fs + 6, fill:'#fff', 'font-size':fs, 'font-weight':700 }, tt, '—');

  /* corner readouts */
  var pad = H.small ? 10 : 16, line = fs + 6;
  H.tl = svg('text', { x: H.thr.x + H.thr.w + 18, y: pad + fs, fill:'#fff', 'font-size':fs + 2, 'font-weight':700 }, hud, '');
  H.tl2 = svg('text', { x: H.thr.x + H.thr.w + 18, y: pad + fs + line, fill:hudc, 'font-size':fs - 1 }, hud, '');
  H.tr = svg('text', { x: W - pad, y: pad + fs, 'text-anchor':'end', fill:hudc, 'font-size':fs - 1 }, hud, '');
  H.tr2 = svg('text', { x: W - pad, y: pad + fs + line, 'text-anchor':'end', fill:hudc, 'font-size':fs - 1 }, hud, '');
  H.bl = svg('text', { x: pad + (H.small ? 26 : 34), y: Hh - pad - line, fill:'#fff', 'font-size':fs + 6, 'font-weight':700 }, hud, '');
  H.bl2 = svg('text', { x: pad + (H.small ? 26 : 34), y: Hh - pad, fill:hudc, 'font-size':fs }, hud, '');
  H.br = svg('text', { x: W - pad - (H.small ? 58 : 80), y: Hh - pad - line, 'text-anchor':'end', fill:'#fff', 'font-size':fs + 2, 'font-weight':700 }, hud, '');
  H.br2 = svg('text', { x: W - pad - (H.small ? 58 : 80), y: Hh - pad, 'text-anchor':'end', fill:hudc, 'font-size':fs }, hud, '');
  /* warning banner */
  H.warnBg = svg('rect', { x: H.cx - 170, y: H.cy + H.R * 0.55, width: 340, height: fs + 16, rx: 6, fill:'rgba(120,10,6,.85)', stroke:'#ff5a4f', visibility:'hidden' }, hud);
  H.warn = svg('text', { x: H.cx, y: H.cy + H.R * 0.55 + fs + 4, 'text-anchor':'middle', fill:'#fff', 'font-size': fs + 3, 'font-weight':700 }, hud, '');
  H.built = true;
}
new ResizeObserver(function(){ hudBuild(); }).observe(screen);

function angDiff(a, b){ var d = ((b - a + 540) % 360) - 180; return d; }
function mmss(s){ s = Math.max(0, Math.floor(s || 0)); return Math.floor(s / 60) + ':' + ('0' + (s % 60)).slice(-2); }

var HUDC = null;
function hudFrame(){
  requestAnimationFrame(hudFrame);
  if (!H.built) return;
  var t = D.tele, hudc = HUDC || (HUDC = css('--hud'));
  if (t && t.att){
    var k = 0.35;
    var tr = t.att.roll, tp = prefs.inv ? -t.att.pitch : t.att.pitch, ty = ((t.att.yaw % 360) + 360) % 360;
    if (!disp.has){ disp.roll = tr; disp.pitch = tp; disp.yaw = ty; disp.has = true; }
    disp.roll += (tr - disp.roll) * k;
    disp.pitch += (tp - disp.pitch) * k;
    disp.yaw = (disp.yaw + angDiff(disp.yaw, ty) * k + 360) % 360;
    var ta = t.alt && t.alt.m != null ? t.alt.m : 0;
    disp.alt += (ta - disp.alt) * k;
  }
  var roll = disp.roll, pitch = disp.pitch, yaw = disp.yaw;
  var rot = 'rotate(' + (-roll) + ' ' + H.cx + ' ' + H.cy + ')';
  H.ladder.setAttribute('transform', rot + ' translate(0 ' + (pitch * H.ppd) + ')');
  H.bankPtr.setAttribute('transform', rot);
  $('sGround').setAttribute('transform', 'translate(' + H.cx + ' ' + H.cy + ') rotate(' + (-roll) + ') translate(0 ' + (pitch * H.ppd) + ')');
  H.bankTxt.textContent = Math.abs(roll) >= 1 ? (Math.abs(roll).toFixed(0) + '°' + (roll > 0 ? ' R' : ' L')) : '';

  H.hdgStrip.setAttribute('transform', 'translate(' + (H.cx - yaw * H.tape.ppd) + ' 0)');
  H.hdgTxt.textContent = ('00' + Math.round(yaw) % 360).slice(-3) + '°';

  /* altitude ticks around current value */
  var A = H.alt, alt = disp.alt, s = '';
  var lo = Math.floor((alt - 6) * 2) / 2, hi = alt + 6;
  for (var v = lo; v <= hi; v += 0.5){
    var y = H.cy - (v - alt) * A.ppm, major = Math.abs(v - Math.round(v)) < 1e-6;
    s += '<line x1="' + A.x + '" x2="' + (A.x + (major ? 12 : 6)) + '" y1="' + y + '" y2="' + y + '" class="hudline" stroke-width="1.4"/>';
    if (major) s += '<text x="' + (A.x + A.w - 6) + '" y="' + (y + H.fs * 0.35) + '" text-anchor="end" fill="' + hudc + '" font-size="' + (H.fs - 1) + '">' + Math.round(v) + '</text>';
  }
  H.altTicks.innerHTML = s;
  var hasAlt = t && t.alt && t.alt.age >= 0;
  H.altTxt.textContent = hasAlt ? alt.toFixed(1) : '—';
  var vs = hasAlt ? (t.alt.vs || 0) : 0, vh = clamp(vs / 3, -1, 1) * A.h / 2;
  H.vsBar.setAttribute('y', vh >= 0 ? H.cy - vh : H.cy); H.vsBar.setAttribute('height', Math.abs(vh));
  H.vsTxt.textContent = hasAlt ? ((vs >= 0 ? '+' : '') + vs.toFixed(1) + ' m/s') : '';

  /* throttle: stick (green) and average motor output (yellow) */
  var thr = t && t.rc && t.rc.length > 3 ? rcPct(t.rc[3]) : null;
  var mot = t && t.motors && t.motors.length >= 4 ? (motPct(t.motors[0]) + motPct(t.motors[1]) + motPct(t.motors[2]) + motPct(t.motors[3])) / 4 : null;
  var th = H.thr, fh = thr == null ? 0 : (th.h - 4) * thr / 100, mh = mot == null ? 0 : th.h * mot / 100;
  H.thrFill.setAttribute('y', th.y + th.h - 2 - fh); H.thrFill.setAttribute('height', fh);
  H.motFill.setAttribute('y', th.y + th.h - mh); H.motFill.setAttribute('height', mh);
  H.thrTxt.textContent = thr == null ? '—' : Math.round(thr) + '%';

  /* corners */
  var ar = armed(), f = D.flight || {};
  var corners = !H.small;   // on a phone the header already shows these
  H.tl.textContent = !corners ? '' : (ar ? 'ARMED  ' + mmss(f.armed_for) : 'DISARMED');
  H.tl.setAttribute('fill', ar ? '#ff6b61' : '#fff');
  var md = activeModes().filter(function(n){ return n !== 'ARM'; });
  H.tl2.textContent = !corners ? '' : (md.length ? md.join(' · ') : (t ? 'ACRO' : ''));
  var r = t && t.rates;
  var X = rx();
  H.tr.textContent = !corners ? '' : X.hud;
  H.tr.setAttribute('fill', X.cls === 'bad' ? '#ff6b61' : X.cls === 'warn' ? '#ffc94d' : '#fff');
  H.tr2.textContent = !corners ? '' : linkState() === 'live' ? ((r ? 'ATT ' + Math.round(r.att || 0) + ' Hz · ' : '') + (D.age != null ? D.age.toFixed(2) + ' s' : '')) : linkState().toUpperCase();
  var b = t && t.bat;
  if (b && b.v){
    H.bl.textContent = b.v.toFixed(b.src === 'v2' ? 2 : 1) + ' V';
    H.bl2.textContent = (b.v / cells()).toFixed(2) + ' V/cell · ' + fmt(b.a, 1) + ' A';
    var pc = b.v / cells();
    H.bl.setAttribute('fill', pc < 3.3 ? '#ff6b61' : (pc < 3.5 ? '#ffc94d' : '#fff'));
    H.br.textContent = (b.mah != null ? b.mah : '—') + ' mAh';
    H.br2.textContent = (b.pct >= 0 ? b.pct + '% · ' : '') + fmt(b.w, 0) + ' W';
  } else { H.bl.textContent = ''; H.bl2.textContent = ''; H.br.textContent = ''; H.br2.textContent = ''; }

  /* warnings, most important first */
  var w = '', ls = linkState();
  if (ls === 'offline') w = 'GROUND STATION OFFLINE';
  else if (ls === 'stale') w = 'TELEMETRY LOST';
  else if (X.s === 'failsafe') w = 'RADIO LOST — FAILSAFE LANDING';
  else if (X.s === 'lost') w = 'RADIO LINK LOST';
  else if (b && b.v > 1 && b.v / cells() < 3.3) w = 'BATTERY CRITICAL — LAND';
  else if (X.s === 'weak') w = 'WEAK SIGNAL — TURN BACK';
  else if (D.pi && D.pi.throttled != null && (D.pi.throttled & 1)) w = 'PI UNDER-VOLTAGE';
  else if (b && b.v > 1 && b.v / cells() < 3.5) w = 'BATTERY LOW';
  else if (md.indexOf('FAILSAFE') >= 0) w = 'FAILSAFE';
  var blink = (Date.now() / 500 | 0) % 2 === 0;
  H.warn.textContent = w;
  H.warnBg.setAttribute('visibility', w && blink ? 'visible' : 'hidden');
  H.warn.setAttribute('visibility', w && blink ? 'visible' : 'hidden');

  /* background: video when frames are really arriving, synthetic sky otherwise or when chosen */
  var vv = $('vid');
  if (vv.srcObject && vv.videoWidth > 0 && vv.readyState >= 2){
    if (vv.currentTime !== V.lastCT){ V.lastCT = vv.currentTime; V.lastAdv = Date.now(); }
    V.playing = Date.now() - (V.lastAdv || 0) < 3000;
  } else V.playing = false;
  var showSynth = prefs.synth || !V.playing;
  synth.style.visibility = showSynth ? 'visible' : 'hidden';
  $('vid').style.visibility = (!prefs.synth && V.playing) ? 'visible' : 'hidden';
}
requestAnimationFrame(hudFrame);

/* ================= panels (10 Hz) ================= */
var MOTORS = [ // INAV Quad X positions
  { n:1, name:'M1', pos:'rear right', x:186, y:178 },
  { n:2, name:'M2', pos:'front right', x:186, y:62 },
  { n:3, name:'M3', pos:'rear left', x:54, y:178 },
  { n:4, name:'M4', pos:'front left', x:54, y:62 }
];
(function buildQuad(){
  var q = $('quad');
  svg('path', { d:'M120,26 l-9,14 h18 z', fill:css('--accent') }, q);
  svg('text', { x:120, y:20, 'text-anchor':'middle', fill:css('--mute'), 'font-size':10, 'font-family':'monospace' }, q, 'FRONT');
  MOTORS.forEach(function(m){ svg('line', { x1:120, y1:120, x2:m.x, y2:m.y, stroke:'#2a3744', 'stroke-width':8, 'stroke-linecap':'round' }, q); });
  svg('rect', { x:96, y:96, width:48, height:48, rx:8, fill:'#16202a', stroke:'#2a3744' }, q);
  svg('text', { x:120, y:124, 'text-anchor':'middle', fill:css('--mute'), 'font-size':10, 'font-family':'monospace' }, q, 'FC');
  var C = 2 * Math.PI * 30;
  MOTORS.forEach(function(m, i){
    svg('circle', { cx:m.x, cy:m.y, r:38, fill:'#0d1218', stroke:'#1f2a35', 'stroke-width':2 }, q);
    svg('circle', { cx:m.x, cy:m.y, r:30, fill:'none', stroke:'#1c2631', 'stroke-width':8 }, q);
    m.arc = svg('circle', { cx:m.x, cy:m.y, r:30, fill:'none', stroke:css('--m' + m.n), 'stroke-width':8,
      'stroke-dasharray':'0 ' + C, transform:'rotate(-90 ' + m.x + ' ' + m.y + ')', 'stroke-linecap':'butt' }, q);
    m.C = C;
    m.pct = svg('text', { x:m.x, y:m.y + 5, 'text-anchor':'middle', fill:'#fff', 'font-size':16, 'font-weight':700, 'font-family':'monospace' }, q, '—');
    m.lab = svg('text', { x:m.x, y:m.y - 12, 'text-anchor':'middle', fill:css('--mute'), 'font-size':9, 'font-family':'monospace' }, q, m.name);
    m.us = svg('text', { x:m.x, y:m.y + 19, 'text-anchor':'middle', fill:css('--mute'), 'font-size':9, 'font-family':'monospace' }, q, '');
  });
  var rows = $('mRows');
  MOTORS.forEach(function(m){
    var r = document.createElement('div'); r.className = 'mrow';
    r.innerHTML = '<span style="color:var(--m' + m.n + ')">' + m.name + '</span><div class="meter"><i style="background:var(--m' + m.n + ')"></i></div><b>—</b>';
    r.title = m.name + ' · ' + m.pos;
    rows.appendChild(r); m.row = r;
  });
})();
function axisRows(id, labels){
  var host = $(id), out = [];
  labels.forEach(function(l){
    var r = document.createElement('div'); r.className = 'axis';
    r.innerHTML = '<span style="color:var(--mute)">' + l + '</span><div class="cbar"><i></i></div><b>—</b>';
    host.appendChild(r); out.push(r);
  });
  return out;
}
var gyroRows = axisRows('gyroRows', ['X', 'Y', 'Z']);
var accRows = axisRows('accRows', ['X', 'Y', 'Z']);
function setCbar(row, v, range, txt){
  var i = row.querySelector('i'), f = clamp(v / range, -1, 1);
  i.style.left = (f >= 0 ? 50 : 50 + f * 50) + '%'; i.style.width = Math.abs(f) * 50 + '%';
  row.querySelector('b').textContent = txt;
}
var auxRows = [];
(function(){
  var host = $('auxRows');
  for (var c = 5; c <= 8; c++){
    var r = document.createElement('div'); r.className = 'aux';
    r.innerHTML = '<span style="color:var(--mute)">CH' + c + '</span><div class="track"><i></i></div><b>—</b>';
    host.appendChild(r); auxRows.push(r);
  }
})();
function setStale(id, ageMs, emId){
  var stale = ageMs == null || ageMs < 0 || ageMs > 1500 || linkState() !== 'live';
  $(id).classList.toggle('stale', stale);
  if (emId) $(emId).textContent = (ageMs == null || ageMs < 0) ? 'no data' : (stale ? 'stale' : (ageMs + ' ms'));
}
function setTag(el, text, cls){ el.textContent = text; el.className = 'tag' + (cls ? ' ' + cls : ''); }
function pill(id, text, cls){ var e = $(id); e.textContent = text; e.className = 'pill' + (cls ? ' ' + cls : ''); }

function panels(){
  var t = D.tele, ls = linkState();
  /* header */
  if (ls === 'live') pill('pLink', D.src && D.src.indexOf('journal') >= 0 ? 'LIVE · SLOW SOURCE' : 'LIVE', D.src && D.src.indexOf('journal') >= 0 ? 'warn' : 'ok');
  else if (ls === 'stale') pill('pLink', 'STALE ' + (D.age || 0).toFixed(0) + 's', 'warn');
  else if (ls === 'offline') pill('pLink', 'OFFLINE', 'bad');
  else if (ls === 'nodata') pill('pLink', 'NO DATA', 'warn');
  else pill('pLink', 'CONNECTING', '');
  var ar = armed();
  pill('pArm', t ? (ar ? 'ARMED' : 'DISARMED') : '—', t ? (ar ? 'armed' : 'ok') : '');
  var f = D.flight || {};
  $('tArm').textContent = mmss(ar ? f.armed_for : f.total);
  document.querySelector('.timer small').textContent = ar ? 'ARMED' : 'TOTAL';
  var md = activeModes();
  $('modes').innerHTML = md.map(function(n){ return '<span class="chip' + (n === 'ARM' ? ' arm' : '') + '">' + n.replace(/[<>&]/g, '') + '</span>'; }).join('');
  $('srcName').textContent = D.src || '—';
  if (t && t.rates){
    $('rAtt').textContent = fmt(t.rates.att, 0);
    $('rAll').textContent = t.rates.req != null ? fmt(t.rates.req, 0) + ' req/s' : '—';
  }
  var X = rx();
  pill('pRx', X.pill, X.cls);
  linkCard(X, t);
  piPanel(ls);
  if (!t) return;

  /* battery */
  var b = t.bat || {}, n = cells(), per = b.v ? b.v / n : null;
  setStale('cardBat', b.age, null);
  $('batSrc').textContent = b.src === 'v2' ? 'FC · 0.01 V' : (b.src === 'v1' ? 'FC · 0.1 V' : (b.src || '—'));
  $('bV').textContent = b.v ? b.v.toFixed(b.src === 'v2' ? 2 : 1) : '—';
  $('bCell').textContent = per ? per.toFixed(2) : '—';
  var st = b.state, stTxt = st === 0 ? 'OK' : st === 1 ? 'WARNING' : st === 2 ? 'CRITICAL' : st === 3 ? 'NOT PRESENT' : null;
  if (!stTxt && per) stTxt = per < 3.3 ? 'CRITICAL' : per < 3.5 ? 'LOW' : 'OK';
  setTag($('bState'), stTxt || '—', stTxt === 'OK' ? 'ok' : (stTxt === 'CRITICAL' || stTxt === 'NOT PRESENT') ? 'bad' : stTxt ? 'warn' : '');
  if (per){
    var frac = clamp((per - 3.3) / (4.2 - 3.3), 0, 1);
    $('bBar').style.width = (frac * 100).toFixed(0) + '%';
    $('bBar').style.background = per < 3.3 ? 'var(--bad)' : per < 3.5 ? 'var(--warn)' : 'var(--ok)';
  }
  $('bA').textContent = fmt(b.a, 2);
  $('bW').textContent = fmt(b.w, 1);
  $('bMah').textContent = b.mah != null ? b.mah : '—';
  $('bWh').textContent = b.mwh ? (b.mwh / 1000).toFixed(2) : '—';
  $('bPct').textContent = b.pct >= 0 ? b.pct : '—';
  var left = (b.remain > 0 && b.a > 1) ? (b.remain / 1000) / b.a * 60 : null;
  $('bTime').textContent = left != null ? (left >= 60 ? '60+ min' : left.toFixed(1) + ' min') : '—';

  /* motors */
  var ms = t.motors || [];
  setStale('cardMot', t.motor_age, 'motAge');
  var pcts = [];
  MOTORS.forEach(function(m){
    var raw = ms[m.n - 1], p = motPct(raw);
    if (p != null) pcts.push(p);
    m.arc.setAttribute('stroke-dasharray', (p == null ? 0 : m.C * p / 100) + ' ' + m.C);
    m.pct.textContent = p == null ? '—' : Math.round(p) + '%';
    m.us.textContent = raw ? raw + ' µs' : '';
    m.row.querySelector('i').style.width = (p || 0) + '%';
    m.row.querySelector('b').textContent = raw ? raw : '—';
  });
  if (pcts.length === 4){
    var avg = pcts.reduce(function(a, c){ return a + c; }, 0) / 4, spread = Math.max.apply(null, pcts) - Math.min.apply(null, pcts);
    $('mAvg').textContent = avg.toFixed(0);
    $('mSpread').textContent = spread.toFixed(0);
    $('mSpread').parentNode.style.color = spread < 8 ? 'var(--ok)' : spread < 20 ? 'var(--warn)' : 'var(--bad)';
  }

  /* sticks: INAV order is roll, pitch, yaw, throttle, then AUX */
  var rc = t.rc || [];
  setStale('cardRc', t.rc_age, 'rcAge');
  function gpos(el, x, y){ var i = el.querySelector('i'); i.style.left = (8 + 84 * clamp((x - 1000) / 1000, 0, 1)) + '%'; i.style.top = (92 - 84 * clamp((y - 1000) / 1000, 0, 1)) + '%'; }
  if (rc.length >= 4){
    gpos($('gL'), rc[2], rc[3]); gpos($('gR'), rc[0], rc[1]);
    $('cY').textContent = rc[2]; $('cT').textContent = rc[3]; $('cR').textContent = rc[0]; $('cP').textContent = rc[1];
  }
  auxRows.forEach(function(r, i){
    var v = rc[4 + i];
    if (!v){ r.querySelector('b').textContent = '—'; return; }
    r.querySelector('i').style.left = clamp((v - 1000) / 10, 0, 100) + '%';
    var pos = v < 1300 ? 'LOW' : v > 1700 ? 'HIGH' : 'MID';
    r.querySelector('b').textContent = v + ' ' + pos;
  });

  /* sensors */
  var imu = t.imu || {}, alt = t.alt || {}, s2 = t.status || {};
  setStale('cardSens', imu.age, 'sensAge');
  if (imu.gyro) gyroRows.forEach(function(r, i){ setCbar(r, imu.gyro[i], 250, fmt(imu.gyro[i], 0)); });
  if (imu.acc){
    accRows.forEach(function(r, i){ setCbar(r, imu.acc[i], 2, fmt(imu.acc[i], 2)); });
  }
  $('sAlt').textContent = alt.age >= 0 ? fmt(alt.m, 2) : '—';
  $('sVs').textContent = alt.age >= 0 ? fmt(alt.vs, 2) : '—';
  $('sLoop').textContent = s2.cycle || '—';
  $('sLoad').textContent = s2.src === 'v2' ? s2.load : '—';
  var r = t.rates || {};
  $('rates').innerHTML = ['att', 'bat', 'motor', 'rc', 'imu', 'alt', 'status'].map(function(k){
    return k + ' <b style="color:var(--text)">' + fmt(r[k], 0) + '</b>';
  }).join(' · ') + (r.timeouts ? ' · <span style="color:var(--warn)">timeouts ' + fmt(r.timeouts, 1) + '/s</span>' : '');

}
function piPanel(ls){
  renderRec();
  /* Pi */
  var pi = D.pi;
  if (pi){
    $('cardPi').classList.toggle('stale', ls === 'offline');
    $('pTemp').textContent = pi.temp != null ? pi.temp.toFixed(0) : '—';
    if (pi.temp != null){
      $('pTempBar').style.width = clamp((pi.temp - 30) / 55 * 100, 0, 100) + '%';
      $('pTempBar').style.background = pi.temp >= 80 ? 'var(--bad)' : pi.temp >= 70 ? 'var(--warn)' : 'var(--ok)';
    }
    var th = pi.throttled;
    if (th == null) setTag($('pPower'), 'power: unknown', '');
    else if (th & 1) setTag($('pPower'), 'UNDER-VOLTAGE NOW', 'bad');
    else if (th & 0x10000) setTag($('pPower'), 'under-voltage earlier', 'warn');
    else if (th & 0x6) setTag($('pPower'), 'throttling', 'warn');
    else setTag($('pPower'), 'power OK', 'ok');
    $('pCpu').textContent = pi.cpu_pct != null ? pi.cpu_pct : '—';
    $('pRam').textContent = pi.mem_used_pct != null ? pi.mem_used_pct : '—';
    var u = pi.uptime || 0;
    $('piUp').textContent = 'up ' + (u >= 3600 ? Math.floor(u / 3600) + 'h ' : '') + Math.floor((u % 3600) / 60) + 'm';
    var L = D.lte;
    if (L){
      var mb = function(b){ return (b * 8 / 1e6); };
      $('dIf').textContent = L.iface;
      $('dTx').textContent = L.present ? fmt(mb(L.tx_rate), 2) : '—';
      $('dRx').textContent = L.present ? fmt(mb(L.rx_rate), 2) : '—';
      $('dToday').textContent = fmtBytes(L.today[0] + L.today[1]);
      $('dSess').textContent = fmtBytes(L.session[0] + L.session[1]);
      $('dTotal').textContent = fmtBytes(L.total[0] + L.total[1]);
      var perH = (L.rx_rate + L.tx_rate) * 3600;
      $('dHour').textContent = (L.present && perH > 72e6) ? fmtBytes(perH) + '/h' : 'idle';
      var note = !L.present ? 'The 4G stick (' + L.iface + ') is not connected to the Pi.'
        : L.active ? 'Internet goes through 4G now, so this uses your SIM data.'
        : 'Internet goes through ' + (L.route || 'another link') + ' now, 4G is idle.';
      note += ' Up ' + fmtBytes(L.today[1]) + ' / down ' + fmtBytes(L.today[0]) + ' today. Counting since ' + (L.since || '—') + '.';
      if (L.saved === false) note += ' (totals are not being saved)';
      $('dNote').textContent = note;
      drawLte(L.hist || []);
    }
    $('pNet').innerHTML = (pi.net || []).map(function(n){
      var label = n.name === 'tailscale0' ? 'tailscale' : n.name;
      return '<span class="tag ' + (n.up ? 'ok' : '') + '">' + label.replace(/[<>&]/g, '') + (n.dbm != null ? ' ' + n.dbm + ' dBm' : '') + (n.up ? ' ✓' : ' ✗') + '</span>';
    }).join('');
  }
}
function linkCard(X, t){
  var r = D.rc || {};
  $('cardLink').classList.toggle('stale', X.s === 'unknown');
  $('lkSub').textContent = X.s === 'nolq' ? 'on/off only' : (t && t.status && t.status.src === 'v2' ? 'from INAV' : (D.src || '—'));
  $('lkLq').textContent = X.s === 'lost' || X.s === 'failsafe' ? '0' : (X.lq != null ? X.lq : '—');
  var label = { ok:'RX ON', weak:'WEAK', lost:'LOST', failsafe:'FAILSAFE', nolq:'RX ON', unknown:'—' }[X.s];
  setTag($('lkState'), label, X.cls);
  $('lkHint').textContent = {
    ok: 'receiver hearing the transmitter',
    weak: 'frames dropping: turn back now',
    lost: 'receiver not hearing the transmitter',
    failsafe: 'INAV failsafe running (Land)',
    nolq: 'no quality number from this receiver',
    unknown: 'no telemetry from the FC'
  }[X.s];
  var q = X.s === 'lost' || X.s === 'failsafe' ? 0 : X.lq;
  $('lkBar').style.width = (q == null ? 0 : q) + '%';
  $('lkBar').style.background = X.cls === 'bad' ? 'var(--bad)' : X.cls === 'warn' ? 'var(--warn)' : 'var(--ok)';
  $('lkMin').textContent = r.min_lq != null ? r.min_lq : '—';
  $('lkMin').parentNode.style.color = r.min_lq == null ? '' : r.min_lq < 70 ? 'var(--bad)' : r.min_lq < 90 ? 'var(--warn)' : '';
  $('lkLoss').textContent = r.losses != null ? r.losses : '—';
  $('lkLoss').parentNode.style.color = r.losses ? 'var(--warn)' : '';
  $('lkLast').textContent = r.lost_for != null ? 'now ' + Math.round(r.lost_for) + ' s' : (r.since_loss != null ? ago(r.since_loss) : 'never');
  $('glRate').textContent = GL.rate != null ? GL.rate.toFixed(0) : '—';
  $('glRtt').textContent = GL.rtt != null ? Math.round(GL.rtt) : '—';
  $('glRtt').parentNode.style.color = GL.rtt == null ? '' : GL.rtt > 600 ? 'var(--bad)' : GL.rtt > 250 ? 'var(--warn)' : '';
  $('glFc').textContent = t && t.rates && t.rates.req != null ? fmt(t.rates.req, 0) : '—';
  $('glAge').textContent = D.age != null ? D.age.toFixed(2) : '—';
}
/* ground link: delivered updates per second and HTTP round trip to the Pi */
setInterval(function(){
  var now = Date.now(), dt = (now - GL.t0) / 1000;
  GL.rate = GL.n / dt; GL.n = 0; GL.t0 = now;
}, 1000);
function ping(){
  var t0 = performance.now(), done = false;
  var to = setTimeout(function(){ if (!done){ done = true; GL.rtt = null; } }, 3000);
  fetch('healthz?t=' + Date.now(), { cache:'no-store' }).then(function(r){ return r.text(); }).then(function(){
    if (done) return; done = true; clearTimeout(to); GL.rtt = performance.now() - t0;
  }).catch(function(){ if (!done){ done = true; clearTimeout(to); GL.rtt = null; } });
}
ping(); setInterval(ping, 2000);
setInterval(panels, 100);
setInterval(videoStats, 1000);

/* ================= history graphs ================= */
var HN = 600, hist = { v:[], a:[], m1:[], m2:[], m3:[], m4:[], alt:[], lq:[] }, lastHistSeq = -1, lastHistT = 0;
function sampleHist(m){
  var now = Date.now();
  if (now - lastHistT < 200) return;   // 5 Hz, same as the server
  lastHistT = now; lastHistSeq = m.seq;
  var t = m.tele, b = t.bat || {}, mo = t.motors || [];
  hist.v.push(b.v); hist.a.push(b.a);
  for (var i = 0; i < 4; i++) hist['m' + (i + 1)].push(mo[i] || null);
  hist.alt.push(t.alt ? t.alt.m : null);
  hist.lq.push(t.rssi != null ? Math.round(Math.min(Math.max(t.rssi, 0), 1023) * 100 / 1023) : null);
  for (var k in hist) if (hist[k].length > HN) hist[k].shift();
}
fetch('api/history').then(function(r){ return r.json(); }).then(function(h){
  ['v', 'a', 'm1', 'm2', 'm3', 'm4', 'alt', 'lq'].forEach(function(k){ if (h[k] && h[k].length) hist[k] = h[k].slice(-HN).concat(hist[k]).slice(-HN); });
}).catch(function(){});

function drawGraph(id, series, opts){
  var c = $(id), dpr = window.devicePixelRatio || 1, w = c.clientWidth, h = c.clientHeight;
  if (!w) return;
  if (c.width !== Math.round(w * dpr)){ c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
  var g = c.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h);
  var padL = 34, padR = opts.right ? 34 : 6, padT = 6, padB = 6, pw = w - padL - padR, ph = h - padT - padB;
  g.font = '10px ui-monospace, monospace'; g.textBaseline = 'middle';
  function axis(lo, hi, side, color, dec){
    for (var i = 0; i <= 2; i++){
      var v = lo + (hi - lo) * i / 2, y = padT + ph - ph * i / 2;
      if (side === 'l'){ g.strokeStyle = '#1f2a35'; g.beginPath(); g.moveTo(padL, y); g.lineTo(padL + pw, y); g.stroke(); }
      g.fillStyle = color; g.textAlign = side === 'l' ? 'right' : 'left';
      g.fillText(v.toFixed(dec), side === 'l' ? padL - 4 : padL + pw + 4, y);
    }
  }
  series.forEach(function(s){
    var d = s.data, n = d.length; if (n < 2) return;
    var lo = s.lo, hi = s.hi;
    if (s.auto){
      var vals = d.filter(function(x){ return x != null; });
      if (!vals.length) return;
      lo = Math.min.apply(null, vals); hi = Math.max.apply(null, vals);
      var pad = Math.max((hi - lo) * 0.15, s.minSpan || 0.1); lo -= pad; hi += pad;
      if (s.floor != null) lo = Math.max(lo, s.floor);
    }
    if (s.axis) axis(lo, hi, s.axis, s.color, s.dec);
    (s.refs || []).forEach(function(rv){
      var y = padT + ph - (rv.v - lo) / (hi - lo) * ph;
      g.save(); g.setLineDash([4, 4]); g.strokeStyle = rv.color; g.lineWidth = 1;
      g.beginPath(); g.moveTo(padL, y); g.lineTo(padL + pw, y); g.stroke(); g.restore();
      g.fillStyle = rv.color; g.textAlign = 'left'; g.fillText(rv.label, padL + 4, y - 7);
    });
    g.strokeStyle = s.color; g.lineWidth = 1.6; g.beginPath();
    var started = false;
    for (var i = 0; i < n; i++){
      var v = d[i]; if (v == null){ started = false; continue; }
      var x = padL + pw - (n - 1 - i) / (HN - 1) * pw, y = padT + ph - (v - lo) / (hi - lo) * ph;
      if (!started){ g.moveTo(x, y); started = true; } else g.lineTo(x, y);
    }
    g.stroke();
  });
}
function last(a){ for (var i = a.length - 1; i >= 0; i--) if (a[i] != null) return a[i]; return null; }
setInterval(function(){
  drawGraph('gBat', [
    { data: hist.v, auto:true, minSpan:0.15, color: css('--accent'), axis:'l', dec:2 },
    { data: hist.a, auto:true, minSpan:0.5, floor:0, color: css('--warn'), axis:'r', dec:1 }
  ], { right:true });
  drawGraph('gMot', [1, 2, 3, 4].map(function(i){ return { data: hist['m' + i], lo:1000, hi:2000, color: css('--m' + i), axis: i === 1 ? 'l' : null, dec:0 }; }), {});
  drawGraph('gLq', [{ data: hist.lq, lo:0, hi:100, color: css('--ok'), axis:'l', dec:0,
    refs:[{ v:70, color: css('--bad'), label:'70 turn back' }] }], {});
  var lqv = hist.lq.filter(function(x){ return x != null; });
  $('gLqTxt').textContent = lqv.length ? ('now ' + last(hist.lq) + '% · lowest ' + Math.min.apply(null, lqv) + '%') : 'no data';
  drawGraph('gAlt', [{ data: hist.alt, auto:true, minSpan:0.5, color: css('--hud'), axis:'l', dec:1 }], {});
  var vmin = Math.min.apply(null, hist.v.filter(function(x){ return x != null; }));
  $('gBatTxt').textContent = hist.v.length ? ('now ' + fmt(last(hist.v), 2) + ' V · min ' + fmt(vmin, 2) + ' V · peak ' + fmt(Math.max.apply(null, hist.a.filter(function(x){ return x != null; })), 1) + ' A') : '';
  $('gMotTxt').textContent = 'µs, 1000–2000';
  $('gAltTxt').textContent = last(hist.alt) != null ? 'now ' + fmt(last(hist.alt), 1) + ' m' : 'no baro data';
}, 500);

/* ================= events ================= */
var evs = [], evIds = {};
function addEvents(list){
  list.forEach(function(e){ if (!evIds[e.id]){ evIds[e.id] = 1; evs.push(e); } });
  evs.sort(function(a, b){ return b.id - a.id; });
  if (evs.length > 100) evs.length = 100;
  var ul = $('evList');
  ul.innerHTML = evs.map(function(e){
    var d = new Date(e.ts * 1000), ts = ('0' + d.getHours()).slice(-2) + ':' + ('0' + d.getMinutes()).slice(-2) + ':' + ('0' + d.getSeconds()).slice(-2);
    return '<li class="' + e.level + '"><time>' + ts + '</time><span class="dot"></span><span>' + String(e.msg).replace(/[<>&]/g, '') + '</span></li>';
  }).join('') || '<li class="empty">No events yet.</li>';
  $('evCount').textContent = evs.length ? evs.length + ' events' : '';
}
fetch('api/events').then(function(r){ return r.json(); }).then(addEvents).catch(function(){});

connect();
videoStart();
})();
</script>
</body>
</html>
'''

VERSION = '2.5'
cond = threading.Condition()
S = {
    'seq': 0, 'tele': None, 'tele_t': None, 'src': None, 'udp_t': None,
    'meta': None, 'pi': {}, 'armed': False, 'armed_since': None, 'armed_total': 0.0,
}
EVENTS = deque(maxlen=200)
EV = {'next': 1}
HIST_N = 600  # 120 s at 5 Hz
HIST = {k: deque(maxlen=HIST_N) for k in ('t', 'v', 'a', 'm1', 'm2', 'm3', 'm4', 'alt', 'lq')}
HIST_LAST = {'t': 0.0}
OPTS = {'cells': 3, 'lte_iface': 'usb0', 'data_file': '/var/lib/drone-dashboard/data.json',
        'rec_dir': '/var/lib/drone-dashboard/recordings', 'rec_url': 'rtsp://127.0.0.1:8554/cam',
        'rec_max_min': 90, 'rec_min_free_gb': 1.0, 'bb_dir': '/var/lib/drone-dashboard/blackbox'}

# ---- black box: the last 2 minutes of telemetry at 10 Hz in memory. On any serious problem it is written to the SD
# card at once (in case the power goes next), and 30 s later the data after the problem is added.
BB = deque(maxlen=1200)
BB_LAST = {'t': 0.0}
BB_INC = {'file': None, 'until': 0.0, 'upto': 0.0}

# ---- 4G data usage: bytes counted on the stick's network interface, saved so reboots do not lose them
USAGE = {'since': None, 'total': [0, 0], 'days': {}, 'last': None, 'boot': None, 'session': [0, 0],
         'rate': [0.0, 0.0], 'hist': deque(maxlen=120), 'last_info': None, 'prev_t': None, 'dirty': False, 'saved': 0.0, 'save_err': False, 'loaded': False}


def usage_load():
    USAGE['loaded'] = True
    try:
        with open(OPTS['data_file']) as f:
            d = json.load(f)
        USAGE['since'] = d.get('since')
        USAGE['total'] = [int(d['total'][0]), int(d['total'][1])]
        USAGE['days'] = {k: [int(v[0]), int(v[1])] for k, v in (d.get('days') or {}).items()}
        USAGE['last'] = d.get('last')
        USAGE['boot'] = d.get('boot')
    except Exception:
        pass
    if not USAGE['since']:
        USAGE['since'] = time.strftime('%Y-%m-%d')


def usage_save(now):
    if now - USAGE['saved'] < 30 or not USAGE['dirty']:
        return
    USAGE['saved'] = now
    try:
        d = {'since': USAGE['since'], 'total': USAGE['total'], 'days': USAGE['days'],
             'last': USAGE['last'], 'boot': USAGE['boot']}
        tmp = OPTS['data_file'] + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(d, f)
        os.replace(tmp, OPTS['data_file'])
        USAGE['dirty'] = False
        USAGE['save_err'] = False
    except Exception as exc:
        if not USAGE['save_err']:
            print('data usage: cannot save %s: %s' % (OPTS['data_file'], exc), file=sys.stderr, flush=True)
        USAGE['save_err'] = True


def default_route_iface():
    # the interface that carries internet traffic = lowest-metric default route that is up
    best = None
    for line in (read('/proc/net/route', '') or '').splitlines()[1:]:
        f = line.split()
        if len(f) >= 8 and f[1] == '00000000' and int(f[3], 16) & 2:
            m = int(f[6])
            if best is None or m < best[0]:
                best = (m, f[0])
    return best[1] if best else None


def usage_update(now):
    if not USAGE['loaded']:
        usage_load()
    iface = OPTS['lte_iface']
    rx = read('/sys/class/net/%s/statistics/rx_bytes' % iface)
    tx = read('/sys/class/net/%s/statistics/tx_bytes' % iface)
    if rx is None or tx is None:
        USAGE['rate'] = [0.0, 0.0]
        USAGE['prev_t'] = None
        return
    rx, tx = int(rx), int(tx)
    boot = (read('/proc/sys/kernel/random/boot_id', '') or '').strip()
    last = USAGE['last']
    if last is None:
        d = [0, 0]
    elif boot and boot != USAGE['boot']:
        d = [rx, tx]  # new boot: the counters started from zero
    else:
        d = [rx - last[0] if rx >= last[0] else rx, tx - last[1] if tx >= last[1] else tx]
    USAGE['last'], USAGE['boot'] = [rx, tx], boot
    if d[0] or d[1]:
        day = time.strftime('%Y-%m-%d')
        cur = USAGE['days'].setdefault(day, [0, 0])
        for i in (0, 1):
            cur[i] += d[i]
            USAGE['total'][i] += d[i]
            USAGE['session'][i] += d[i]
        for k in sorted(USAGE['days'])[:-60]:
            del USAGE['days'][k]
        USAGE['dirty'] = True
    if USAGE['prev_t'] is not None and now > USAGE['prev_t']:
        dt = now - USAGE['prev_t']
        for i in (0, 1):
            USAGE['rate'][i] = 0.5 * USAGE['rate'][i] + 0.5 * d[i] / dt
    USAGE['prev_t'] = now
    usage_save(now)


def lte_info():
    day = USAGE['days'].get(time.strftime('%Y-%m-%d'), [0, 0])
    present = os.path.isdir('/sys/class/net/%s' % OPTS['lte_iface'])
    return {'iface': OPTS['lte_iface'], 'present': present, 'active': default_route_iface() == OPTS['lte_iface'],
            'route': default_route_iface(), 'rx_rate': round(USAGE['rate'][0]), 'tx_rate': round(USAGE['rate'][1]),
            'hist': [[round(a), round(b)] for a, b in USAGE['hist']],
            'today': day, 'session': USAGE['session'], 'total': USAGE['total'], 'since': USAGE['since'],
            'saved': not USAGE['save_err']}


def add_event(level, msg):
    with cond:
        EVENTS.append({'id': EV['next'], 'ts': time.time(), 'level': level, 'msg': msg})
        EV['next'] += 1
        cond.notify_all()
    if level == 'bad':
        threading.Thread(target=bb_trigger, args=(msg,), daemon=True).start()


def bb_rows(after):
    with cond:
        return [r for r in BB if r['ts'] > after]


def bb_write(path, rows, mode):
    with open(path, mode) as f:
        for r in rows:
            f.write(json.dumps(r, separators=(',', ':')) + '\n')
        f.flush()
        os.fsync(f.fileno())


def bb_trigger(msg):
    now = time.time()
    try:
        with cond:
            inc = dict(BB_INC)
        if inc['file'] and now < inc['until']:  # already saving one: note the new problem in it
            bb_write(inc['file'], [{'ts': now, 'event': msg}], 'a')
            return
        os.makedirs(OPTS['bb_dir'], exist_ok=True)
        path = os.path.join(OPTS['bb_dir'], time.strftime('blackbox-%Y-%m-%d_%H-%M-%S.jsonl'))
        rows = bb_rows(0)
        head = {'ts': now, 'event': msg, 'pi': S.get('pi'), 'meta': S.get('meta'), 'version': VERSION}
        bb_write(path, [head] + rows, 'w')
        with cond:
            BB_INC.update(file=path, until=now + 30, upto=rows[-1]['ts'] if rows else now)
        add_event('warn', 'Black box saved to the SD card: ' + os.path.basename(path))
    except Exception as exc:
        print('black box:', exc, file=sys.stderr, flush=True)


def bb_loop():
    # adds the data after the problem, then closes the file
    while True:
        time.sleep(1)
        with cond:
            inc = dict(BB_INC)
        if not inc['file']:
            continue
        try:
            rows = bb_rows(inc['upto'])
            if rows:
                bb_write(inc['file'], rows, 'a')
                with cond:
                    BB_INC['upto'] = rows[-1]['ts']
        except Exception as exc:
            print('black box:', exc, file=sys.stderr, flush=True)
        if time.time() >= inc['until']:
            with cond:
                BB_INC['file'] = None


def arm_index():
    meta = S.get('meta') or {}
    names = meta.get('boxnames') or []
    return names.index('ARM') if 'ARM' in names else 0


def mode_on(tele, name):
    names = (S.get('meta') or {}).get('boxnames') or []
    if name not in names:
        return False
    i = names.index(name)
    st = (tele or {}).get('status') or {}
    word = st.get('modes_lo', 0) if i < 32 else st.get('modes_hi', 0)
    return bool((word >> (i % 32)) & 1)


# ---- radio (RC) link: transmitter -> receiver -> FC
# INAV 9.1 facts this relies on:
#  * with rssi_source AUTO and no RSSI wire, 'rssi' is link quality from the receiver protocol
#    (SBUS: share of good frames per 200 ms; drops to 0 after 1 s without frames)
#  * arming flag bit 18 ARMING_DISABLED_RC_LINK = no RX data (only updated while disarmed)
#  * box FAILSAFE is active while the failsafe procedure runs (armed signal loss)
RC_LINK_FLAG = 1 << 18
LQ_WEAK = 70
RC = {'state': 'unknown', 'lq': None, 'seen_lq': False, 'losses': 0, 'last_loss': None,
      'lost_since': None, 'min_lq': None, 'weak': False}


def lq_pct(tele):
    r = (tele or {}).get('rssi')
    return None if r is None else int(round(min(max(r, 0), 1023) * 100 / 1023))


def rc_link_state(tele):
    lq = lq_pct(tele)
    if lq:
        RC['seen_lq'] = True
    st = (tele or {}).get('status') or {}
    rc = (tele or {}).get('rc') or []
    # this receiver, when the transmitter is off, keeps sending frames with a preset:
    # throttle 905 and every other channel 1505. A real throttle stick never goes below ~1000.
    preset = len(rc) >= 4 and 0 < rc[3] < 950
    if mode_on(tele, 'FAILSAFE'):
        return 'failsafe', lq
    if preset:
        return 'lost', 0
    if (st.get('arming') or 0) & RC_LINK_FLAG and not is_armed(tele):
        return 'lost', lq
    if RC['seen_lq'] and lq == 0:
        return 'lost', lq
    if not RC['seen_lq']:
        return 'nolq', lq
    return 'ok', lq


def rc_info(now):
    with cond:
        r = dict(RC)
    return {'state': r['state'], 'lq': r['lq'], 'losses': r['losses'], 'min_lq': r['min_lq'], 'weak': r['weak'],
            'since_loss': round(now - r['last_loss'], 1) if r['last_loss'] else None,
            'lost_for': round(now - r['lost_since'], 1) if r['lost_since'] else None}


def is_armed(tele):
    st = (tele or {}).get('status') or {}
    i = arm_index()
    word = st.get('modes_lo', 0) if i < 32 else st.get('modes_hi', 0)
    return bool((word >> (i % 32)) & 1)


def store_tele(tele, src):
    now = time.monotonic()
    with cond:
        S['tele'] = tele
        S['tele_t'] = now
        S['src'] = src
        S['seq'] += 1
        if now - BB_LAST['t'] >= 0.1:  # black box at 10 Hz
            BB_LAST['t'] = now
            BB.append({'ts': round(time.time(), 2), 'armed': S.get('armed'), 'att': tele.get('att'), 'bat': tele.get('bat'),
                       'motors': tele.get('motors'), 'rc': tele.get('rc'), 'rssi': tele.get('rssi'),
                       'alt': tele.get('alt'), 'status': tele.get('status'), 'imu': tele.get('imu'), 'gps': tele.get('gps')})
        if now - HIST_LAST['t'] >= 0.2:  # history at 5 Hz
            HIST_LAST['t'] = now
            bat = tele.get('bat') or {}
            mot = tele.get('motors') or []
            HIST['t'].append(round(time.time(), 1))
            HIST['v'].append(bat.get('v'))
            HIST['a'].append(bat.get('a'))
            for i in range(4):
                HIST['m%d' % (i + 1)].append(mot[i] if i < len(mot) else None)
            HIST['alt'].append((tele.get('alt') or {}).get('m'))
            HIST['lq'].append(lq_pct(tele))
        cond.notify_all()


# ---------------------------------------------------------------- sources
def udp_listener(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', port))  # loopback only
    while True:
        try:
            data, _ = sock.recvfrom(65535)
            msg = json.loads(data.decode('utf-8', 'replace'))
        except Exception:
            continue
        if msg.get('type') == 'meta':
            with cond:
                S['meta'] = msg
        elif msg.get('type') == 't':
            S['udp_t'] = time.monotonic()
            store_tele(msg, 'reader v2')


NUM = r'(-?\d+(?:\.\d+)?)'
PATS = {
    'roll': re.compile(r'roll\s+' + NUM), 'pitch': re.compile(r'pitch\s+' + NUM),
    'yaw': re.compile(r'yaw\s+' + NUM), 'volt': re.compile(NUM + r'\s*V\b'),
    'amp': re.compile(NUM + r'\s*A\b'), 'mah': re.compile(r'(\d+)\s*mAh'),
    'rssi': re.compile(r'rssi\s+(\d+)'), 'loop': re.compile(r'loop\s+(\d+)\s*us'),
    'modes': re.compile(r'modes\s+0x([0-9a-fA-F]+)'),
}


def parse_line(line):
    if 'roll' not in line or 'pitch' not in line or 'yaw' not in line:
        return None
    v = {}
    for k, rx in PATS.items():
        m = rx.search(line)
        if m:
            v[k] = m.group(1)
    if not all(k in v for k in ('roll', 'pitch', 'yaw', 'volt', 'amp')):
        return None
    modes = int(v.get('modes', '0'), 16)
    return {
        'type': 't', 'att': {'roll': float(v['roll']), 'pitch': float(v['pitch']), 'yaw': int(float(v['yaw'])), 'age': 0},
        'bat': {'v': float(v['volt']), 'a': float(v['amp']), 'mah': int(v.get('mah', 0)), 'src': 'journal', 'age': 0,
                'pct': -1, 'cells': 0, 'state': -1},
        'rssi': int(v.get('rssi', 0)),
        'status': {'cycle': int(v.get('loop', 0)), 'modes_lo': modes, 'modes_hi': 0, 'src': 'journal', 'age': 0},
        'motors': [], 'rc': [], 'rates': {'att': 5},
    }


def journal_reader(cmd):
    backoff = 1.0
    while True:
        try:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
            backoff = 1.0
            for line in proc.stdout:
                udp_t = S.get('udp_t')
                if udp_t is not None and time.monotonic() - udp_t < 2.0:
                    continue  # the fast feed is alive: ignore the journal
                rec = parse_line(line)
                if rec:
                    store_tele(rec, 'journal (5 Hz)')
            proc.wait()
        except Exception as exc:
            print('journal reader:', exc, file=sys.stderr, flush=True)
        time.sleep(backoff)
        backoff = min(backoff * 2, 10.0)


# ---------------------------------------------------------------- Pi health
def read(path, default=None):
    try:
        with open(path) as f:
            return f.read()
    except Exception:
        return default


def pi_health_loop():
    prev = None
    while True:
        h = {}
        t = read('/sys/class/thermal/thermal_zone0/temp')
        h['temp'] = round(int(t) / 1000.0, 1) if t and t.strip().isdigit() else None
        try:
            out = subprocess.run(['vcgencmd', 'get_throttled'], capture_output=True, text=True, timeout=2).stdout
            m = re.search(r'0x([0-9a-fA-F]+)', out)
            h['throttled'] = int(m.group(1), 16) if m else None
        except Exception:
            h['throttled'] = None
        try:
            h['load'] = [round(x, 2) for x in os.getloadavg()]
        except Exception:
            h['load'] = None
        mi = read('/proc/meminfo', '')
        tot = re.search(r'MemTotal:\s+(\d+)', mi)
        av = re.search(r'MemAvailable:\s+(\d+)', mi)
        if tot and av:
            h['mem_used_pct'] = round(100 * (1 - int(av.group(1)) / int(tot.group(1))))
        up = read('/proc/uptime')
        h['uptime'] = int(float(up.split()[0])) if up else None
        st = read('/proc/stat', '')
        if st.startswith('cpu '):
            vals = [int(x) for x in st.split('\n', 1)[0].split()[1:]]
            idle, total = vals[3] + (vals[4] if len(vals) > 4 else 0), sum(vals)
            if prev:
                dt, di = total - prev[0], idle - prev[1]
                h['cpu_pct'] = round(100 * (1 - di / dt)) if dt > 0 else None
            prev = (total, idle)
        nets = []
        wl = read('/proc/net/wireless', '')
        for name in sorted(os.listdir('/sys/class/net')) if os.path.isdir('/sys/class/net') else []:
            if name == 'lo':
                continue
            flags = read('/sys/class/net/%s/flags' % name, '0x0').strip()
            oper = (read('/sys/class/net/%s/operstate' % name, '') or '').strip()
            try:
                is_up = bool(int(flags, 16) & 1) and oper in ('up', 'unknown')
            except ValueError:
                is_up = False
            item = {'name': name, 'up': is_up}
            m = re.search(r'^\s*%s:\s+\S+\s+([\d.]+)\.?\s+(-?[\d.]+)' % re.escape(name), wl, re.M)
            if m:
                item['dbm'] = round(float(m.group(2)))
            nets.append(item)
        h['net'] = nets
        old = S.get('pi') or {}
        with cond:
            S['pi'] = h
        th = h.get('throttled')
        if th is not None and (th & 1) and not ((old.get('throttled') or 0) & 1):
            add_event('bad', 'Pi UNDER-VOLTAGE now: check the BEC / USB-C cable')
        if h.get('temp') and h['temp'] >= 75 and not ((old.get('temp') or 0) >= 75):
            add_event('warn', 'Pi CPU hot: %.0f °C' % h['temp'])
        time.sleep(2)


# ---- video recording: the Pi copies the camera stream (no re-encoding) into an mp4 while you press REC.
# The file is written in .part/ and moved to the recordings folder when you press STOP, so a sync tool
# never picks up a half-written file. Fragmented mp4: still playable if the power is cut.
REC = {'proc': None, 'part': None, 'name': None, 'start': None, 'err': None, 'last': None, 'log': None,
       'info': {'ok': True, 'on': False, 'secs': 0, 'size': 0, 'name': None, 'err': None, 'last': None,
                'pending': [], 'free_gb': None}}
REC_LOCK = threading.RLock()


def rec_tail(path):
    try:
        with open(path, 'rb') as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 400))
            return f.read().decode('utf-8', 'replace').strip().splitlines()[-1][:160]
    except Exception:
        return ''


def rec_finish(reason):
    """Stop ffmpeg (if running), move the finished file to the recordings folder. Call with REC_LOCK held."""
    proc, part, name = REC['proc'], REC['part'], REC['name']
    if not proc:
        return
    if proc.poll() is None:
        try:
            proc.send_signal(signal.SIGINT)  # ffmpeg finishes the file cleanly on SIGINT
            proc.wait(timeout=8)
        except Exception:
            proc.kill()
            proc.wait()
    secs = int(time.monotonic() - REC['start'])
    size = os.path.getsize(part) if part and os.path.exists(part) else 0
    tail = rec_tail(REC['log'])
    REC.update(proc=None, part=None, start=None)
    if size > 4096:
        dest = os.path.join(OPTS['rec_dir'], name)
        os.replace(part, dest)
        REC['last'] = {'name': name, 'size': size, 'secs': secs}
        REC['err'] = None
        add_event('info', 'Recording saved: %s (%.1f MB, %d:%02d) %s' % (name, size / 1e6, secs // 60, secs % 60, reason))
    else:
        if part and os.path.exists(part):
            os.remove(part)
        if any(k in tail for k in ('Connection refused', '404', 'Not Found', 'timed out', 'Server returned')):
            REC['err'] = 'Nothing recorded: the camera stream is not running (check the camera / mediamtx)'
        else:
            REC['err'] = 'Nothing recorded' + (': ' + tail if tail else '. Is the camera working?')
        add_event('warn', REC['err'])


def rec_start():
    with REC_LOCK:
        if REC['proc'] and REC['proc'].poll() is None:
            return True, 'already recording'
        ffmpeg = shutil.which('ffmpeg')
        if not ffmpeg:
            return False, 'ffmpeg is not installed on the Pi (sudo apt install ffmpeg)'
        part_dir = os.path.join(OPTS['rec_dir'], '.part')
        try:
            os.makedirs(part_dir, exist_ok=True)
            free = shutil.disk_usage(OPTS['rec_dir']).free / 1e9
        except Exception as exc:
            return False, 'cannot use %s: %s' % (OPTS['rec_dir'], exc)
        if free < OPTS['rec_min_free_gb']:
            return False, 'SD card almost full (%.1f GB free)' % free
        name = time.strftime('flight-%Y-%m-%d_%H-%M-%S.mp4')
        part = os.path.join(part_dir, name)
        log = os.path.join(part_dir, 'ffmpeg.log')
        cmd = [ffmpeg, '-hide_banner', '-loglevel', 'warning', '-rtsp_transport', 'tcp', '-i', OPTS['rec_url'],
               '-map', '0:v:0', '-c', 'copy', '-an',
               '-movflags', '+frag_keyframe+empty_moov+default_base_moof', '-f', 'mp4', '-y', part]
        with open(log, 'wb') as lf:
            proc = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=lf, stderr=lf)
        REC.update(proc=proc, part=part, name=name, start=time.monotonic(), err=None, log=log)
        add_event('info', 'Recording started: ' + name)
        return True, 'started'


def rec_stop():
    with REC_LOCK:
        if not REC['proc']:
            return True, 'not recording'
        rec_finish('(stopped)')
        return True, 'stopped'


def rec_recover():
    """After a crash or restart: move any file left in .part/ to the recordings folder."""
    part_dir = os.path.join(OPTS['rec_dir'], '.part')
    try:
        for f in os.listdir(part_dir):
            if f.endswith('.mp4'):
                src = os.path.join(part_dir, f)
                if os.path.getsize(src) > 4096:
                    os.replace(src, os.path.join(OPTS['rec_dir'], f[:-4] + '-recovered.mp4'))
                else:
                    os.remove(src)
    except Exception:
        pass


def rec_poll():
    """1 Hz: notice ffmpeg ending, enforce the time and space limits, refresh the numbers the page shows."""
    with REC_LOCK:
        proc = REC['proc']
        info = REC['info']
        try:
            free = shutil.disk_usage(OPTS['rec_dir'] if os.path.isdir(OPTS['rec_dir']) else '/').free / 1e9
        except Exception:
            free = None
        if proc:
            secs = time.monotonic() - REC['start']
            if proc.poll() is not None:
                rec_finish('(recording ended)')
            elif secs > OPTS['rec_max_min'] * 60:
                rec_finish('(time limit %d min)' % OPTS['rec_max_min'])
            elif free is not None and free < OPTS['rec_min_free_gb']:
                rec_finish('(SD card almost full)')
        pending = []
        try:
            for f in sorted(os.listdir(OPTS['rec_dir'])):
                if f.endswith('.mp4'):
                    pending.append({'name': f, 'size': os.path.getsize(os.path.join(OPTS['rec_dir'], f))})
        except Exception:
            pass
        on = bool(REC['proc'])
        info.update({'ok': shutil.which('ffmpeg') is not None, 'on': on,
                     'secs': int(time.monotonic() - REC['start']) if on else 0,
                     'size': os.path.getsize(REC['part']) if on and os.path.exists(REC['part']) else 0,
                     'name': REC['name'] if on else None, 'err': REC['err'], 'last': REC['last'],
                     'pending': pending, 'free_gb': round(free, 1) if free is not None else None})


def usage_loop():
    # 1 Hz: count bytes on the 4G interface, keep 2 minutes of speed history for the live graph
    while True:
        try:
            rec_poll()
            usage_update(time.monotonic())
            USAGE['hist'].append((USAGE['rate'][1], USAGE['rate'][0]))
            info = lte_info()
            with cond:
                USAGE['last_info'] = info
        except Exception as exc:
            print('data usage:', exc, file=sys.stderr, flush=True)
        time.sleep(1.0)


# ---------------------------------------------------------------- events
def monitor_loop():
    link_ok = None
    bat_level = 0  # 0 ok, 1 warn, 2 crit (per arm cycle)
    low_since = None
    weak_since = None
    while True:
        time.sleep(0.2)
        with cond:
            tele, t = S['tele'], S['tele_t']
        now = time.monotonic()
        alive = t is not None and now - t < 1.5
        if link_ok is None:
            if alive:
                add_event('info', 'Telemetry connected (%s)' % S.get('src'))
                link_ok = True
        elif alive != link_ok:
            add_event('info' if alive else 'bad', 'Telemetry restored' if alive else 'Telemetry LOST (no data for 1.5 s)')
            link_ok = alive
        if not alive or not tele:
            with cond:
                RC['state'] = 'unknown'
            continue
        armed = is_armed(tele)
        if armed != S['armed']:
            with cond:
                S['armed'] = armed
                if armed:
                    S['armed_since'] = now
                    bat_level = 0
                    RC['min_lq'] = None
                else:
                    dur = now - (S['armed_since'] or now)
                    S['armed_total'] += dur
                    S['armed_since'] = None
            if armed:
                add_event('warn', 'ARMED')
            else:
                add_event('info', 'Disarmed after %d:%02d' % (int(dur) // 60, int(dur) % 60))
        state, lq = rc_link_state(tele)
        lost = state in ('lost', 'failsafe')
        with cond:
            prev = RC['state']
            RC['state'], RC['lq'] = state, lq
            if lq is not None and state == 'ok':
                RC['min_lq'] = lq if RC['min_lq'] is None else min(RC['min_lq'], lq)
        if lost and prev not in ('lost', 'failsafe'):
            with cond:
                RC['losses'] += 1
                RC['last_loss'] = RC['lost_since'] = now
            add_event('bad', 'RADIO LINK LOST: receiver is not hearing the transmitter' +
                      (' (INAV failsafe running)' if state == 'failsafe' else ''))
        elif not lost and prev in ('lost', 'failsafe'):
            dur = now - (RC['lost_since'] or now)
            with cond:
                RC['lost_since'] = None
            add_event('info', 'Radio link back after %.1f s' % dur)
        if state == 'ok' and lq is not None and lq < LQ_WEAK:
            weak_since = weak_since or now
            if now - weak_since >= 1.0 and not RC['weak']:
                RC['weak'] = True
                add_event('warn', 'Radio signal weak: %d%% of frames arriving. Turn back.' % lq)
        else:
            weak_since = None
            if RC['weak'] and (state != 'ok' or (lq or 0) >= 85):
                RC['weak'] = False
        if state == 'failsafe' and prev == 'lost':
            add_event('bad', 'INAV failsafe running')
        bat = tele.get('bat') or {}
        v = bat.get('v') or 0
        cells = bat.get('cells') or OPTS['cells']
        if v > 1 and cells:
            per = v / cells
            level = 2 if per < 3.3 else (1 if per < 3.5 else 0)
            if level > bat_level:
                low_since = low_since or now
                if now - low_since >= 2.0:  # sustained, not a throttle punch
                    bat_level = level
                    add_event('bad' if level == 2 else 'warn',
                              ('Battery CRITICAL' if level == 2 else 'Battery low') + ': %.2f V (%.2f V/cell)' % (v, per))
            else:
                low_since = None


# ---------------------------------------------------------------- HTTP
def flight_info(now):
    with cond:
        armed, since, total = S['armed'], S['armed_since'], S['armed_total']
    cur = (now - since) if (armed and since) else 0.0
    return {'armed': armed, 'armed_for': round(cur, 1), 'total': round(total + cur, 1)}


def build_msg(include_slow, last_ev):
    now = time.monotonic()
    with cond:
        tele, t, src, seq = S['tele'], S['tele_t'], S['src'], S['seq']
        new_ev = [e for e in EVENTS if e['id'] > last_ev]
    msg = {'seq': seq, 'src': src, 'age': round(now - t, 2) if t else None, 'tele': tele,
           'flight': flight_info(now), 'rc': rc_info(now), 'server_time': time.time(),
           'lte': USAGE.get('last_info'), 'rec': REC['info']}
    if include_slow:
        msg['pi'] = S.get('pi')
        msg['meta'] = S.get('meta')
        msg['ver'] = VERSION
    if new_ev:
        msg['events'] = new_ev
    return msg, (new_ev[-1]['id'] if new_ev else last_ev)


class Handler(BaseHTTPRequestHandler):
    server_version = 'drone-dashboard/' + VERSION
    protocol_version = 'HTTP/1.1'

    def log_message(self, *a):
        pass

    def _head(self, code, ctype, length=None):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.send_header('Content-Security-Policy',
                         "default-src 'self'; style-src 'self' 'unsafe-inline'; script-src 'self' 'unsafe-inline'; "
                         "img-src 'self' data:; media-src 'self' blob:; connect-src 'self' http://*:8889 https://*:8889; frame-src https://*:8443")
        if length is not None:
            self.send_header('Content-Length', str(length))

    def _json(self, obj):
        body = json.dumps(obj, separators=(',', ':')).encode()
        self._head(200, 'application/json', len(body))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        u = urlparse(self.path)
        path, q = u.path, parse_qs(u.query)
        if path in ('/', '/index.html'):
            body = INDEX_HTML.encode('utf-8')
            self._head(200, 'text/html; charset=utf-8', len(body))
            self.end_headers()
            self.wfile.write(body)
        elif path == '/api/history':
            with cond:
                self._json({k: list(v) for k, v in HIST.items()})
        elif path == '/api/rec':
            self._json(REC['info'])
        elif path.startswith('/rec/'):
            name = path[5:]
            full = os.path.join(OPTS['rec_dir'], name)
            if not re.fullmatch(r'[A-Za-z0-9._-]+\.mp4', name) or not os.path.isfile(full):
                body = b'not found\n'
                self._head(404, 'text/plain', len(body))
                self.end_headers()
                self.wfile.write(body)
                return
            self._head(200, 'video/mp4', os.path.getsize(full))
            self.send_header('Content-Disposition', 'attachment; filename="%s"' % name)
            self.end_headers()
            try:
                with open(full, 'rb') as f:
                    while True:
                        chunk = f.read(262144)
                        if not chunk:
                            break
                        self.wfile.write(chunk)
            except (BrokenPipeError, ConnectionResetError, OSError):
                return
        elif path == '/api/events':
            with cond:
                self._json(list(EVENTS))
        elif path == '/api/state':
            self._json(build_msg(True, 10 ** 9)[0])
        elif path == '/healthz':
            self._head(200, 'text/plain', 3)
            self.end_headers()
            self.wfile.write(b'ok\n')
        elif path == '/events':
            try:
                hz = max(1.0, min(50.0, float(q.get('hz', ['25'])[0])))
            except ValueError:
                hz = 25.0
            period = 1.0 / hz
            self._head(200, 'text/event-stream')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            seen, last_ev, last_slow = -1, 0, 0.0
            try:
                while True:
                    t0 = time.monotonic()
                    with cond:
                        cond.wait_for(lambda: S['seq'] != seen or EV['next'] - 1 > last_ev, timeout=1.0)
                    slow = time.monotonic() - last_slow >= 1.0
                    msg, last_ev = build_msg(slow, last_ev)
                    if slow:
                        last_slow = time.monotonic()
                    seen = msg['seq']
                    self.wfile.write(('data: %s\n\n' % json.dumps(msg, separators=(',', ':'))).encode())
                    self.wfile.flush()
                    rest = period - (time.monotonic() - t0)
                    if rest > 0:
                        time.sleep(rest)
            except (BrokenPipeError, ConnectionResetError, OSError):
                return
        else:
            body = b'not found\n'
            self._head(404, 'text/plain', len(body))
            self.end_headers()
            self.wfile.write(body)

    def _refuse(self, body_read=False):
        n = int(self.headers.get('Content-Length') or 0)
        if n and not body_read:
            self.rfile.read(min(n, 65536))
        self._head(405, 'text/plain', 27)
        self.send_header('Allow', 'GET, POST')
        self.end_headers()
        self.wfile.write(b'read-only except recording\n')
    do_PUT = do_DELETE = do_PATCH = _refuse

    def do_POST(self):
        # only the two recording buttons. A web page on another site cannot call this: the custom header
        # forces a CORS preflight that this server never answers, and the Origin must be this dashboard.
        path = urlparse(self.path).path
        n = int(self.headers.get('Content-Length') or 0)
        if n:
            self.rfile.read(min(n, 65536))
        origin = self.headers.get('Origin')
        ok_origin = origin is None or urlparse(origin).netloc == self.headers.get('Host')
        if (path not in ('/api/rec/start', '/api/rec/stop') or not ok_origin
                or self.headers.get('X-Drone-Rec') != '1'
                or not (self.headers.get('Content-Type') or '').startswith('application/json')):
            return self._refuse(body_read=True)
        ok, msg = rec_start() if path.endswith('start') else rec_stop()
        rec_poll()
        self._json({'ok': ok, 'msg': msg, 'rec': REC['info']})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--udp-port', type=int, default=14650)
    ap.add_argument('--cells', type=int, default=3, help='cell count if the FC does not report it')
    ap.add_argument('--lte-iface', default='usb0', help='network interface of the 4G stick (for the data counter)')
    ap.add_argument('--data-file', default=OPTS['data_file'], help='where the 4G data totals are saved')
    ap.add_argument('--rec-dir', default=OPTS['rec_dir'], help='where finished recordings wait to be sent to the laptop')
    ap.add_argument('--rec-url', default=OPTS['rec_url'], help='camera stream the recorder reads (MediaMTX RTSP)')
    ap.add_argument('--rec-max-min', type=int, default=OPTS['rec_max_min'], help='stop a recording after this many minutes')
    ap.add_argument('--bb-dir', default=OPTS['bb_dir'], help='where black-box files are saved when something goes wrong')
    ap.add_argument('--journal-cmd', default='journalctl -fu drone-telemetry -n 1 -o cat --no-pager',
                    help="fallback source (old reader); 'off' to disable")
    args = ap.parse_args()
    OPTS['cells'] = args.cells
    OPTS['lte_iface'], OPTS['data_file'] = args.lte_iface, args.data_file
    OPTS['rec_dir'], OPTS['rec_url'], OPTS['rec_max_min'] = args.rec_dir, args.rec_url, args.rec_max_min
    OPTS['bb_dir'] = args.bb_dir
    rec_recover()
    threading.Thread(target=udp_listener, args=(args.udp_port,), daemon=True).start()
    if args.journal_cmd != 'off':
        threading.Thread(target=journal_reader, args=(shlex.split(args.journal_cmd),), daemon=True).start()
    threading.Thread(target=pi_health_loop, daemon=True).start()
    threading.Thread(target=usage_loop, daemon=True).start()
    threading.Thread(target=bb_loop, daemon=True).start()
    threading.Thread(target=monitor_loop, daemon=True).start()
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    srv.daemon_threads = True
    print('drone dashboard %s on http://%s:%d  (fast feed udp 127.0.0.1:%d)' % (VERSION, args.host, args.port, args.udp_port), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
