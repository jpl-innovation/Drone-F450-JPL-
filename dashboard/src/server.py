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

INDEX_HTML = r'''__INDEX_HTML__'''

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
