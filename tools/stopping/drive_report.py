#!/usr/bin/env python3
"""Per-drive stopping report: run it after each route sync. Idempotent; no device access, no live readers.

  .venv/bin/python tools/stopping/drive_report.py                     # every new local route with rlogs
  .venv/bin/python tools/stopping/drive_report.py --routes 00002232,00002235 [--rebuild]

Stage A scans each rlog segment once into compact series (cached under WORK/scan). Stage B finds the engaged stops
(the cycle-1003 census rule behind the NEW/history case groups) and holds (engaged standstill >= 1 s), computes the stop
metrics on the LOGGED columns, replays every stop/hold span exactly (drive_replay.py: LongControl + service + sender on
the logged inputs, controller code pinned to the drive's commit) for the fidelity check and for every trial flag in
TRIALS (flag on vs off), and lists the trial events and the trial's revert rules. Output: REPORTS/<route>.md and .json,
one summary line per drive in REPORTS/INDEX.md. Repo docs are not written; the host copies the summary into the worklog.
Hook after a sync (printed by --hook):
  .venv/bin/python tools/route_sync/refresh_routes.py --include-rlog && .venv/bin/python tools/stopping/drive_report.py
"""
import argparse
import datetime as dt
import glob
import hashlib
import inspect
import json
import os
import sys
import time
from collections import defaultdict
from multiprocessing import get_context
from pathlib import Path

import numpy as np

if __package__ in (None, ''):
  sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from openpilot.tools.stopping import drive_replay as DR  # (no openpilot controls import at module level)
from openpilot.tools.stopping.sim import gates as SG

WORK = DR.WORK
REPORTS = Path(os.environ.get('DRIVE_REPORT_OUT', Path.home() / '.route_sync/reports/drives'))
PROCESSES = 2                 # Mac memory budget: at most 2 workers per agent
LCS = {'off': 0, 'pid': 1, 'stopping': 2, 'starting': 3}
PHASES = ('INACTIVE', 'APPROACH_GLIDE', 'PRE_STOP_EASE', 'RAMP_TO_HOLD', 'HOLD', 'RELEASE')   # stopping_service.Phase order
HOLD_PHASES = ('RAMP_TO_HOLD', 'HOLD')
G = 9.81
FIDELITY_SKIP_S = 1.0         # replay warm-up excluded from the fidelity check (frame 0 has no previous output)
# the defect bundle's flags (one trial; cycle_20261009/PLAN.md sections 28-32)
BUNDLE = dict(C2='RELEASE_GO_EVIDENCE_KEEP', C3='OWNED_STARTING_TRANSIT', C4='SERVICE_HOLD_ENTERS_STOPPING', SR='STOPREQ_SETTLED_SET',
              C6='HOLD_DEPARTURE_RELEASE')
# trial flag (a bundle: its name and flags) -> reference commit (first car build with the flag) for the counterfactual on drives without it
TRIALS = {'RELEASE_END_STOPPED_LEAD_REHOLD': dict(name='E3', ref='2e39594627', doc='cycle_20261003/PLAN.md sections 56-61'),
          'SANTA_FE_STOP_LINE': dict(name='LINE', ref='56e1512892', doc='cycle_20261003/PLAN.md sections 72-79, eb4 per-drive rule ' +
                                     'with the eb5 corrections and LFL_CODE_REVIEW_astra.md'),
          'C2_C3_C4_SR_C6': dict(name='BUNDLE', ref='1fec042456', flags=tuple(BUNDLE.values()),
                                 doc='cycle_20261009/PLAN.md sections 28-32, per-drive rules section 31'),
          'DELIVERED_LANDING': dict(name='LAND', ref=None, doc='cyc_1013/landing/PROPOSAL.md section 5 (logged landings; no replay)'),
          'GAP_AWARE_TERMINAL': dict(name='GAT', ref='4a7e008d5b', doc='cycle_20261009/PLAN.md sections 56-57 and 62 (plunge rule), ' +
                                       '~/.route_sync/work/cyc_1013/rest/PROPOSAL.md'),
          'ENTRY_COMFORT_CAP': dict(name='ENTRY', ref='337af0b577', doc='~/.route_sync/work/cyc_1013/entry/PROPOSAL_v2.md (TRIALS)'),
          'LANDING_LEAD_TOLERANCE': dict(name='CAPT', ref='9d78064f1e', doc='~/.route_sync/work/cyc_1016/capture/PROPOSAL.md (TRIALS)'),
          'LAUNCH_FOLLOW': dict(name='LAUNCH', ref='64b4fd9d53', doc='~/.route_sync/work/cyc_1017/launchc/REPORT.md (TRIALS)'),
          'FAST_RELEASE_TO_LANES': dict(name='REL', ref='85480ed5cb', doc='~/.route_sync/work/cyc_1018/release/PROPOSAL.md (A, TRIALS)'),
          'STARTING_BLIP_GUARD': dict(name='BLIP', ref='85480ed5cb', doc='~/.route_sync/work/cyc_1018/release/PROPOSAL.md (B, TRIALS)'),
          'RADARD_NEAREST_RETURN': dict(name='NEAR', ref='41c134920c', doc='~/.route_sync/work/cyc_1129/build/REPORT.md (NEAR trial rules)')}
# LAND per-drive rules (cyc_1013/landing/PROPOSAL.md section 5): golden = swing <= 0.675 (the engaged p5 of 86 lead stops 2226..228f); KEEP needs
# >= 30 % golden among the eased stops (from 3 eased stops on, all measured), no stall, no roll after the stop, no rest or min gap below
# 3.0 m on any lead stop; eased = the command rose >= 0.02 above its value at 0.45 m/s (above A_FLOOR when the creep guard held it,
# above -0.70 while an arrival release still runs)
# WS TRIALFIX (J_LAND 1.2, car-first: the sim's brake-off plant cannot judge the ease timing): KEEP is judged from 6 eased stops (per drive;
# the orchestrator sums the per-stop rows across drives); a stall-guard re-grab (the command deepens after the ease while aEgo is shallower
# than A_LAND_STALL and v > V_LAND_STALL) is LOOK, and >= 2 of them deeper than 0.20 in one drive REVERT
LAND = dict(golden=0.675, keep=0.30, keep_n=6, ease=0.02, floor=-0.50, guard=-0.60, hold=-0.70, v_land=0.45, stall=0.05, roll=0.05, rest=3.0, creep_q=100,
            slow_s=1.5, regrab=0.15, stall_a=-0.20, stall_v=0.05, stall_regrab=0.20, stall_regrab_n=2,
            pulse_scale=0.5)   # pulse_scale: the WHL_PUL_* DBC factor (kcs1_reps.PULSE_SCALE; 8-bit raw counter)
ATTN = dict(rest_lo=3.5, rest_hi=6.0, a_stop=-0.6, bite=-0.10, deep300=-0.60, deep1000=-0.60)


# ==== stage A: one pass per rlog segment ===================================================================================
def scan_segment(seg):
  """Compact series of one segment, times route-relative (s from the route's initData). Cached; returns (seg, status)."""
  out = WORK / 'scan' / f'{seg}.npz'
  if out.exists():
    return seg, 'cached'
  from openpilot.tools.stopping.review.triage_one import read_events
  from openpilot.tools.stopping.review import kcs1_reps
  path = DR.RD / seg / 'rlog.zst'
  rows = defaultdict(list)
  logs, gat, bms = [], [], set()
  origin, commit, dirty, err = None, None, None, None
  try:
    for ev in read_events(str(path)):
      w = ev.which()
      if origin is None:
        origin = ev.logMonoTime   # every rlog starts with the route's initData
      t = (ev.logMonoTime - origin) * 1e-9
      if w == 'carState':
        c = ev.carState
        rows['cs'].append((t, c.vEgo, c.aEgo, c.standstill, c.gasPressed, c.brakePressed, c.vEgoRaw))
      elif w == 'carControl':
        c = ev.carControl
        o = list(c.orientationNED)
        rows['cc'].append((t, c.enabled, c.longActive, c.actuators.accel, o[1] if len(o) == 3 else np.nan))
      elif w == 'carOutput':
        rows['co'].append((t, ev.carOutput.actuatorsOutput.accel))
      elif w == 'controlsState':
        rows['ctl'].append((t, LCS.get(str(ev.controlsState.longControlState), -1)))
      elif w == 'longitudinalPlan':
        p = ev.longitudinalPlan
        rows['lp'].append((t, p.aTarget, p.shouldStop, p.distanceToStopTarget, p.distanceToStopTargetModel, p.hasLead))
      elif w == 'radarState':
        a, b = ev.radarState.leadOne, ev.radarState.leadTwo
        rows['rs'].append((t, a.status, a.dRel, a.vLead, a.aLeadK, a.radarTrackId, a.radar, b.status, b.dRel, b.vLead))
      elif w == 'selfdriveState':
        rows['sds'].append((t, ev.selfdriveState.enabled, ev.selfdriveState.experimentalMode))
      elif w == 'frogpilotPlan':
        rows['fpp'].append((t, ev.frogpilotPlan.experimentalMode, ev.frogpilotPlan.increasedStoppedDistance))
      elif w == 'logMessage':
        m = ev.logMessage
        if 'stopping_service' in m and 'phase_change' in m:
          try:
            d = json.loads(m)['msg']
            logs.append((round(t, 3), d.get('phase'), d.get('prev_phase')))
          except (ValueError, KeyError, TypeError, AttributeError):
            pass
        elif 'gap_aware line=' in m:   # the GAP_AWARE_TERMINAL guard arm and the latch line that set it
          gat.append((round(t, 3), m.split('gap_aware line=', 1)[1].split('"', 1)[0].strip()))
      elif w in ('userBookmark', 'bookmarkButton'):
        bms.add(round(t, 2))
      elif w == 'initData' and commit is None:
        commit, dirty = ev.initData.gitCommit, bool(ev.initData.dirty)
  except Exception as exc:  # a truncated/corrupt rlog keeps what was read; reported per segment
    err = f'{type(exc).__name__}: {exc}'
  qlog = DR.RD / seg / 'qlog.zst'
  if qlog.is_file():   # bookmarks also from the qlog (as the census: qlog_bm.json)
    try:
      first = None
      for ev in read_events(str(qlog)):
        first = first or ev.logMonoTime
        if ev.which() in ('userBookmark', 'bookmarkButton'):
          bms.add(round((ev.logMonoTime - first) * 1e-9, 2))
    except Exception:  # bookmarks are best effort from a truncated qlog
      pass
  arrays = {}
  if origin is not None:
    try:
      streams, _ = kcs1_reps.read_route([str(path)])
      o = origin * 1e-9
      for name, cols in (('imu', ('x', 'y', 'z')), ('gyro', ('x', 'y', 'z')), ('calib', ('roll', 'pitch', 'yaw')),
                         ('scc12', ('aReqValue', 'StopReq', 'ACCMode')), ('whl', ('mean',)), ('esp12', ('LONG_ACCEL',)),
                         ('pul', ('WHL_PUL_FL', 'WHL_PUL_FR', 'WHL_PUL_RL', 'WHL_PUL_RR')), ('car', ('acc_fault',))):
        s = streams[name]
        arrays[name] = np.column_stack([s['t'] - o] + [np.asarray(s[c], dtype=float) for c in cols]) if len(s['t']) else \
          np.zeros((0, len(cols) + 1))
    except Exception as exc:  # CAN/IMU streams missing: metrics that need them become None
      err = (err or '') + f' kcs1_reps: {type(exc).__name__}: {exc}'
  width = dict(cs=7, cc=5, co=2, ctl=2, lp=6, rs=10, sds=3, fpp=3)
  for k, n in width.items():
    arrays[k] = np.array(rows[k], dtype=np.float64).reshape(-1, n)
  out.parent.mkdir(parents=True, exist_ok=True)
  tmp = out.with_name(out.name + f'.tmp{os.getpid()}.npz')
  np.savez_compressed(tmp, **arrays)
  meta = dict(seg=seg, commit=commit, dirty=dirty, logs=logs, gat=gat, bookmarks=sorted(bms), error=err)
  out.with_suffix('.json').write_text(json.dumps(meta))
  os.replace(tmp, out)
  return seg, f"cs={len(rows['cs'])} err={err}"


def route_segments(route):
  segs = [os.path.basename(os.path.dirname(p)) for p in glob.glob(str(DR.RD / f'{route}--*' / 'rlog.zst'))]
  return sorted(segs, key=lambda s: int(s.rsplit('--', 1)[1]))


def load_route(route):
  """Concatenated stage-A series of a route (sorted by time) + meta (commits, phase-change logs, bookmarks)."""
  parts, metas = defaultdict(list), []
  for seg in route_segments(route):
    p = WORK / 'scan' / f'{seg}.npz'
    if not p.exists():
      continue
    d = np.load(p)
    for k in d.files:
      parts[k].append(d[k])
    m = json.loads(p.with_suffix('.json').read_text())
    m['t0'] = float(d['cs'][0, 0]) if len(d['cs']) else None
    metas.append(m)
  R = {}
  for k, v in parts.items():
    a = np.concatenate(v)
    R[k] = a[np.argsort(a[:, 0], kind='stable')] if len(a) else a
  R['logs'] = sorted(((t, ph, prev) for m in metas for t, ph, prev in m['logs']), key=lambda x: x[0])
  # GAT arm lines; None when a segment was scanned before they were read (its cache predates them)
  R['gat'] = sorted((tuple(x) for m in metas for x in m['gat']), key=lambda x: x[0]) if all('gat' in m for m in metas) else None
  bms = sorted({b for m in metas for b in m['bookmarks']})
  R['bookmarks'] = [b for i, b in enumerate(bms) if i == 0 or b - bms[i - 1] > 0.1]   # rlog + qlog copies of one press
  R['commits'] = sorted({m['commit'] for m in metas if m['commit']})
  R['dirty'] = any(m.get('dirty') for m in metas)
  R['errors'] = [(m['seg'], m['error']) for m in metas if m['error']]
  R['segments'] = [m['seg'] for m in metas]
  return R


# ==== helpers ===============================================================================================================
def at(arr, t, col):
  """Value of col in the latest row at or before t (nan if none); t may be an array."""
  if not len(arr):
    return np.full(np.shape(t), np.nan) if np.ndim(t) else np.nan
  i = np.searchsorted(arr[:, 0], t, side='right') - 1
  v = arr[np.clip(i, 0, len(arr) - 1), col]
  return np.where(i >= 0, v, np.nan) if np.ndim(t) else (float(v) if i >= 0 else np.nan)


def rng(arr, a, b):
  return np.searchsorted(arr[:, 0], a, side='left'), np.searchsorted(arr[:, 0], b, side='right')


def runs(mask):
  """[(i0, i1)) runs of True."""
  d = np.diff(np.r_[0, np.asarray(mask, dtype=np.int8), 0])
  return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1), strict=True))


def deepening(t, a, lo, hi, win):
  """Largest drop of a over win s inside [lo, hi] (<= 0): min a[k] - a[j], j the first sample within win before k, only pairs
  spanning win within one frame (the median sample interval; as terminal_smoothness.felt_pair), nan skipped. None without a pair."""
  ok = np.isfinite(a) & (t >= lo) & (t <= hi)
  t, a = t[ok], a[ok]
  if len(t) < 2:
    return None
  j = np.searchsorted(t, t - win, side='left')
  pair = t - t[j] >= win - float(np.median(np.diff(t)))
  return min(float(np.min(a[pair] - a[j[pair]])), 0.0) if pair.any() else None


def imu_deep(R, lo, hi):
  """(deep300, deep1000): the largest 0.3 s / 1.0 s deepening of the IMU body accel (0.1 s trailing mean) in [lo, hi]; None where not
  measured."""
  if lo is None or not all(len(R.get(k, [])) for k in ('imu', 'calib')):
    return None, None
  sel = (R['imu'][:, 0] >= lo - 0.5) & (R['imu'][:, 0] <= hi)
  bt, bl = body_accel(dict(R, imu=R['imu'][sel]), lo)
  m01 = trailing_mean(bt, bl, 0.1, min_n=5)
  out = (deepening(bt, m01, lo, hi, win) for win in (0.3, 1.0))
  return tuple(None if d is None else round(d, 2) for d in out)


def trailing_mean(t, x, win, min_n=1):
  c = np.concatenate(([0.0], np.cumsum(x)))
  j = np.searchsorted(t, t - win, side='right')
  n = np.arange(1, len(t) + 1) - j
  out = (c[1:] - c[j]) / np.maximum(n, 1)
  out[n < min_n] = np.nan
  return out


def phase_at(logs, t):
  """Logged service phase (phase_change logs) at route time t."""
  ph = 'INACTIVE'
  for tl, p, _ in logs:
    if tl > t:
      break
    ph = p
  return ph


def zigzag(t, s, h):
  """rharness.zigzag: turning points of s with hysteresis h: [(t, value, 'peak'|'valley')]."""
  pts, ext_i, direction = [], 0, 0
  for k in range(1, len(s)):
    if direction >= 0 and s[k] > s[ext_i]:
      ext_i = k
      if direction == 0 and s[k] - s[0] >= h:
        direction = 1
    elif direction <= 0 and s[k] < s[ext_i]:
      ext_i = k
      if direction == 0 and s[0] - s[k] >= h:
        direction = -1
    if direction == 1 and s[ext_i] - s[k] >= h:
      pts.append((float(t[ext_i]), float(s[ext_i]), 'peak'))
      direction, ext_i = -1, k
    elif direction == -1 and s[k] - s[ext_i] >= h:
      pts.append((float(t[ext_i]), float(s[ext_i]), 'valley'))
      direction, ext_i = 1, k
  return pts


def zig_pumps(t, s, h=0.08):
  """eb2 an.zig_pumps: strict pump count (dip -> bite -> release: a peak preceded by a turning point) and max amplitude.
  s is the deceleration (-accel), so a peak is a bite."""
  if len(t) < 3:
    return 0, 0.0
  z = zigzag(t, s, h)
  n, amp = 0, 0.0
  for i, p in enumerate(z):
    if p[2] != 'peak' or i == 0:
      continue
    kp = int(np.searchsorted(t, p[0]))
    rise = p[1] - z[i - 1][1]
    drop = p[1] - (z[i + 1][1] if i + 1 < len(z) else float(np.min(s[kp:])))
    n += 1
    amp = max(amp, min(rise, drop))
  return n, amp


# ==== stops and holds ======================================================================================================
def engaged_stops(R, interrupted=False):
  """cycle-1003 census rule (history/census.py): a wheel stop (vEgo < 0.05 after >= 1.0) or a rolling stop (dip below
  0.5 and relaunch to >= 1.0 without a wheel stop), longActive through the last 4 s (>= 100 frames), planner present.
  interrupted: instead the stops this rule leaves out because the last 4 s were not all longActive although the approach (the 30 s
  before the stop) was engaged: a driver-rescued approach. Not in the stop table; the trials replay them."""
  cs, cc, lp = R['cs'], R['cc'], R['lp']
  if len(cs) < 2 or len(cc) < 100 or len(lp) < 5:
    return []
  t, v = cs[:, 0], cs[:, 1]
  cands, armed, low = [], False, None
  for i in range(1, len(v)):
    if v[i] >= 1.0:
      if low is not None:
        cands.append((low, 'rolling'))
      low, armed = None, True
    if armed and v[i] < 0.5 and (low is None or v[i] < v[low]):
      low = i
    if armed and v[i] < 0.05 and v[i - 1] >= 0.05:
      cands.append((i, 'stop'))
      armed, low = False, None
  out = []
  for i, kind in sorted(cands):
    ts = float(t[i])
    j0, j1 = rng(cc, ts - 4.0, ts)
    if (j1 - j0 < 100 or not np.all(cc[j0:j1, 2] > 0)) != interrupted:
      continue
    a0, a1 = rng(cc, ts - LR['approach_s'], ts)
    if interrupted and not np.any(cc[a0:a1, 2] > 0):
      continue
    k0, k1 = rng(cs, ts - 15.0, ts)
    vseg = cs[k0:k1 + 1, 1]
    hi = np.flatnonzero(vseg >= 0.10)
    tws = float(cs[k0 + hi[-1] + 1, 0]) if len(hi) and k0 + hi[-1] + 1 < len(cs) else ts
    if kind == 'rolling':
      tws = ts
    p0, p1 = rng(lp, tws - 15.0, tws + 0.01)
    if p1 - p0 < 5:
      continue
    g0, g1 = rng(cs, ts - 4.0, ts)
    out.append(dict(kind=kind, t_stop=round(ts, 2), t_ws=round(tws, 2), gas4=bool(np.any(cs[g0:g1, 4] > 0)),
                    brake4=bool(np.any(cs[g0:g1, 5] > 0))))
  return out


def holds(R):
  """cycle-1004 hold census rule (census/holds.py): maximal run with vEgo < 0.10 and longActive, >= 1.0 s."""
  cs, cc = R['cs'], R['cc']
  if len(cs) < 100 or len(cc) < 100:
    return []
  t = cs[:, 0]
  la = at(cc, t, 2) > 0.5
  stopped = cs[:, 1] < 0.10
  out = []
  for i0, i1 in runs(stopped & la):
    if t[i1 - 1] - t[i0] < 1.0:
      continue
    k = max(i0 - 1, 0)
    began = 'engaged_stop' if (la[k] and not stopped[k]) else ('engage_at_standstill' if not la[k] else 'other')
    out.append(dict(t_start=round(float(t[i0]), 2), t_end=round(float(t[i1 - 1]), 2), began=began,
                    end='log_end' if i1 >= len(t) else ('ego_moved' if la[min(i1, len(t) - 1)] else 'disengaged')))
  return out


def takeovers(R):
  """Pedal takeovers of engaged driving that need not end in a stop: a brake press while longActive, or a gas press while longActive
  with a braking command (the trial windows of a driver who overrides the car's braking). -> [route time]"""
  cs, cc = R['cs'], R['cc']
  if len(cs) < 2 or not len(cc):
    return []
  t = cs[:, 0]
  engaged = at(cc, t - 0.02, 2) > 0.5
  press = lambda c: np.r_[False, (cs[1:, c] > 0) & (cs[:-1, c] <= 0)]  # noqa: E731
  k = np.flatnonzero(engaged & (press(5) | (press(4) & (at(cc, t - 0.02, 3) < 0.0))))
  return [round(float(t[i]), 2) for i in k]


def launch_after(cs, t_ws):
  k = np.flatnonzero((cs[:, 0] > t_ws + 0.3) & (cs[:, 1] > 0.3))
  return float(cs[k[0], 0]) if len(k) else float(cs[-1, 0])


def last_above(cs, t, v, span):
  k = np.flatnonzero((cs[:, 0] < t) & (cs[:, 0] >= t - span) & (cs[:, 1] >= v))
  return float(cs[k[-1], 0]) if len(k) else None


def replay_spans(route, R, stops, hlds, tko=()):
  """Stop windows (last >= 8 m/s - 5 s, else wheel stop - 90 s, to launch + 8 s), hold windows (approach from the last
  >= 2.5 m/s - 15 s, to hold end + 8 s) and takeover windows (tko: the approach 30 s before to 8 s after), merged when they overlap or
  touch within 2 s (launch/spans.py)."""
  cs = R['cs']
  wins = [(t - LR['approach_s'], t + 8.0) for t in tko]
  for s in stops:
    t8 = last_above(cs, s['t_ws'], 8.0, 120.0)
    tl = s['t_ws'] if s['kind'] == 'rolling' else launch_after(cs, s['t_ws'])
    wins.append((t8 - 5.0 if t8 is not None else s['t_ws'] - 90.0, min(tl, s['t_ws'] + 150.0) + 8.0))
  for h in hlds:
    lo = h['t_start'] - 10.0
    if h['began'] == 'engaged_stop':
      t25 = last_above(cs, h['t_start'], 2.5, 120.0)
      lo = (t25 if t25 is not None else h['t_start'] - 20.0) - 15.0
    wins.append((lo, h['t_end'] + 8.0))
  t_end = float(cs[-1, 0])
  spans, cur = [], None
  for lo, hi in sorted(wins):
    lo, hi = max(lo, 0.5), min(hi, t_end)
    if cur is not None and lo <= cur['hi'] + 2.0:
      cur['hi'] = max(cur['hi'], hi)
    else:
      cur = dict(route=route, lo=lo, hi=hi)
      spans.append(cur)
  for s in spans:
    s.update(lo=round(s['lo'], 2), hi=round(s['hi'], 2))
    s['span'] = f"{route[4:8]}_{route[10:14]}_{s['lo']:.2f}_{s['hi']:.2f}"   # caches are keyed by the exact window
  return spans


# ==== per-stop metrics on the logged columns ================================================================================
def body_accel(R, t_ref):
  """kcs1 terminal.body: gravity-compensated forward specific force (raw accelerometer in the calibrated frame)."""
  from openpilot.common.transformations.orientation import rot_from_euler
  imu, cal, cc = R['imu'], R['calib'], R['cc']
  i = max(int(np.searchsorted(cal[:, 0], t_ref, side='right')) - 1, 0)
  rot = rot_from_euler([cal[i, 1], cal[i, 2], cal[i, 3]])
  f = np.stack([-imu[:, 3], -imu[:, 2], -imu[:, 1]], 1) @ rot
  ok = np.isfinite(cc[:, 4])
  pitch = np.interp(imu[:, 0], cc[ok, 0], cc[ok, 4]) if ok.any() else np.zeros(len(imu))
  return imu[:, 0], f[:, 0] - G * np.sin(pitch)


def terminal(R, t_flag, t_end):
  """a_stop / j300 as kcs1 terminal.metrics (arrive_rel = release level before the rebound peak - rest level, IMU 0.1 s
  mean; j300 = max 300 ms exact-difference jerk of that mean from the last 0.5 m/s to the stop + 0.8 s)."""
  wt, wv = R['whl'][:, 0], R['whl'][:, 1]
  i_flag = int(np.searchsorted(wt, t_flag, side='right'))
  above = np.flatnonzero(wv[:i_flag] > 0.5)
  if not len(above) or above[-1] + 1 >= len(wv):
    return {}
  i = above[-1]
  t05 = float(np.interp(0.5, [wv[i + 1], wv[i]], [wt[i + 1], wt[i]]))
  m = (R['imu'][:, 0] >= t05 - 6.0) & (R['imu'][:, 0] <= t_flag + 4.0)
  sub = dict(R, imu=R['imu'][m])
  bt, bl = body_accel(sub, t05 - 3.0)
  if len(bt) < 50:
    return {}
  m01 = trailing_mean(bt, bl, 0.1, min_n=5)
  hi = t_flag + 1.5 if t_end is None else min(t_flag + 1.5, t_end - 0.05)
  k = np.flatnonzero((bt >= t05) & (bt <= t_flag + 0.8))
  if len(k) < 5:
    return {}
  kp = k[np.nanargmax(m01[k])]
  kb = np.flatnonzero((bt >= bt[kp] - 0.4) & (bt <= bt[kp]))
  a_rel = float(m01[kb[np.nanargmin(m01[kb])]])
  q = np.arange(t05, t_flag + 0.8 - 0.3, 0.01)
  ok = np.isfinite(m01)
  j300 = float(np.max((np.interp(q + 0.3, bt[ok], m01[ok]) - np.interp(q, bt[ok], m01[ok])) / 0.3)) if len(q) else None
  rest = (bt >= t_flag + 0.7) & (bt <= hi)
  a_rest = float(np.nanmedian(m01[rest])) if rest.sum() >= 20 else None
  k2 = np.flatnonzero((bt >= t05) & (bt <= t_flag + 0.5))
  return dict(a_stop=None if a_rest is None else a_rel - a_rest, j300=j300, a_rest=a_rest,
              imu_min=float(np.nanmin(m01[k2])) if len(k2) else None, t05=t05)


def stopreq_pairs(R, a, b, cs_drv):
  """Autonomous StopReq toggles at rest in [a, b] whose next toggle follows within 1 s: [(t_toggle, t_next, kind)]."""
  sc = R.get('scc12')
  if sc is None or not len(sc):
    return []
  k0, k1 = rng(sc, a, b)
  x = sc[k0:k1]
  if len(x) < 2:
    return []
  tog = np.flatnonzero(np.diff(x[:, 2]) != 0) + 1
  out = []
  for i, j in zip(tog, tog[1:], strict=False):
    t1, t2 = float(x[i, 0]), float(x[j, 0])
    if t2 - t1 > 1.0:
      continue
    if at(R['cs'], t1, 1) >= 0.1 or at(R['cs'], t2, 1) >= 0.1 or cs_drv(t1 - 0.5, t2 + 0.5):
      continue
    out.append((round(t1, 2), round(t2, 2), 'set->clear' if x[i, 2] < 0.5 else 'clear->set'))
  return out


def stop_metrics(R, s):
  cs, cc, rs, ctl, logs = R['cs'], R['cc'], R['rs'], R['ctl'], R['logs']
  tws = s['t_ws']
  t_launch = tws if s['kind'] == 'rolling' else launch_after(cs, tws)

  def drv(a, b):   # any driver input (gas, brake) or not longActive in [a, b]
    k0, k1 = rng(cs, a, b)
    j0, j1 = rng(cc, a, b)
    return bool(np.any(cs[k0:k1, 4] > 0) or np.any(cs[k0:k1, 5] > 0) or (j1 > j0 and np.any(cc[j0:j1, 2] < 0.5)))
  # final engaged approach: after the last driver input within 12 s before the stop
  k0, k1 = rng(cs, tws - 12.0, tws)
  j0, j1 = rng(cc, tws - 12.0, tws)
  pedal = [float(cs[k0 + i, 0]) for i in np.flatnonzero((cs[k0:k1, 4] > 0) | (cs[k0:k1, 5] > 0))]
  off = np.flatnonzero(cc[j0:j1, 2] < 0.5)
  marks = pedal + [float(cc[j0 + i, 0]) for i in off]
  t_lo = max(marks) + 0.01 if marks else tws - 12.0
  # a takeover = a pedal or a disengagement (longActive 1 -> 0) inside the 12 s; an engagement there only shortens the approach
  drop = [i for i in off if i > 0 and cc[j0 + i - 1, 2] > 0.5]
  m = dict(kind=s['kind'], t_ws=tws, t_launch=round(t_launch, 2), t_lo=round(t_lo, 2), gas4=s['gas4'], brake4=s['brake4'])
  # radar gap
  g0, g1 = rng(rs, tws - 0.5, tws + 1.0)
  gl = rs[g0:g1][rs[g0:g1, 1] > 0]
  m['rest'] = round(float(gl[:, 2].min()), 2) if len(gl) else None          # census rest: min dRel [-0.5, +1.0] s
  g0, g1 = rng(rs, tws + 0.3, tws + 1.3)
  gl = rs[g0:g1][rs[g0:g1, 1] > 0]
  m['rest_med'] = round(float(np.median(gl[:, 2])), 2) if len(gl) else None   # rharness rest: median dRel [+0.3, +1.3] s
  g0, g1 = rng(rs, t_lo, tws + 1.3)
  gl = rs[g0:g1][rs[g0:g1, 1] > 0]
  m['min_gap'] = round(float(gl[:, 2].min()), 2) if len(gl) else None
  m['lead_at_stop'] = bool(at(rs, tws, 1) > 0)
  m['vlead_at_stop'] = round(float(at(rs, tws, 3)), 2) if m['lead_at_stop'] else None
  # command (carControl.actuators.accel = LongControl output)
  w0, w1 = rng(cc, t_lo, tws)
  ww = cc[w0:w1, 3]
  m['min_wire'] = round(float(ww.min()), 3) if len(ww) else None
  m['wire_at_stop'] = round(float(at(cc, tws, 3)), 3)
  # service entry: the last INACTIVE -> active phase change of the final approach
  ent = [(tl, ph) for tl, ph, prev in logs if t_lo < tl <= tws and prev == 'INACTIVE' and ph != 'INACTIVE']
  m.update(t_entry=None, entry_phase=None, v_entry=None, entry_bite=None)
  if ent:
    te, ph = ent[-1]
    e0, e1 = rng(cc, te, te + 0.6)
    if e1 > e0:
      m.update(t_entry=te, entry_phase=ph, v_entry=round(float(at(cs, te, 1)), 2),
               entry_bite=round(float(cc[e0:e1, 3].min() - at(cc, te - 1e-3, 3)), 3))
  # full-approach pumps (from the last 3 m/s crossing of the engaged approach to the stop) on the command and on the logged
  # aEgo (rharness bites_decel: the car's wheel-accel observation). The pulse-speed slope that the sim uses in recorded mode is
  # quantisation noise below 3 m/s on single drives (5-60 'pumps' per stop on 2232/2235), so it is not reported.
  t3 = last_above(cs, tws, 3.0, 30.0)
  t_full = max(t3, t_lo) if t3 is not None else t_lo
  f0, f1 = rng(cc, t_full, tws)
  a0, a1 = rng(cs, t_full, tws)
  m['t_full'] = round(t_full, 2)
  m['pumps_wire'], m['pump_amp_wire'] = zig_pumps(cc[f0:f1, 0], -cc[f0:f1, 3])
  m['pumps_aego'], m['pump_amp_aego'] = zig_pumps(cs[a0:a1, 0], -cs[a0:a1, 2])
  # terminal (IMU): a_stop / j300 around the standstill edge
  m.update(a_stop=None, j300=None)
  if s['kind'] == 'stop' and all(len(R.get(k, [])) for k in ('imu', 'calib', 'whl')):
    ss = cs[:, 3] > 0.5
    ct = cs[:, 0]
    edges = np.flatnonzero(ss[1:] & ~ss[:-1] & (ct[1:] > tws - 1.0) & (ct[1:] <= tws + 2.0)) + 1
    if len(edges):
      t_flag = float(ct[edges[0]])
      after = np.flatnonzero((ct > t_flag) & (~ss | (cs[:, 5] > 0.5) | (cs[:, 4] > 0.5)))
      t_end = min(float(ct[after[0]]) if len(after) else t_flag + 3.0, t_flag + 3.0)
      try:
        tm = terminal(R, t_flag, t_end)
      except (ValueError, IndexError) as exc:
        tm = dict(error=f'{type(exc).__name__}: {exc}')
      m.update(a_stop=None if tm.get('a_stop') is None else round(tm['a_stop'], 3),
               j300=None if tm.get('j300') is None else round(tm['j300'], 2), t_flag=round(t_flag, 2))
  # plunge (IMU, a_stop's 0.1 s mean): largest 0.3 s / 1.0 s deepening from service entry - 1 s (else the last 2.5 m/s crossing) to
  # the wheel stop; the a_stop / j300 / felt windows start at 0.5 m/s and miss the plunge of a take-over at a low-speed entry
  t_dlo = m['t_entry'] - 1.0 if m['t_entry'] is not None else last_above(cs, tws, 2.5, 30.0)
  m['deep300'], m['deep1000'] = imu_deep(R, t_dlo, tws)
  # felt (census / stop_index definition)
  m['felt'] = felt_for(R, s['t_stop']) if s['kind'] == 'stop' else None
  # hold behaviour: StopReq chatter, hold in pid, 'starting' under a hold
  hold_hi = t_launch if s['kind'] == 'stop' else tws
  m['stopreq_pairs'] = stopreq_pairs(R, tws, hold_hi + 0.5, drv)
  c0, c1 = rng(ctl, tws, hold_hi)
  pid_hold, start_hold = [], []
  for i0, i1 in runs(np.array([(phase_at(logs, x) in HOLD_PHASES) and at(cs, x, 1) < 0.1 for x in ctl[c0:c1, 0]], dtype=bool)
                     & (ctl[c0:c1, 1] == LCS['pid'])):
    if ctl[c0 + i1 - 1, 0] - ctl[c0 + i0, 0] > 0.2:
      pid_hold.append((round(float(ctl[c0 + i0, 0]), 2), round(float(ctl[c0 + i1 - 1, 0] - ctl[c0 + i0, 0]), 2)))
  # 'starting' under a hold ends at the first driver input (gas, brake, not longActive): the gas override resets the service without a
  # phase_change line, so the logged phase still reads HOLD after it (PLAN 49)
  k0, k1 = rng(cs, tws, hold_hi)
  j0, j1 = rng(cc, tws, hold_hi)
  inp = np.r_[cs[k0:k1][(cs[k0:k1, 4] > 0) | (cs[k0:k1, 5] > 0), 0], cc[j0:j1][cc[j0:j1, 2] < 0.5, 0]]
  s1 = np.searchsorted(ctl[:, 0], inp.min(), side='left') if len(inp) else c1
  for i0, _ in runs(np.array([phase_at(logs, x) in HOLD_PHASES for x in ctl[c0:s1, 0]], dtype=bool) & (ctl[c0:s1, 1] == LCS['starting'])):
    start_hold.append(round(float(ctl[c0 + i0, 0]), 2))
  m['hold_in_pid'], m['starting_under_hold'] = pid_hold, start_hold
  # driver takeovers
  m['takeover_approach'] = bool(pedal or drop)
  m['engaged_from'] = round(t_lo, 2) if marks and not (pedal or drop) else None
  # hold: the driver's brake or a disengagement before the launch (a gas launch is the normal resume: launch_by)
  h0, h1 = rng(cs, tws + 0.05, hold_hi - 1.0)
  q0, q1 = rng(cc, tws + 0.05, hold_hi - 1.0)
  m['takeover_hold'] = bool(np.any(cs[h0:h1, 5] > 0) or (q1 > q0 and np.any(cc[q0:q1, 2] < 0.5)))
  k0, k1 = rng(cs, t_launch - 1.0, t_launch + 0.2)
  m['launch_by'] = None if s['kind'] == 'rolling' else ('driver' if np.any(cs[k0:k1, 4] > 0) else 'car')
  m['phases'] = [(tl, ph) for tl, ph, _ in logs if tws - 10.0 <= tl <= hold_hi + 1.0]
  return m


def felt_for(R, t_stop):
  """Census felt (terminal_smoothness.score_terminal window + felt_jerk on aEgo vs the 3-sample-median carOutput)."""
  from openpilot.tools.stopping.review import terminal_smoothness as ts
  cs, co = R['cs'], R['co']
  if len(co) < 3:
    return None
  c0, c1 = rng(co, t_stop - 9.0, t_stop + 2.0)
  x = co[c0:c1].copy()
  if len(x) >= 3:
    x[1:-1, 1] = np.median(np.stack([x[:-2, 1], x[1:-1, 1], x[2:, 1]]), axis=0)
  i0, i1 = rng(cs, t_stop - 8.0, t_stop + 1.2)
  T, V, A = cs[i0:i1, 0], cs[i0:i1, 1], cs[i0:i1, 2]
  j = np.searchsorted(x[:, 0], T, side='right') - 1
  ok = j >= 0
  T, V, A, W = T[ok], V[ok], A[ok], x[j[ok], 1]
  try:
    sc = ts.score_terminal(list(T), list(V), list(W), t_target=t_stop)
  except (ValueError, IndexError, ZeroDivisionError):
    return None
  if not sc:
    return None
  k0, k1 = sc.pop('k_window')
  return ts.felt_jerk(list(T), list(A), k0, k1)


def match_bookmarks(bms, stops, hlds):
  """find_bookmarked_bad_stops rule: a stop whose [approach start - 8 s, wheel stop + 8 s] holds the bookmark (nearest
  wheel stop wins), else the nearest stop within 25 s; else the hold that contains it; else unmatched."""
  out = []
  for b in bms:
    inw = [s for s in stops if s['m']['t_lo'] - 8.0 <= b <= s['t_ws'] + 8.0]
    if inw:
      s = min(inw, key=lambda s: abs(b - s['t_ws']))
      out.append(dict(t=b, stop=s['id'], how='window'))
      continue
    near = min(stops, key=lambda s: abs(b - s['t_ws'])) if stops else None
    if near is not None and abs(b - near['t_ws']) <= 25.0:
      out.append(dict(t=b, stop=near['id'], how='nearest'))
      continue
    h = next((h for h in hlds if h['t_start'] - 8.0 <= b <= h['t_end'] + 8.0), None)
    out.append(dict(t=b, stop=None, hold=None if h is None else h['t_start'], how='hold' if h else 'none'))
  return out


# ==== logged race class (E3's target) ======================================================================================
def release_end_races(R):
  """Logged RELEASE -> INACTIVE at rest behind a radar-stopped lead (|vLead| median < 0.25 m/s over 0.5 s, gap not grown).
  race = the car then moved >= 0.25 m before the lead departed (vLead > 0.5 or the gap grew 0.5 m) and without driver gas."""
  cs, rs, ctl, sc = R['cs'], R['rs'], R['ctl'], R.get('scc12')
  out = []
  for tl, ph, prev in R['logs']:
    if prev != 'RELEASE' or ph != 'INACTIVE' or at(cs, tl, 1) >= 0.1 or not at(rs, tl, 1) > 0:
      continue
    r0, r1 = rng(rs, tl - 0.5, tl)
    w = rs[r0:r1]
    if not len(w) or np.any(w[:, 1] <= 0) or abs(float(np.median(w[:, 3]))) >= 0.25:
      continue
    d0 = float(np.median(w[:, 2]))
    r0, r1 = rng(rs, tl, tl + 5.0)
    w = rs[r0:r1]
    dep = np.flatnonzero((w[:, 1] <= 0) | (w[:, 3] > 0.5) | (w[:, 2] > d0 + 0.5))
    t_dep = float(w[dep[0], 0]) if len(dep) else tl + 5.0
    k0, k1 = rng(cs, tl, t_dep)
    gas = np.flatnonzero(cs[k0:k1, 4] > 0)
    t_cut = float(cs[k0 + gas[0], 0]) if len(gas) else t_dep
    k1 = int(np.searchsorted(cs[:, 0], t_cut))
    x = float(np.sum(cs[k0 + 1:k1, 1] * np.diff(cs[k0:k1, 0]))) if k1 - k0 > 1 else 0.0
    c0, c1 = rng(ctl, tl, tl + 0.5)
    stq = None
    if sc is not None and len(sc):
      q0, q1 = rng(sc, tl - 0.05, tl + 1.0)
      clr = np.flatnonzero(sc[q0:q1, 2] < 0.5)
      stq = round(float(sc[q0 + clr[0], 0]), 2) if len(clr) else None
    reentry = next((round(t2, 2) for t2, p2, pv2 in R['logs'] if tl <= t2 <= tl + 0.5 and pv2 == 'INACTIVE' and p2 != 'INACTIVE'), None)
    out.append(dict(t=round(tl, 2), gap=round(d0, 2), travel_before_lead=round(x, 2), t_lead_departs=round(t_dep, 2),
                    driver_gas=round(t_cut, 2) if len(gas) else None, starting=bool(np.any(ctl[c0:c1, 1] == LCS['starting'])),
                    stopreq_clear=stq, reentry=reentry, race=x >= 0.25))
  return out


# ==== replay arms ==========================================================================================================
# Three job kinds per arm (one spawn pool per arm, PROCESSES workers, cached per span):
#   replay  - LongControl + service + sender on the logged plan (fidelity, E3 arms, the line trial's reference arm);
#   planner - the arm's LongitudinalPlanner in lockstep on the logged planner inputs, at every PLAN_BOUND_MS;
#   delta   - the replay with the plan = logged + (this arm's planner - the reference arm's planner) (the line trial's other arm).
def _cache_dir(kind, key, ref_key=None):
  return WORK / f'{kind}_v{DR.CACHE_V}' / (key if ref_key is None else f'{key}__vs__{ref_key}')


def cache_key(commit, overrides):
  """Cache key of one arm: the arm (commit + overrides) and its replay implementation (drive_replay.impl_key with this module's job
  code). A delta cache names both arms' keys, so a planner change invalidates the deltas built on it."""
  code = ''.join(inspect.getsource(f) for f in (_job, load_planner, pick_bound, plan_fidelity))
  return DR.arm_key(commit, overrides) + '_' + DR.impl_key(commit, code)


def _arm_init(commit, overrides):
  DR.load(commit, overrides)


def load_planner(key, span):
  """{bound_ms: columns} + 'origin_ns' of a cached planner job."""
  with np.load(_cache_dir('planner', key) / f'{span}.npz') as z:
    out = {b: {c: z[f'{b}__{c}'] for c in DR.ICOLS + DR.PCOLS} for b in DR.PLAN_BOUND_MS}
    out['origin_ns'] = int(z['origin_ns'])
  return out


def plan_fidelity(P, lo):
  """Reference planner replay vs the logged aTarget on the engaged ticks inside the span (the warm-up excluded)."""
  t = (P['ns'] - P['origin_ns']) * 1e-9 if 'origin_ns' in P else P['t']
  k = (t >= lo) & (P['engaged'] > 0.5)
  d = np.abs(P['at'][k] - P['log_at'][k])
  return dict(ticks=int(k.sum()), over_005=int((d > 0.05).sum()), max=round(float(d.max()), 3) if len(d) else None,
              ss_diff=int(np.sum(P['ss'][k] != P['log_ss'][k])))


def pick_bound(Q, lo):
  """The input bound whose reference planner replay matches the logged plan best inside the span (ties: the smaller)."""
  return min(DR.PLAN_BOUND_MS, key=lambda b: (plan_fidelity(dict(Q[b], origin_ns=Q['origin_ns']), lo)['over_005'], b))


def _job(job):
  kind, span, key, ref_key = job
  out = _cache_dir(kind, key, ref_key) / f"{span['span']}.npz"
  if out.exists():
    return span['span'], 'cached'
  try:
    if kind == 'planner':
      ev = DR.planner_events(span['route'], span['lo'], span['hi'])
      P = DR.planner_run(ev, DR.PLAN_BOUND_MS)
      r = {f'{b}__{c}': v for b, cols in P.items() for c, v in cols.items()}
      r['origin_ns'] = np.array(ev['origin'], dtype=np.int64)
    elif kind == 'radar':
      from openpilot.tools.stopping.sim import radar_replay as RR, replay as RP
      E = RP.span_events(span['route'], span['lo'], span['hi'])
      if E is None:
        raise FileNotFoundError(f"no rlog / initData / carParams for {span['span']}")
      init, cpm, by, _ = E
      o = init.logMonoTime
      msgs, rr = RR.radard_pass(by, o + int(span['lo'] * 1e9), o + int(span['hi'] * 1e9), cpm.carFingerprint)
      r = {k: v for k, v in rr.items() if k in ('ns', 'v_ego') or k.startswith(('rs_l1_', 'rs_l2_', 'log_l1_', 'log_l2_'))}
      r['origin_ns'] = np.array(o, dtype=np.int64)
      ev = DR.planner_events(span['route'], span['lo'], span['hi'])
      b = DR.PLAN_BOUND_MS[0]
      Q = DR.planner_run(ev, (b,))[b]
      ev['by']['radarState'] = (ev['by']['radarState'][0], [msgs.get(ns, e) for ns, e in zip(*ev['by']['radarState'], strict=True)])
      P = DR.planner_run(ev, (b,))[b]
      d = DR.frames_for(span)
      tg, ss, matched = DR.plan_targets(d['frames'], P, Q)
      cols = (('lead_status', 'l1_status'), ('lead_v', 'l1_vLead'), ('lead_d_rel', 'l1_dRel'), ('lead_a', 'l1_aLeadK'),
              ('lead_track_id', 'l1_radarTrackId'), ('lead_model_prob', 'l1_modelProb'), ('lead2_status', 'l2_status'), ('lead2_v', 'l2_vLead'),
              ('lead2_d_rel', 'l2_dRel'))
      frames, read, swapped = [], 0, 0
      for f in d['frames']:
        j = int(np.searchsorted(rr['ns'], f['t'] * 1e9, side='right')) - 1
        jj = next((j - q for q in range(4) if j - q >= 0 and all(abs(rr[f'log_{c}'][j - q] - float(f['kw'][k])) < 1e-4 for k, c in cols)), -1)
        read += jj >= 0
        if jj >= 0 and any(rr[f'rs_{c}'][jj] != rr[f'log_{c}'][jj] for _, c in cols):
          f = dict(f, kw=dict(f['kw'], **{k: type(f['kw'][k])(rr[f'rs_{c}'][jj]) for k, c in cols}))
          swapped += 1
        frames.append(f)
      r.update({f'lc_{k}': v for k, v in DR.run(dict(d, frames=frames), (tg, ss)).items()})
      r.update(lc_gap_log=np.array([float(f['kw']['lead_d_rel']) for f in d['frames']]), lc_plan_matched=np.array(matched),
               lc_lead_read=np.array(read), lc_lead_swapped=np.array(swapped), lc_frames=np.array(len(frames)))
    else:
      d = DR.frames_for(span)
      plan = None
      if kind == 'delta':
        P, Q = load_planner(key, span['span']), load_planner(ref_key, span['span'])
        b = pick_bound(Q, span['lo'])
        tg, ss, matched = DR.plan_targets(d['frames'], P[b], Q[b])
        plan = (tg, ss)
      r = DR.run(d, plan)
      if kind == 'delta':
        r.update(bound=np.array(b), matched=np.array(matched))
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_name(out.name + f'.tmp{os.getpid()}.npz')
    np.savez_compressed(tmp, **r)
    os.replace(tmp, out)
    return span['span'], 'ok'
  except Exception as exc:  # one span must not drop the run; reported per span
    import traceback
    out.parent.mkdir(parents=True, exist_ok=True)
    out.with_suffix('.err').write_text(traceback.format_exc())
    return span['span'], f'ERROR {type(exc).__name__}: {exc}'


RADAR_IMPL = tuple(DR.REPO / f'tools/stopping/sim/{m}.py' for m in ('radar_replay', 'replay', 'recorded'))


def radar_key(commit, overrides):
  return cache_key(commit, overrides) + '_' + hashlib.sha1(''.join(f.read_text() for f in RADAR_IMPL).encode()).hexdigest()[:8]


def run_arm(commit, overrides, spans, log, kind='replay', ref_key=None):
  """Run one job kind on one arm. Returns {span: columns or error string} (planner: load_planner's dict)."""
  key = radar_key(commit, overrides) if kind == 'radar' else cache_key(commit, overrides)
  cdir = _cache_dir(kind, key, ref_key)
  todo = [s for s in spans if not (cdir / f"{s['span']}.npz").exists()]
  if todo:
    t0 = time.monotonic()
    with get_context('spawn').Pool(min(PROCESSES, len(todo)), initializer=_arm_init, initargs=(commit, overrides)) as pool:
      for name, msg in pool.imap_unordered(_job, [(kind, s, key, ref_key) for s in sorted(todo, key=lambda s: s['lo'] - s['hi'])], chunksize=1):
        if msg.startswith('ERROR'):
          log(f'  {kind} {cdir.name} {name}: {msg}')
    log(f'  {kind} {cdir.name}: {len(todo)} spans in {time.monotonic() - t0:.0f} s')
  res: dict = {}
  for s in spans:
    p = cdir / f"{s['span']}.npz"
    if p.exists():
      if kind == 'planner':
        res[s['span']] = load_planner(key, s['span'])
      else:
        with np.load(p) as z:
          res[s['span']] = {k: z[k] for k in z.files}
    else:
      err = p.with_suffix('.err')
      res[s['span']] = err.read_text().strip().splitlines()[-1] if err.exists() else 'missing'
  return res


def fidelity(R, spans, rep):
  """Replay of the drive's commit vs the log (warm-up excluded): commanded accel per frame, StopReq toggles (sendcan SCC12,
  matched within 50 ms) and every logged service phase change (matched within 50 ms; the replay's extra INACTIVE steps are
  resets, which the service does not log). OK = no unmatched StopReq toggle or phase change, command errors > 0.05 on at most
  0.1 % of the frames (RHARNESS 4.1: the recorded replay carries the controller state from the window start)."""
  n = big = 0
  abs_sum, worst = 0.0, (0.0, None)
  st_rep = st_log = st_miss = ph_log = ph_miss = 0
  errors = []
  for s in spans:
    r = rep.get(s['span'])
    if not isinstance(r, dict):
      errors.append((s['span'], r))
      continue
    k = r['t'] >= r['t'][0] + FIDELITY_SKIP_S
    t = r['t'][k]
    dw = np.abs(r['wire'][k] - r['rec'][k])
    n += len(dw)
    big += int((dw > 0.05).sum())
    abs_sum += float(dw.sum())
    if len(dw) and dw.max() > worst[0]:
      worst = (float(dw.max()), round(float(t[np.argmax(dw)]), 2))
    sc = R.get('scc12')
    if sc is not None and len(sc) and len(t):
      t_rep = t[np.flatnonzero(np.diff(r['stopreq'][k]) != 0) + 1]
      q0, q1 = rng(sc, t[0], t[-1])
      t_log = sc[q0:q1, 0][np.flatnonzero(np.diff(sc[q0:q1, 2]) != 0) + 1]
      st_rep += len(t_rep)
      st_log += len(t_log)
      st_miss += sum(not np.any(np.abs(t_log - x) <= 0.05) for x in t_rep) + sum(not np.any(np.abs(t_rep - x) <= 0.05) for x in t_log)
    if len(t):
      ph = r['phase'][k]
      ch = np.flatnonzero(np.diff(ph) != 0) + 1
      rep_ch = [(t[i], PHASES[ph[i]]) for i in ch]
      for tl, p, _ in R['logs']:
        if t[0] < tl <= t[-1]:
          ph_log += 1
          ph_miss += not any(abs(a - tl) <= 0.05 and q == p for a, q in rep_ch)
  ok = None if (n == 0 and not errors) else (big <= max(5, 1e-3 * n) and st_miss == 0 and ph_miss == 0 and not errors)   # None: no span
  return dict(frames=n, mean_abs=round(abs_sum / max(n, 1), 6), over_005=big, worst=worst, stopreq_toggles=(st_rep, st_log),
              stopreq_unmatched=st_miss, phase_changes=ph_log, phase_unmatched=ph_miss, errors=errors, ok=ok)


def diff_events(on, off, merge_s=0.5):
  """Runs of frames where command (> 1e-4), phase, StopReq or LongControl state differ between two arms of one span."""
  n = min(len(on['t']), len(off['t']))
  dif = (np.abs(on['wire'][:n] - off['wire'][:n]) > 1e-4) | (on['phase'][:n] != off['phase'][:n]) | \
        (on['stopreq'][:n] != off['stopreq'][:n]) | (on['lcs'][:n] != off['lcs'][:n])
  t = on['t'][:n]
  ev = []
  for i0, i1 in runs(dif):
    if ev and t[i0] - t[ev[-1][1] - 1] <= merge_s:
      ev[-1] = (ev[-1][0], i1)
    else:
      ev.append((i0, i1))

  def seq(x, a, b):
    out = []
    for v in x[a:b]:
      if not out or out[-1] != int(v):
        out.append(int(v))
    return out
  rows = []
  for i0, i1 in ev:
    a, b = max(i0 - 1, 0), min(i1 + 1, n)
    rows.append(dict(t0=round(float(t[i0]), 2), t1=round(float(t[i1 - 1]), 2), frames=int(dif[i0:i1].sum()),
                     max_dwire=round(float(np.max(on['wire'][i0:i1] - off['wire'][i0:i1])), 3),
                     min_dwire=round(float(np.min(on['wire'][i0:i1] - off['wire'][i0:i1])), 3),
                     phase_on=[PHASES[p] if 0 <= p < len(PHASES) else p for p in seq(on['phase'], a, b)],
                     phase_off=[PHASES[p] if 0 <= p < len(PHASES) else p for p in seq(off['phase'], a, b)],
                     lcs_on=seq(on['lcs'], a, b), lcs_off=seq(off['lcs'], a, b),
                     stopreq_on=seq(on['stopreq'], a, b), stopreq_off=seq(off['stopreq'], a, b),
                     rehold=bool(np.any(on['rehold'][i0:i1]))))
  return rows


def e3_checks(on, off, inp, live):
  """PLAN section 60 per-drive rules for every E3 re-hold (rising edge of the re-hold state in the ON arm).
  live: the drive ran the flag, so the logged motion is the ON world (motion/grab rules apply); else counterfactual."""
  out = []
  t = on['t']
  n = min(len(t), len(off['t']), len(inp['t']))
  for k in np.flatnonzero(np.diff(np.r_[0, on['rehold'][:n]]) > 0):
    e = k + int(np.argmax(on['rehold'][k:n] == 0)) if np.any(on['rehold'][k:n] == 0) else n
    rest = inp['v'][k:e] < 0.1
    viol, notes = [], []
    st = np.flatnonzero(on['lcs'][k:e] == LCS['starting'])
    if len(st):
      viol.append(f"'starting' under the re-hold at {t[k + st[0]]:.2f}")
    drop = np.flatnonzero(rest & (on['stopreq'][k:e] == 0))
    if len(drop) > 2:   # the re-hold frame and the next sender frame may still carry the previous request
      viol.append(f'StopReq clear at rest under the re-hold at {t[k + drop[0]]:.2f} ({len(drop)} frames)')
    esc = np.flatnonzero(rest & (on['active'][k:e] == 0))
    if len(esc):
      viol.append(f'service not active at rest under the re-hold at {t[k + esc[0]]:.2f} (ownership escape)')
    # launch timing: first StopReq clear after the firing, ON vs OFF
    def clear_after(arm, k=k):
      z = np.flatnonzero(arm['stopreq'][k:n] == 0)
      return float(arm['t'][k + z[0]]) if len(z) else None
    t_on, t_off = clear_after(on), clear_after(off)
    gap0 = inp['gap'][k]
    later = None if (t_on is None or t_off is None) else round(t_on - t_off, 2)
    if later is not None and later > 0.3:
      j = int(np.searchsorted(t, t_off))
      departed = inp['lead'][j] == 0 or inp['vl'][j] > 0.25 or inp['gap'][j] > gap0 + 0.3
      notes.append(f'StopReq clears {later:+.2f} s vs flag off' + (' (flag off cleared before the lead departed: race removed)'
                                                                   if not departed else ' (LATE: review with the rating)'))
    if live:
      x = np.r_[0.0, np.cumsum(inp['v'][k + 1:n] * np.diff(t[k:n]))]
      mv = np.flatnonzero(x > 0.25)
      if len(mv):
        j = k + mv[0]
        if inp['lead'][j] and inp['vl'][j] < 0.25 and inp['gap'][j] <= gap0 + 0.3 and not np.any(inp['gas'][k:j + 1]):
          viol.append(f'car moved 0.25 m at {t[j]:.2f} before the lead departed, no driver input')
      e5 = min(int(np.searchsorted(t, t[min(e, n - 1)] + 5.0)), n)
      w = on['wire'][e:e5]
      moving = inp['v'][e:e5] > 0.1
      # relative to the flag-off replay (PLAN section 77): a grab the flag-off arm also commands is not E3's
      grab = np.flatnonzero(moving & (w <= -0.5) & (w < off['wire'][e:e5] - 0.1) & (inp['brake'][e:e5] == 0))
      if len(grab):
        viol.append(f"grab {w[grab[0]]:.2f} (flag off {off['wire'][e + grab[0]]:.2f}) at {t[e + grab[0]]:.2f} after the re-hold")
    out.append(dict(t=round(float(t[k]), 2), t_end=round(float(t[min(e, n - 1)]), 2), gap=round(float(gap0), 2),
                    vlead=round(float(inp['vl'][k]), 2), lead=int(inp['lead'][k]), brake=bool(inp['brake'][k]),
                    stopreq_clear_on=t_on, stopreq_clear_off=t_off, later_s=later, violations=viol, notes=notes))
  return out


# ==== LAUNCH_FOLLOW trial (WS LAUNCH-C; the rules of LAUNCH phase A as fixed in 28b8d7db43 + the brief's revert list) ===========
# Per standstill episode (v < 0.1 with long control active), every launch in either arm inside its autonomous part (before the first
# pedal input or disengage): a StopReq clear at rest, or an exit from `stopping` with no StopReq set since the previous launch (a short
# hold: a real brake release on the launch frame). The k-th flag-on launch pairs with the k-th flag-off launch of the episode. Forward
# windows end at the next pedal input or disengage. The lead leaving or not comes from the logged radarState rows (lead_leaving: raw
# timestamps, finite values, one track, full window coverage; missing coverage is UNKNOWN, never PASS). Re-holds = returns to
# `stopping` at rest within LL['back_s'] after a launch, counted per arm. Live: the first motion, the first settled rest after real motion
# (LL['moved_v']) and the launch jerk (IMU, drive_report body_accel smoothed over LL['jerk_win'] s, the largest rise over LL['jerk_win'] s
# from the clear to + LL['jerk_s']; a sample gap > LL['jerk_gap'] leaves it unchecked). Thresholds from the 2026-10-12 replay of 292 holds:
# today's car launches peak at 2.8 / 3.1 / 6.1 m/s^3 (p50 / p90 / max, n 31), driver (gas) launches 3.2 / 4.6 / 11.3 (n 83).
LL = dict(move_v=0.05, leave_v=0.3, leave_s=0.2, leave_lo=-0.5, leave_hi=2.0, radar_gap=0.15, same_s=0.05, back_s=3.0, moved=0.25,
          moved_v=0.3, rest_v=0.05, rest_s=0.5, floor=3.0, jerk_win=0.1, jerk_s=1.5, jerk_gap=0.05, jerk_max=6.1, jerk_hi=4.6, jerk_hi_n=2)
LAUNCH_RULES = {
  'L1': ('a launch at rest toward a lead that is not leaving (or no lead) that the flag-off arm does not make, no driver input', 1),
  'L2': ('the car moved 0.25 m (live) after a flag-only launch before the lead departed (vLead > 0.3 for 0.2 s), no driver input', 1),
  'L3': ("more returns to 'stopping' at rest within 3 s after a launch than the flag-off arm (re-holds above BASE), no driver input", 1),
  'L4': ('launch jerk of a flag-only launch (live) above 6.1 m/s^3 (one) or above 4.6 m/s^3 (two per drive): the driver\'s gas launches', 1),
  'L5': ('a launch later than the flag-off arm (> 0.05 s) or a flag-off launch while the flag-on arm still holds and makes none (same standstill)', 1),
  'L6': ('a settled rest below 3.0 m after an autonomous launch and real motion (live), no driver input', 1),
}


def lead_departure(rs, lo, hi):
  """(covered, t_departed) from the logged radarState leadOne rows (t, status, dRel, vLead, aLeadK, radarTrackId, ...; raw timestamps):
  t_departed = the first time one track has been present with a finite vLead > leave_v for leave_s continuously inside [lo, hi], or
  None. covered = the rows cover the whole window (both edges, no gap > radar_gap)."""
  g = LL['radar_gap']
  if rs is None or not len(rs):
    return False, None
  r = rs[(rs[:, 0] >= lo - g) & (rs[:, 0] <= hi + g)]
  if not len(r) or r[0, 0] > lo + g or r[-1, 0] < hi - g or np.diff(r[:, 0]).max(initial=0.0) > g:
    return False, None
  ok = (r[:, 1] > 0) & np.isfinite(r[:, 3]) & (r[:, 3] > LL['leave_v']) & (r[:, 0] >= lo) & (r[:, 0] <= hi)
  start = None
  for i in range(len(r)):
    if not ok[i]:
      start = None
      continue
    if start is None or r[i, 5] != r[i - 1, 5]:
      start = i
    if r[i, 0] - r[start, 0] >= LL['leave_s']:
      return True, float(r[i, 0])
  return True, None


def lead_leaving(rs, t0):
  """Is the logged lead leaving around t0 ([t0 + leave_lo, t0 + leave_hi])? True / False, or None (UNKNOWN: not covered)."""
  covered, t_dep = lead_departure(rs, t0 + LL['leave_lo'], t0 + LL['leave_hi'])
  return True if t_dep is not None else (False if covered else None)


def launch_checks(on, off, inp, live, R=None, car=None):
  """The LAUNCH per-drive rules on one span: one row per flag-on launch (and per unpaired flag-off launch) in the autonomous part of each
  standstill episode. The flag-on world is `car` (logged StopReq / LongControl state on a live drive) or the flag-on replay; the flag-off
  replay is the reference. R['rs'] = the route's logged radarState rows (the lead classifier)."""
  car = car or on
  n = min(len(on['t']), len(off['t']), len(inp['t']), len(car['stopreq']))
  t = inp['t'][:n]
  auto = (inp['act'][:n] > 0) & (inp['gas'][:n] == 0) & (inp['brake'][:n] == 0)
  rest = (inp['v'][:n] < 0.1) & (inp['act'][:n] > 0)
  rs = (R or {}).get('rs')
  stop = LCS['stopping']

  def window_end(j):   # the autonomous window after frame j ends at the next pedal input or disengage
    k = np.flatnonzero(~auto[j:])
    return j + int(k[0]) if len(k) else n

  def launches(sr, lcs, s, e):
    out, last = [], s
    for i in range(s + 1, e):
      clear = sr[i] == 0 and sr[i - 1] == 1
      if clear or (lcs[i] != stop and lcs[i - 1] == stop and not (sr[last:i] == 1).any()):
        out.append((i, not clear))
        last = i
    return out

  def reholds(lcs, js, e, phase=None):
    """Re-holds at rest within back_s after any of the launches js, inside the window [.., e): a return to `stopping`, or a service
    re-entry (phase INACTIVE -> active) when the phase is known; one event per 0.2 s (BASE runs 'starting' under a re-entered hold
    where LAUNCH_FOLLOW hands it 'stopping': the same re-hold)."""
    ev = (lcs[1:e] == stop) & (lcs[:e - 1] != stop)
    if phase is not None:
      ev |= (phase[1:e] != 0) & (phase[:e - 1] == 0)
    k = np.flatnonzero(ev & rest[1:e]) + 1
    k = [i for i in k if any(j < i <= j + int(LL['back_s'] / 0.01) for j in js)]
    return int(sum(1 for a, b in zip([-10**9] + k, k, strict=False) if b - a > 20))

  rows = []
  for s, e in runs(rest):
    k_drv = np.flatnonzero(~auto[s:e])
    e_auto = s + int(k_drv[0]) if len(k_drv) else e   # launches after the first pedal / disengage are the driver's
    lon = [x for x in launches(car['stopreq'][:n], car['lcs'][:n], s, e) if x[0] < e_auto]
    loff = [x for x in launches(off['stopreq'][:n], off['lcs'][:n], s, e) if x[0] < e_auto]
    if not lon and not loff:
      continue
    end_ep = window_end(s)
    rh_on = reholds(car['lcs'][:n], [j for j, _ in lon], end_ep, None if car is not on else on['phase'][:n])
    rh_off = reholds(off['lcs'][:n], [j for j, _ in loff], end_ep, off['phase'][:n])
    first = len(rows)
    for k, (j, short) in enumerate(lon):
      j_off = loff[k][0] if k < len(loff) else None
      end = window_end(j)
      viol, notes = [], []
      flag_only = j_off is None or t[j_off] > t[j] + LL['same_s']
      covered, t_dep = lead_departure(rs, t[j] + LL['leave_lo'], t[j] + LL['leave_hi'])
      leaving = True if t_dep is not None else (False if covered else None)
      if flag_only and leaving is False:
        viol.append('L1')
      if flag_only and leaving is None:
        notes.append('lead leaving UNKNOWN (the logged radarState does not cover the window)')
      if j_off is not None and t[j_off] < t[j] - LL['same_s']:
        viol.append('L5')
      if short:
        notes.append('short hold: StopReq was not set (a real brake release on the launch frame)')
      held = np.flatnonzero(np.isin(on['phase'][s:j + 1], (PHASES.index('RAMP_TO_HOLD'), PHASES.index('HOLD')))) + s
      row = dict(t=round(float(t[j]), 2), t_decision=round(float(t[min(held[-1] + 1, j)]), 2) if len(held) else None,
                 clear_off=round(float(t[j_off]), 2) if j_off is not None else None, flag_only=flag_only, leaving=leaving, short=short,
                 reholds=0, reholds_off=0, gap=round(float(inp['gap'][j]), 2), vlead=round(float(inp['vl'][j]), 2), jerk=None,
                 violations=viol, notes=notes)
      if live:
        mv = np.flatnonzero(inp['v'][j:end] > LL['move_v'])
        row['t_move'] = round(float(t[j + mv[0]]), 2) if len(mv) else None
        # L6: the first settled rest (v < rest_v for rest_s) after real motion (v > moved_v) inside the autonomous window
        km = np.flatnonzero(inp['v'][j:end] > LL['moved_v'])
        row['rest_min'] = None
        if len(km):
          for b, e2 in runs(inp['v'][j + km[0]:end] < LL['rest_v']):
            b, e2 = j + km[0] + b, j + km[0] + e2
            if t[e2 - 1] - t[b] < LL['rest_s']:
              continue
            g_ = inp['gap'][b:e2][(inp['lead'][b:e2] > 0) & np.isfinite(inp['gap'][b:e2])]
            if len(g_):
              row['rest_min'] = round(float(np.median(g_)), 2)
              if row['rest_min'] < LL['floor']:
                viol.append('L6')
            break
      if live and flag_only:
        # L2: ego travel from the launch until the lead's departure (or the window end when it never departs)
        hi = end if t_dep is None else min(end, int(np.searchsorted(t, t_dep)))
        x = np.r_[0.0, np.cumsum(inp['v'][j + 1:hi] * np.diff(t[j:hi]))] if hi > j + 1 else np.zeros(1)
        if x[-1] > LL['moved']:
          viol.append('L2')
        # L4: the IMU over [launch - 2 win, launch + jerk_s] inside the autonomous window, sample gaps <= jerk_gap
        imu = R.get('imu') if R is not None else None
        t_hi = min(t[j] + LL['jerk_s'], t[end - 1] if end < n else t[n - 1])
        if imu is None or not len(imu) or R.get('calib') is None or not len(R['calib']) or t_hi - t[j] < 0.5:
          notes.append('jerk unchecked (no IMU / calibration or a short autonomous window)')
        else:
          ti, ai = body_accel(R, t[j])
          m = (ti >= t[j] - 2 * LL['jerk_win']) & (ti <= t_hi) & np.isfinite(ai)
          tt, aa = ti[m], ai[m]
          if len(tt) < 20 or tt[0] > t[j] - LL['jerk_win'] or tt[-1] < t_hi - LL['jerk_gap'] or np.diff(tt).max() > LL['jerk_gap']:
            notes.append('jerk unchecked (IMU gap)')
          else:
            aa = trailing_mean(tt, aa, LL['jerk_win'])
            i2 = np.searchsorted(tt, tt + LL['jerk_win'])
            ok = (i2 < len(tt)) & (tt >= t[j] - LL['jerk_win'])
            row['jerk'] = round(float(np.max((aa[i2[ok]] - aa[ok]) / (tt[i2[ok]] - tt[ok]))), 2) if ok.any() else None
            if row['jerk'] is None:
              notes.append('jerk unchecked (IMU gap)')
      rows.append(row)
    for j_off, _ in loff[len(lon):]:   # flag-off launches with none in the flag-on arm
      # a flag-on car that is no longer held ('starting' / pid: e.g. it left 'stopping' rolling at 0.10 m/s one frame before this
      # standstill began, 22d4_2248.81) is not later than the flag-off arm
      held = car['lcs'][j_off] == stop
      late = held and window_end(j_off) - j_off > int(LL['same_s'] / 0.01)
      rows.append(dict(t=None, t_decision=None, clear_off=round(float(t[j_off]), 2), flag_only=False, leaving=None, short=False,
                       reholds=0, reholds_off=0, gap=round(float(inp['gap'][j_off]), 2), vlead=round(float(inp['vl'][j_off]), 2), jerk=None,
                       violations=['L5'] if late else [],
                       notes=['flag off launches, flag on does not'] if late else
                       ['flag on is not held here (already released): not later'] if not held else
                       ['unjudged: the autonomous window ended before the lateness threshold']))
    if len(rows) > first:
      rows[first]['reholds'], rows[first]['reholds_off'] = rh_on, rh_off
  return rows


def launch_decide(rows, live):
  """Revert decision of the LAUNCH rules (live drives only): every rule trips at its per-drive count."""
  trips = []
  for rule, (_, n_rev) in LAUNCH_RULES.items():
    hits = [r for r in rows if rule in r['violations']]
    if rule == 'L3':   # re-holds above BASE: the flag-on returns to `stopping` against the flag-off arm's, per drive
      hits = [r for r in rows if r['reholds']] if sum(r['reholds'] for r in rows) > sum(r['reholds_off'] for r in rows) else []
    if rule == 'L4':
      jerks = [r['jerk'] for r in rows if r['flag_only'] and r['jerk'] is not None]
      hits = [r for r in rows if r['flag_only'] and r['jerk'] is not None and r['jerk'] > LL['jerk_max']]
      if not hits and sum(j > LL['jerk_hi'] for j in jerks) >= LL['jerk_hi_n']:
        hits = [r for r in rows if r['flag_only'] and r['jerk'] is not None and r['jerk'] > LL['jerk_hi']]
    if hits and len(hits) >= n_rev and (live or rule not in ('L2', 'L4', 'L6')):
      trips.append(dict(rule=rule, n=len(hits), at=[r['t'] if r['t'] is not None else r['clear_off'] for r in hits]))   # unpaired: the flag-off launch
  return trips


def trial_launch(flag, T, base, live, fv, spans, drive, R, log):
  """LAUNCH (LAUNCH_FOLLOW): flag on vs off on the logged inputs, the LAUNCH_RULES per standstill episode. Live: the flag-on
  world is the logged StopReq (sendcan SCC12) and LongControl state; a stream that does not cover a span makes the trial INCOMPLETE."""
  on = drive if live else run_arm(base, {flag: True}, spans, log)
  off = run_arm(base, {flag: False}, spans, log)
  sc, ctl = R.get('scc12'), R.get('ctl')
  tr = dict(flag=flag, name=T['name'], in_build=fv, mode='live' if live else 'counterfactual', base=base[:10], events=[], checks=[],
            spans_failed=[], missing_spans=[])
  for s in spans:
    a, b = on.get(s['span']), off.get(s['span'])
    if not all(isinstance(x, dict) for x in (a, b)):
      tr['spans_failed'].append(s['span'])
      continue
    inp = DR.inputs(DR.frames_for(s))
    car = None
    if live:
      eng = inp['t'][inp['act'] > 0]
      ms = [m for m, x in (('stopreq', sc), ('lcs', ctl)) if x is None or not covers(x, eng)]
      if ms:
        tr['missing_spans'].append(dict(span=s['span'], streams=ms))
        continue
      car = dict(stopreq=at(sc, inp['t'], 2), lcs=at(ctl, inp['t'], 1))
    tr['events'] += [dict(e, span=s['span']) for e in diff_events(a, b)]
    tr['checks'] += [dict(c_, span=s['span']) for c_ in launch_checks(a, b, inp, live, R, car)]
  unchecked = [c for c in tr['checks'] if (live and c['flag_only'] and c['jerk'] is None) or (c['flag_only'] and c['leaving'] is None)
               or any(x.startswith('unjudged') for x in c['notes'])]
  tr['trips'] = launch_decide(tr['checks'], live)
  tr['revert'] = [f"REVERT: {flag} = False ({', '.join(x['rule'] for x in tr['trips'])})"] if live and tr['trips'] else []
  tr['verdict'] = ('REVERT' if tr['revert'] else 'INCOMPLETE' if tr['spans_failed'] or tr['missing_spans'] or unchecked else 'PASS')
  return tr


def markdown_launch(rep, tr):
  L = []
  if tr['mode'] == 'live':
    L.append('- LIVE in this build. Revert rules: ' + (tr['revert'][0] if tr['revert'] else tr['verdict']))
  else:
    L.append(f"- no {tr['name']} drive yet: build {rep.get('commit')} " + ('has no ' + tr['flag'] + ' flag.' if tr['in_build'] is None
                                                                          else f"has {tr['flag']} = False."))
    L.append(f"- counterfactual: {tr['base']} with the flag on vs off on this drive's logged inputs (open loop; motion and jerk rules " +
             'need a live drive). Rules that would trip: ' + (', '.join(f"{x['rule']} x{x['n']}" for x in tr['trips']) or 'none'))
  L += [f'- {k}: {v[0]} (revert at {v[1]} per drive)' for k, v in LAUNCH_RULES.items()]
  L.append('- not measured: a roll-back on a grade after StopReq clears (the bound can hold the at-rest command at 0.2-0.5 behind a slow ' +
           'lead; wheel speed is unsigned and the IMU does not separate the grade at rest): a driver observation (Opus review N5)')
  if tr['spans_failed']:
    L.append(f"- INCOMPLETE: spans without a replay (rules not checked; retried on the next run): {tr['spans_failed']}")
  if tr.get('missing_spans'):
    L.append(f"- INCOMPLETE: logged StopReq / state does not cover {[m['span'] for m in tr['missing_spans']]}")
  L += ['', '| launch on | decision | launch off | flag only | short hold | gain | first motion | lead leaving | gap | vLead | ' +
        're-holds on / off | rest min | jerk | violations | notes |', '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
  for c in tr['checks']:
    gain = None if c['clear_off'] is None or c['t'] is None else c['clear_off'] - c['t']
    L.append(f"| {fmt(c['t'])} | {fmt(c['t_decision'])} | {fmt(c['clear_off'])} | {c['flag_only']} | {c.get('short', False)} | {fmt(gain)} | " +
             f"{fmt(c.get('t_move'))} | {'UNKNOWN' if c['leaving'] is None else c['leaving']} | {c['gap']} | {c['vlead']} | " +
             f"{c['reholds']} / {c['reholds_off']} | {fmt(c.get('rest_min'))} | {fmt(c['jerk'])} | {', '.join(c['violations']) or 'none'} | " +
             f"{'; '.join(c.get('notes') or [])} |")
  if not tr['checks']:
    L.append('| none | | | | | | | | | | | | | | |')
  return L


# ==== SANTA_FE_STOP_LINE trial (entry bite: planner stop line + band-consistent governor) ==================================
# The per-drive revert rules (cycle_20261003: eb4_lfl_final_build.json per_drive_rule, corrected by eb5_lfl_r4_check.json and
# LFL_CODE_REVIEW_astra.md): every rule compares the flag-on arm with the flag-off replay of the same drive (PLAN section 77).
# Neither the line nor the band latch is published: the planner lockstep replay reconstructs the line, the replay's service the
# band latch. Open loop: the logged motion is the same in both arms, so landing effects (rest, gaps, a_stop) of the arm that did
# not drive are estimated from the wire difference (double integral up to the wheel stop; mean over the last 0.5 s).
LR = dict(rel_tick=0.125, j_release=2.5, out_v=0.3, rise=0.05, burst_ticks=8, moved=0.3, uncert=0.3, crawl_vl=0.15, crawl_ticks=20,
          queue_vl=0.5, queue_v=2.5, queue_bind=0.1, queue_s=0.5, rearm_s=2.0, rearm_v=2.5, pump=0.10, pump_any=0.15, pump_info=0.05,
          rest=3.5, min_gap=3.2, ws_gap=6.0, worse_m=0.2, a_stop=-0.65, capture=-0.60, worse_a=0.05, crawl_lo=0.02, crawl_hi=0.2,
          crawl_s=0.8, crawl_deepen=0.1, downhill=-2.0, downhill_rest=3.8, hold_move=0.3, creep_grab=0.3, creep_v=0.5, own_wire=-1.0,
          own_v=1.5, own_after_s=10.0, own_s=0.2, h5_gap=0.3, approach_s=30.0)
# rule -> (what trips it, events per drive that revert); R4 also reverts on one event >= pump_any
LINE_RULES = {
  'R1': ('code defect: braking-component release > 0.125 per tick beyond OFF, positive floor, positive command capped, burst-hold ' +
         'failure, authority/deepening on a provenance rejection', 1),
  'R2': ('line episode > 0.3 deeper than OFF behind a lead not certified stopped (stop-commit certificate off, out of the stopped ' +
         'class beyond the burst hold, or a crawler: median radar vLead > 0.15 over the last 1 s of the episode)', 1),
  'R3': ('queue restart: the line binds > 0.1 below OFF for > 0.5 s after vLead >= 0.5 above 2.5 m/s', 2),
  'R4': ('line release/re-arm pump at the wire vs OFF (every re-arm within 2 s above 2.5 m/s): >= 0.10', 2),
  'R5': ('landing of an affected stop worse than OFF: rest < 3.5 m, min gap < 3.2 m or wheel-stop gap > 6 m', 1),
  'R6': ('a_stop <= -0.65 (or stop wire <= -0.65 after a capture < -0.60) worse than OFF', 2),
  'R7': ('crawl-then-grab: > 0.8 s at 0.02-0.2 m/s, then a wire deepening >= 0.1 (beyond OFF) before the wheel stop', 1),
  'R8': ('downhill (grade <= -2 %), affected stop: rest < 3.8 m worse than OFF, or > 0.3 m motion in HOLD with a shallower hold', 1),
  'R9': ('creeping lead: a service re-entry below 0.5 m/s re-grabs >= 0.3 (beyond OFF)', 1),
  'R10': ('ownership / StopReq beyond OFF: stopping wire <= -1.0 below 1.5 m/s without service ownership after a line episode, ' +
          'StopReq chatter at rest, a hold at rest in pid, starting under a hold', 1),
  'H5': ('gap at first motion > 0.3 m larger than OFF, no launch command where OFF launches, or a false launch', 1),
  'R11': ('Radek: an affected stop rated late / long, or an unwanted rolling arrival (s20 class) -- from the ratings', 0),
}


def _i(t, x):
  return int(np.clip(np.searchsorted(t, x), 0, max(len(t) - 1, 0)))


def _ev(rule, span, t, v, what, value, **kw):
  return dict(rule=rule, span=span, t=round(float(t), 2), v=None if v is None else round(float(v), 2), what=what,
              value=round(float(value), 3), **kw)


def line_state(Pn):
  """Line activity on the planner ticks: act (floor present), armed (not releasing), bind (the floor is the output)."""
  lf = Pn['lf']
  act = np.isfinite(lf)
  armed = act & (np.nan_to_num(Pn['armed']) > 0.5)
  bind = act & (np.abs(Pn['at'] - np.where(act, lf, 0.0)) < 1e-6)
  return act, armed, bind


def lead_ground(t, v, d):
  """Lead ground position: range + ego travel (good for a 0.3 m 'did not move' test over 1.5 s, not for a speed)."""
  return d + np.r_[0.0, np.cumsum(np.maximum(v[1:], 0.0) * np.diff(t))]


def line_span_events(Pn, Pf, Ln, Lf, inp, span):
  """R1-R4, R9, R10 on one span. Pn / Pf: flag-on / flag-off planner columns on the same ticks (+ route-relative 't');
  Ln / Lf: flag-on / flag-off replay columns; inp: the logged inputs (drive_replay.inputs)."""
  out = []
  t, v, vl, d = Pn['t'], Pn['v'], Pn['vl'], Pn['d']
  n = len(t)
  if n < 3:
    return out
  ok = (Pn['engaged'] > 0.5) & (Pn['override'] < 0.5)
  aon, aoff, lf, cmd = Pn['at'], Pf['at'], Pn['lf'], Pn['cmd']
  act, armed, bind = line_state(Pn)
  # R1 code defects
  for k in range(1, n):
    if bind[k - 1] and ok[k - 1] and ok[k]:
      dr = min(aon[k], 0.0) - min(aon[k - 1], 0.0)   # the braking component (the hand-back to a positive command is specified)
      if dr > max(LR['rel_tick'], LR['j_release'] * (t[k] - t[k - 1])) + 1e-6 and dr > min(aoff[k], 0.0) - min(aoff[k - 1], 0.0) + 1e-6:
        out.append(_ev('R1', span, t[k], v[k], 'braking-component release beyond OFF in one tick', dr))
  for i0, i1 in runs(act & (np.nan_to_num(lf) > 1e-9)):
    out.append(_ev('R1', span, t[i0], v[i0], f'positive line floor ({i1 - i0} ticks)', np.nanmax(lf[i0:i1])))
  pcap = bind & (np.nan_to_num(cmd) > 1e-9) & (aon > 1e-9) & (np.nan_to_num(lf) < np.nan_to_num(cmd) - 1e-9)
  for i0, i1 in runs(pcap):
    out.append(_ev('R1', span, t[i0], v[i0], f'positive command capped by the line ({i1 - i0} ticks)', cmd[i0] - aon[i0]))
  xl = lead_ground(t, v, d)
  tid = Pn['tid']
  for k0, k1 in runs(np.isfinite(vl) & (vl > LR['out_v']) & ok):
    if k0 == 0 or not armed[k0 - 1] or k1 - k0 > LR['burst_ticks'] or not np.all(tid[k0 - 1:k1] == tid[k0 - 1]):
      continue
    if np.nanmax(vl[k0:k1]) >= vl[k0] + LR['rise']:
      continue   # the speed rose: a launch, which the line may release on
    k15 = _i(t, t[k0] + 1.5)
    if np.isfinite(xl[k15] - xl[k0 - 1]) and xl[k15] - xl[k0 - 1] >= LR['moved']:
      continue   # the lead moved
    if np.any(~armed[k0:k1]):
      out.append(_ev('R1', span, t[k0], v[k0], f'burst-hold failure: released during a {k1 - k0}-tick level excursion of a lead ' +
                     'that did not move', float(np.nanmax(vl[k0:k1]))))
  lead = np.isfinite(tid)   # a dropped lead frame is held by design (no provenance or certificate on it)
  prov_ok = np.nan_to_num(Pn['prov'], nan=1.0) > 0.5
  in_armed = np.nan_to_num(Pn['in_armed']) > 0.5
  for k in np.flatnonzero(ok & lead & ~prov_ok & (in_armed | armed)):
    deeper = k > 0 and act[k] and act[k - 1] and lf[k] < lf[k - 1] - 1e-9
    if armed[k] or deeper:
      out.append(_ev('R1', span, t[k], v[k], 'line ' + ('armed' if not in_armed[k] else 'kept authority') + ' on a provenance rejection'
                     + (' and deepened' if deeper else ''), lf[k]))
  # R2 a lead not certified stopped while the line is armed (range + odometry ground speed is too noisy for this: 0.5-1.6 m/s
  # behind stopped leads on 00002235, so the planner's own certificate / class and the radar speed decide)
  cls = np.nan_to_num(Pn['cls'], nan=1.0) > 0.5
  cert = ~(lead & cls) | (np.nan_to_num(Pn['cert'], nan=1.0) > 0.5)   # judged on an in-class lead (excursions: outc)
  outc = np.zeros(n, bool)
  for i0, i1 in runs(armed & ~cls):
    outc[i0 + LR['burst_ticks']:i1] = True   # the code ends a line after the burst hold
  crawler = np.zeros(n, bool)
  vl0 = np.nan_to_num(vl)
  for i0, i1 in runs(armed):
    for k in range(i0 + LR['crawl_ticks'] - 1, i1):
      crawler[k] = np.median(vl0[k - LR['crawl_ticks'] + 1:k + 1]) > LR['crawl_vl']
  unc = armed & ok & (~cert | outc | crawler)
  for i0, i1 in runs(unc & (aoff - aon > LR['uncert'])):
    why = ', '.join(x for x, m in (('certificate off', ~cert), ('out of the stopped class', outc), ('crawler', crawler)) if m[i0:i1].any())
    out.append(_ev('R2', span, t[i0], v[i0], f'line {np.max(aoff[i0:i1] - aon[i0:i1]):.2f} deeper than OFF for {t[i1 - 1] - t[i0] + 0.05:.2f} s ' +
                   f'({why})', np.max(aoff[i0:i1] - aon[i0:i1])))
  # R3 queue restart
  for k0, k1 in runs(np.isfinite(vl) & (vl >= LR['queue_vl']) & (v > LR['queue_v']) & ok):
    b = act[k0:k1] & (aoff[k0:k1] - aon[k0:k1] > LR['queue_bind'])
    s = float(np.sum(np.diff(t[k0:k1 + 1] if k1 < n else np.r_[t[k0:k1], t[-1] + 0.05])[b]))
    if s > LR['queue_s']:
      out.append(_ev('R3', span, t[k0], v[k0], f'queue restart: line binds > 0.1 below OFF for {s:.2f} s after vLead >= 0.5', s))
  # R4 every release -> re-arm within 2 s above 2.5 m/s, at the wire (rearm_wire.py, relative to OFF)
  tl, dw = Ln['t'], Ln['wire'] - Lf['wire']
  k = 1
  while k < n:
    if armed[k - 1] and not armed[k] and v[k] > LR['rearm_v'] and ok[k]:
      j = k
      while j < n and not armed[j]:
        j += 1
      if j < n and t[j] - t[k] <= LR['rearm_s']:
        j0, je, jr = (int(np.searchsorted(tl, t[k])), min(int(np.searchsorted(tl, t[j] + 0.3)) + 1, len(dw)),
                      int(np.searchsorted(tl, t[j] + 1.5)) + 1)
        if 0 < j0 < je:
          jm = j0 + int(np.argmax(dw[j0:je]))
          give, red = float(dw[jm] - dw[j0 - 1]), float(dw[jm] - np.min(dw[jm:max(jr, jm + 1)]))
          if min(give, red) >= LR['pump_info']:
            vmax = np.nanmax(vl[k:j + 1]) if np.isfinite(vl[k:j + 1]).any() else np.nan
            out.append(_ev('R4', span, t[k], v[k], f're-arm after {t[j] - t[k]:.2f} s: wire gives {give:.3f}, re-deepens {red:.3f} vs OFF ' +
                           f'(vLead max {vmax:.2f})', min(give, red)))
      k = j
    k += 1
  # R9 creeping lead re-grab (service re-entry below 0.5 m/s while moving behind a moving lead)
  ph, vv = Ln['phase'], inp['v']
  for k in np.flatnonzero(np.isin(ph[1:], (1, 2)) & np.isin(ph[:-1], (0, 5))) + 1:
    if LR['crawl_lo'] < vv[k] < LR['creep_v'] and inp['lead'][k] and inp['vl'][k] > 0.05:
      kk = max(int(np.searchsorted(tl, tl[k] + 1.0)), k + 1)
      g_on, g_off = Ln['wire'][k - 1] - Ln['wire'][k:kk].min(), Lf['wire'][k - 1] - Lf['wire'][k:kk].min()
      if g_on >= LR['creep_grab'] and g_on > g_off + LR['worse_a']:
        out.append(_ev('R9', span, tl[k], vv[k], f're-entry re-grab {g_on:.2f} (OFF {g_off:.2f}) behind a lead at {inp["vl"][k]:.2f} m/s', g_on))
  # R10 ownership / StopReq / hold protocol, flag on beyond flag off
  t_act = t[act]
  last = np.searchsorted(t_act, tl, side='right') - 1
  recent = (last >= 0) & (tl - t_act[np.clip(last, 0, max(len(t_act) - 1, 0))] <= LR['own_after_s']) if len(t_act) else np.zeros(len(tl), bool)

  def legacy(L):
    return (vv < LR['own_v']) & (L['lcs'] == LCS['stopping']) & (L['owning'] == 0) & (L['wire'] <= LR['own_wire'])
  for i0, i1 in runs(legacy(Ln) & ~legacy(Lf) & recent):
    if tl[i1 - 1] - tl[i0] >= LR['own_s']:
      out.append(_ev('R10', span, tl[i0], vv[i0], f'stopping wire <= -1.0 without service ownership for {tl[i1 - 1] - tl[i0]:.2f} s after a ' +
                     'line episode (OFF not)', Ln['wire'][i0:i1].min()))
  drv = (inp['gas'] > 0) | (inp['brake'] > 0) | (inp['act'] == 0)

  def chatter(L):   # StopReq clear -> set at rest within 1 s (PLAN 82, sim.gates.chatter at the drive's 0.1 m/s rest), no driver near
    return [a for a, b in SG.chatter(dict(stopreq=L['stopreq'], t=tl, v_true=vv), 0, len(tl), rest_v=0.1)
            if not drv[_i(tl, a - 0.5):_i(tl, b + 0.5) + 1].any()]
  off_ch = chatter(Lf)
  for x in chatter(Ln):
    if not any(abs(x - y) <= 0.1 for y in off_ch):
      out.append(_ev('R10', span, x, 0.0, 'StopReq clear -> set at rest within 1 s (OFF not)', 1.0))
  hold = np.isin(Ln['phase'], (3, 4))
  for i0, i1 in runs(hold & (vv < 0.1) & (Ln['lcs'] == LCS['pid']) & ~(np.isin(Lf['phase'], (3, 4)) & (Lf['lcs'] == LCS['pid']))):
    if tl[i1 - 1] - tl[i0] > 0.2:
      out.append(_ev('R10', span, tl[i0], vv[i0], f'service hold at rest in pid for {tl[i1 - 1] - tl[i0]:.2f} s (OFF not)', tl[i1 - 1] - tl[i0]))
  for i0, _ in runs(hold & (Ln['lcs'] == LCS['starting']) & ~(np.isin(Lf['phase'], (3, 4)) & (Lf['lcs'] == LCS['starting']))):
    out.append(_ev('R10', span, tl[i0], vv[i0], "'starting' under a hold (OFF not)", 1.0))
  return out


def entry_bite(L, tl, a, b):
  """Service entry bite of one arm: min command in the 0.6 s after the last INACTIVE -> active phase change in [a, b] minus the
  command before it."""
  ph = L['phase']
  k = np.flatnonzero((ph[1:] != 0) & (ph[:-1] == 0) & (tl[1:] > a) & (tl[1:] <= b)) + 1
  if not len(k):
    return None
  e = int(k[-1])
  return round(float(L['wire'][e:_i(tl, tl[e] + 0.6) + 1].min() - L['wire'][e - 1]), 3)


def line_stop(st, Pn, Pf, Ln, Lf, inp, R):
  """Per-stop trial activity (for Radek's ratings) and R5-R8 / H5 on one stop. st: the report's stop dict (logged metrics)."""
  tws, span = st['t_ws'], st.get('span')
  t, tl = Pn['t'], Ln['t']
  act, armed, bind = line_state(Pn)
  kp = (t >= tws - LR['approach_s']) & (t <= tws + 0.5)
  kl = (tl >= tws - LR['approach_s']) & (tl <= tws + 1.0)
  dw = Ln['wire'] - Lf['wire']
  extra = Pf['at'] - Pn['at']
  line = bool(np.any(act & kp) and np.max(np.where(kp, extra, 0.0)) > 0.01)
  band = bool(np.any(Ln['band'][kl] > 0))
  ka = np.flatnonzero(armed & kp)
  row = dict(id=st['id'], span=span, kind=st['kind'], line=line, band=band, acted=line or band,
             line_t=round(float(t[ka[0]]), 2) if len(ka) else None, line_v=round(float(Pn['v'][ka[0]]), 2) if len(ka) else None,
             line_gap=round(float(Pn['d'][ka[0]]), 2) if len(ka) else None,
             line_s=round(float(np.sum(armed[kp]) * 0.05), 2), plan_extra=round(float(np.max(np.where(kp, extra, 0.0))), 3),
             wire_deeper=round(float(max(0.0, -dw[kl].min())), 3) if kl.any() else 0.0,
             wire_shallower=round(float(max(0.0, dw[kl].max())), 3) if kl.any() else 0.0,
             bite_on=entry_bite(Ln, tl, tws - LR['approach_s'], tws), bite_off=entry_bite(Lf, tl, tws - LR['approach_s'], tws), rules=[])
  # Landing (open loop: the logged motion is the same in both arms). The LOGGED landing and the LOGGED command stand for the flag-on
  # world -- exact on a live drive; on a counterfactual drive this is the 'as if live' reading -- and the flag-off value is the
  # logged one minus the trial's command effect dw = on - off: the travel difference x_on - x_off of its double integral up to the
  # wheel stop (dx; its size is an open-loop upper bound, its sign attributes the landing), the stop-level difference over the last
  # 0.5 s (da). Closer landings use the larger of the full-approach and the in-band travel difference (from the flag-on service
  # entry: upstream line braking would otherwise mask a band profile that brakes less in the band).
  k_ws = _i(tl, tws)
  ent = np.flatnonzero((Ln['phase'][1:] != 0) & (Ln['phase'][:-1] == 0) & (tl[1:] > tws - LR['approach_s']) & (tl[1:] <= tws))
  t_in = float(tl[ent[-1] + 1]) if len(ent) else None

  def travel(a):
    idx = np.flatnonzero((tl >= a) & (tl <= tws))
    if len(idx) < 2:
      return 0.0
    dtt = np.diff(tl[idx], prepend=tl[idx[0]])
    return float(np.sum(np.cumsum(dw[idx] * dtt) * dtt))
  dx = travel(tws - LR['approach_s'])
  dx_close = max(dx, travel(t_in)) if t_in is not None else dx
  da = float(np.mean(dw[_i(tl, tws - 0.5):k_ws + 1]))
  rec = inp['rec']
  ws = float(inp['gap'][k_ws]) if inp['lead'][k_ws] else None
  r2 = lambda x: None if x is None else round(float(x), 2)  # noqa: E731
  rest, mg, a_stop = st.get('rest'), st.get('min_gap'), st.get('a_stop')
  row.update(dx=round(dx, 2), dx_close=round(dx_close, 2), rest_on=rest, rest_off=r2(None if rest is None else max(rest + dx_close, 0.0)),
             ws_on=r2(ws), ws_off=r2(None if ws is None else max(ws + dx, 0.0)), a_on=a_stop, a_off=None if a_stop is None else round(a_stop - da, 3),
             wire_stop_on=round(float(rec[k_ws]), 3), wire_stop_off=round(float(rec[k_ws] - dw[k_ws]), 3))
  ev = []
  w = LR['worse_m']
  if row['acted'] and st['kind'] == 'stop':
    if rest is not None and rest < LR['rest'] and dx_close > w:
      ev.append(_ev('R5', span, tws, 0.0, f"rest {rest:.2f} m < 3.5 (OFF {row['rest_off']:.2f})", rest))
    if mg is not None and mg < LR['min_gap'] and dx_close > w:
      ev.append(_ev('R5', span, tws, 0.0, f'min gap {mg:.2f} m < 3.2 (OFF {mg + dx_close:.2f})', mg))
    if ws is not None and ws > LR['ws_gap'] and dx < -w:
      ev.append(_ev('R5', span, tws, 0.0, f"wheel-stop gap {ws:.2f} m > 6 (OFF {row['ws_off']:.2f})", ws))
  if st['kind'] == 'stop':
    if a_stop is not None and a_stop <= LR['a_stop'] and da < -LR['worse_a']:
      ev.append(_ev('R6', span, tws, 0.0, f"a_stop {a_stop:.2f} (OFF {row['a_off']:.2f})" + (' band-latched' if band else ''), a_stop))
    cap = float(rec[_i(tl, tws - 3.0):k_ws + 1].min())
    if (row['wire_stop_on'] <= LR['a_stop'] and cap < LR['capture'] and row['wire_stop_on'] < row['wire_stop_off'] - LR['worse_a']
            and not any(e['rule'] == 'R6' for e in ev)):
      ev.append(_ev('R6', span, tws, 0.0, f"stop wire {row['wire_stop_on']:.2f} after a capture {cap:.2f} (OFF {row['wire_stop_off']:.2f})"
                    + (' band-latched' if band else ''), row['wire_stop_on']))
  if row['acted']:
    k10 = np.flatnonzero((tl >= tws - 10.0) & (tl <= tws))
    if len(k10) > 1:
      crawl = (inp['v'][k10] >= LR['crawl_lo']) & (inp['v'][k10] <= LR['crawl_hi'])
      dtt = np.diff(tl[k10], prepend=tl[k10[0]])
      if float(np.sum(dtt[crawl])) > LR['crawl_s']:
        c0 = k10[np.flatnonzero(crawl)[0]]

        def deepen(x):
          return float(np.max(np.maximum.accumulate(x) - x)) if len(x) else 0.0
        g_on, g_off = deepen(rec[c0:k_ws]), deepen(rec[c0:k_ws] - dw[c0:k_ws])   # the hold build at the wheel stop excluded
        if g_on >= LR['crawl_deepen'] and g_on > g_off + LR['worse_a']:
          ev.append(_ev('R7', span, tws, 0.0, f'crawl {np.sum(dtt[crawl]):.1f} s at 0.02-0.2 m/s then a wire deepening {g_on:.2f} (OFF {g_off:.2f})', g_on))
    cc = R.get('cc')
    grade = None
    if cc is not None and len(cc):
      c0, c1 = rng(cc, tws - 2.0, tws)
      p = cc[c0:c1, 4]
      p = p[np.isfinite(p)]
      grade = round(float(100.0 * np.tan(np.mean(p))), 1) if len(p) else None
    row['grade'] = grade
    if grade is not None and grade <= LR['downhill'] and st['kind'] == 'stop':
      if rest is not None and rest < LR['downhill_rest'] and dx_close > w:
        ev.append(_ev('R8', span, tws, 0.0, f"downhill {grade} %: rest {rest:.2f} m < 3.8 (OFF {row['rest_off']:.2f})", rest))
      hk = np.flatnonzero((tl > tws) & (Ln['phase'] == 4))
      if len(hk) > 1:
        mv = float(np.sum(inp['v'][hk[1:]] * np.diff(tl[hk])))
        if mv > LR['hold_move'] and float(np.mean(dw[hk])) > LR['worse_a']:
          ev.append(_ev('R8', span, tws, 0.0, f'downhill {grade} %: {mv:.2f} m in HOLD with a hold {np.mean(dw[hk]):.2f} shallower than OFF', mv))
  # H5: gap at first motion (the first command to move: wire > 0 with StopReq clear) vs OFF, before the driver's gas
  if st['kind'] == 'stop':
    ka5 = tl > tws + 0.3
    gas = np.flatnonzero(ka5 & (inp['gas'] > 0))
    t_gas = float(tl[gas[0]]) if len(gas) else np.inf
    s = np.r_[0.0, np.cumsum(inp['v'][1:] * np.diff(tl))]
    gap_cf = inp['gap'] + (s - s[k_ws])   # the gap if the car had stayed at its rest position
    k_rest = _i(tl, tws + 0.3)

    def go(L):
      k = np.flatnonzero(ka5 & (L['wire'] > 0.0) & (L['stopreq'] == 0) & (tl < t_gas))
      return int(k[0]) if len(k) else None

    def false_go(k):
      return bool(inp['lead'][k] and inp['vl'][k] < LR['out_v'] and gap_cf[k] < gap_cf[k_rest] + LR['moved'])
    g_on, g_off = go(Ln), go(Lf)
    row.update(go_on=None if g_on is None else round(float(tl[g_on]), 2), go_off=None if g_off is None else round(float(tl[g_off]), 2),
               h5_dgap=None if g_on is None or g_off is None else round(float(gap_cf[g_on] - gap_cf[g_off]), 2))
    lead_gone = g_off is not None and (not inp['lead'][g_off] or gap_cf[g_off] > gap_cf[k_rest] + LR['moved'] or inp['vl'][g_off] >= LR['out_v'])
    if g_on is None and g_off is not None and lead_gone:
      ev.append(_ev('H5', span, tl[g_off], 0.0, f'no launch command where OFF launches at {tl[g_off]:.2f} (gap {gap_cf[g_off]:.2f} m)'
                    + (f'; the driver launched at {t_gas:.2f}' if np.isfinite(t_gas) else ''), gap_cf[g_off]))
    elif row['h5_dgap'] is not None and row['h5_dgap'] > LR['h5_gap']:
      ev.append(_ev('H5', span, tl[g_on], 0.0, f"gap at first motion {gap_cf[g_on]:.2f} m, {row['h5_dgap']:+.2f} m vs OFF", row['h5_dgap']))
    if g_on is not None and false_go(g_on) and not (g_off is not None and false_go(g_off) and abs(tl[g_off] - tl[g_on]) <= 0.3):
      ev.append(_ev('H5', span, tl[g_on], 0.0, f'false launch: move command toward a stopped lead (gap {gap_cf[g_on]:.2f} m)', gap_cf[g_on]))
  row['rules'] = sorted({e['rule'] for e in ev})
  return row, ev


def line_decide(events):
  """The trial's revert decision from all events of a drive: [(rule, evidence events)]."""
  by = defaultdict(list)
  for e in events:
    by[e['rule']].append(e)
  trips = []
  for r, (_, need) in LINE_RULES.items():
    e = by.get(r, [])
    if r == 'R4':
      big = [x for x in e if x['value'] >= LR['pump']]
      if len(big) >= need or any(x['value'] >= LR['pump_any'] for x in e):
        trips.append((r, big))
    elif need and len(e) >= need:
      trips.append((r, e))
  return trips


def trial_e3(flag, T, base, live, fv, spans, drive, log):
  """E3 (RELEASE_END_STOPPED_LEAD_REHOLD): flag on vs off on the logged plan, the re-hold checks of PLAN section 60."""
  on = drive if live else run_arm(base, {flag: True}, spans, log)
  off = run_arm(base, {flag: False}, spans, log)
  tr = dict(flag=flag, name=T['name'], in_build=fv, mode='live' if live else 'counterfactual', base=base[:10], events=[],
            checks=[], spans_failed=[])
  same_as_drive = True
  for s in spans:
    a, b, c = on.get(s['span']), off.get(s['span']), drive.get(s['span'])
    if not all(isinstance(x, dict) for x in (a, b, c)):
      tr['spans_failed'].append(s['span'])
      continue
    if not live:
      same_as_drive &= len(b['t']) == len(c['t']) and all(np.array_equal(b[k], c[k], equal_nan=True) for k in DR.COLS)
    for e in diff_events(a, b):
      e['span'] = s['span']
      tr['events'].append(e)
    tr['checks'] += [dict(c_, span=s['span']) for c_ in e3_checks(a, b, DR.inputs(DR.frames_for(s)), live)]
  if not live:
    tr['off_equals_drive'] = bool(same_as_drive) and not tr['spans_failed']
  tr['revert'] = [f"REVERT: {flag} = False" for c_ in tr['checks'] if c_['violations']][:1] if live else []
  tr['verdict'] = 'REVERT' if tr['revert'] else 'INCOMPLETE' if tr['spans_failed'] else 'PASS'   # unchecked spans are never a PASS
  return tr


def trial_line(flag, T, base, live, fv, spans, stops, drive, R, log):
  """SANTA_FE_STOP_LINE: planner lockstep flag on and off; the arm that drove (live: on, else: off) replays the logged plan, the
  other one the logged plan + its planner delta. Rules relative to the flag-off arm; per-stop line/band activity."""
  ref, oth = ((base, {}), (base, {flag: False})) if live else ((base, {flag: False}), (base, {flag: True}))
  ref_key = cache_key(*ref)
  p_ref = run_arm(*ref, spans, log, kind='planner')
  p_oth = run_arm(*oth, spans, log, kind='planner')
  l_ref = drive if live else run_arm(*ref, spans, log)
  l_oth = run_arm(*oth, spans, log, kind='delta', ref_key=ref_key)
  tr = dict(flag=flag, name=T['name'], in_build=fv, mode='live' if live else 'counterfactual', base=base[:10], ref_arm=ref_key,
            events=[], stops=[], spans_failed=[], plan_fidelity=[])
  for s in spans:
    pr, po, lr, lx = (x.get(s['span']) for x in (p_ref, p_oth, l_ref, l_oth))
    bad = [x for x in (pr, po, lr, lx) if not isinstance(x, dict)]
    if bad:
      tr['spans_failed'].append((s['span'], str(bad[0])))
      continue
    b = pick_bound(pr, s['lo'])
    Pr, Po = dict(pr[b]), dict(po[b])
    if not np.array_equal(Pr['ns'], Po['ns']):
      tr['spans_failed'].append((s['span'], 'planner ticks differ between the arms'))
      continue
    Pr['t'] = Po['t'] = (Pr['ns'] - pr['origin_ns']) * 1e-9
    tr['plan_fidelity'].append(dict(plan_fidelity(Pr, s['lo']), span=s['span'], bound_ms=b, delta_frames_matched=int(lx['matched']),
                                    frames=len(lx['t'])))
    Pn, Pf, Ln, Lf = (Pr, Po, lr, lx) if live else (Po, Pr, lx, lr)
    inp = DR.inputs(DR.frames_for(s))
    tr['events'] += line_span_events(Pn, Pf, Ln, Lf, inp, s['span'])
    for st in stops:
      if st.get('span') == s['span']:
        row, ev = line_stop(dict(st['m'], id=st['id'], span=s['span']), Pn, Pf, Ln, Lf, inp, R)
        tr['stops'].append(row)
        tr['events'] += ev
  tr['events'].sort(key=lambda e: (e['rule'], e['t']))
  trips = line_decide(tr['events'])
  tr['trips'] = [dict(rule=r, why=LINE_RULES[r][0], evidence=e[:10]) for r, e in trips]
  tr['revert'] = [f'REVERT: {flag} = False'] if live and trips else []
  tr['verdict'] = 'REVERT' if tr['revert'] else 'INCOMPLETE' if tr['spans_failed'] else 'PASS'   # unchecked spans are never a PASS
  return tr


# ==== GAP_AWARE_TERMINAL (cycle_20261009/PLAN.md sections 56-57; WS REST PROPOSAL.md): the creep guard's arm waits for the distance ====
# Per-drive rules on the engaged stopped-lead stops (kind 'stop', a lead at the stop reading <= 0.3 m/s; live: the logged car;
# counterfactual: the logged car is the flag-off world, so only the replay rules decide and the stop rules are LOOK). A stop is 'delayed'
# when the on and off replays differ (command, phase, LongControl state or StopReq) between its service entry and its wheel stop.
# REVERT: a rest < 3.5 m; a delayed stop with a_stop < -0.66 or felt > 2.14 (census p10 / p90) or a plunge (deep300 / deep1000 < -0.60,
# a late grab) on an uncomfortable stop (felt > 1.33 or a_stop < -0.66, the ENTRY comfort thresholds; orchestrator decision PLAN 62,
# 2026-10-17: the creep-wait plunge class is an accepted, open cost while GAT stays on, so a plunge on a stop not felt is LOOK); a new bite
# (the on command deeper than off in the entry window, service entry -0.5..+1.0 s); any difference in HOLD /
# RELEASE after the hold's first 1.0 s (the guarded wire's handover settles there; the hold and the launch must be today's). A delayed
# stop without its landing metrics is LOOK. WATCH: rests > 5 m on more than 10 % of the stops, or a rest > 5 m with >= 0.5 m of planner
# remaining at the wheel stop (the gap the flag exists to close). LOOK, not REVERT (orchestrator 2026-10-12, runner H5: the service's
# gap-growth anchor and the arbiter's room check meet a closer rest, 0.9 % of launches, max +0.62 s): a delayed stop whose release
# (RELEASE or the StopReq clear) comes > 0.3 s after the flag-off replay's; hold / release differences inside that window are explained
# by it. Counterfactual: any REVERT row makes the verdict FAIL (no revert line).
# The plunge window (cycle 2026-10-16 WS TERMINAL, review1016 section 2: 5 of 7 REVERT rows were service entry take-overs with the same
# command in the flag-off replay): deep300 / deep1000 of a delayed stop are measured from its wait start (the first carState frame below
# v_wait after the service entry) to the wheel stop, from the first frame inside it where the flag-off replay's command differs by more
# than `own` (an in-band entry's take-over before that is not the flag's); no such frame = not the flag's ('-' in the table). The stop
# table's own plunge columns are unchanged.
GAT = dict(rest_lo=3.5, a_stop=-0.66, felt=2.14, deep=-0.60, share_hi=0.10, rest_hi=5.0, rem=0.5, lead_v=0.3, bite=(-0.5, 1.0),
           bite_tol=0.01, settle=1.0, late_launch=0.3, launch_s=2.0, v_wait=1.3, own=0.05, cs_gap=0.1)


def trial_gap(flag, T, base, live, fv, spans, stops, drive, R, log):
  on = drive if live else run_arm(base, {flag: True}, spans, log)
  off = run_arm(base, {flag: False}, spans, log)
  tr = dict(flag=flag, name=T['name'], in_build=fv, mode='live' if live else 'counterfactual', base=base[:10], events=[],
            checks=[], stops=[], spans_failed=[])
  hold_rel = [PHASES.index(p) for p in ('HOLD', 'RELEASE')]
  hold_any = [PHASES.index(p) for p in ('RAMP_TO_HOLD', 'HOLD', 'RELEASE')]
  for sp in spans:
    a, b = on.get(sp['span']), off.get(sp['span'])
    if not all(isinstance(x_, dict) for x_ in (a, b)):
      tr['spans_failed'].append(sp['span'])
      continue
    n = min(len(a['t']), len(b['t']))
    t = a['t'][:n]
    dif = ((np.abs(a['wire'][:n] - b['wire'][:n]) > 1e-4) | (a['phase'][:n] != b['phase'][:n]) | (a['stopreq'][:n] != b['stopreq'][:n]) |
           (a['lcs'][:n] != b['lcs'][:n]))
    tr['events'] += [dict(e, span=sp['span']) for e in diff_events(a, b)]
    explained = np.zeros(n, bool)   # a later release of a delayed stop (its closer rest)
    for st in stops:
      m = st['m']
      if (st.get('span') != sp['span'] or st.get('kind') != 'stop' or not m.get('lead_at_stop') or m.get('rest') is None
          or (m.get('vlead_at_stop') or 0.0) > GAT['lead_v']):
        continue
      lo = m.get('t_entry') if m.get('t_entry') is not None else st['t_ws'] - 10.0
      delayed = bool((dif & (t >= lo) & (t <= st['t_ws'])).any())
      if m.get('t_entry') is not None:
        w = (t >= m['t_entry'] + GAT['bite'][0]) & (t <= m['t_entry'] + GAT['bite'][1])
        deeper = w & (a['wire'][:n] < b['wire'][:n] - GAT['bite_tol'])
        if deeper.any():
          tr['checks'].append(dict(rule='new bite (on deeper than off at the service entry)', span=sp['span'],
                                   t=round(float(t[np.argmax(deeper)]), 2), value=round(float(np.min(a['wire'][:n][w] - b['wire'][:n][w])), 3),
                                   verdict='REVERT'))
      rem = float(at(R['lp'], st['t_ws'], 3)) if len(R.get('lp', [])) else None
      # the logged arm line of this approach (live only: the last guard arm from the service entry to the wheel stop)
      line = (next((ln for tl, ln in reversed(R['gat']) if lo - 1.0 <= tl <= st['t_ws']), '-') if R.get('gat') is not None else '?') if live \
        else '-'
      row = dict(id=st['id'], rest=m['rest'], delayed=delayed, line=line, a_stop=m.get('a_stop'), felt=m.get('felt'), deep300=None,
                 deep1000=None, own=False, rem_ws=None if rem is None or not np.isfinite(rem) else round(rem, 2), why=[], verdict='PASS')
      if delayed:
        cs_ = R.get('cs')
        s0, s1 = rng(cs_, lo, st['t_ws']) if cs_ is not None and len(cs_) else (0, 0)
        ct = cs_[s0:s1, 0] if s1 - s0 > 1 else None
        k = np.flatnonzero(cs_[s0:s1, 1] < GAT['v_wait']) if s1 > s0 else []
        t_wait = float(cs_[s0 + k[0], 0]) if len(k) else None
        w = (t >= t_wait) & (t <= st['t_ws']) if t_wait is not None else np.zeros(n, bool)
        # unknown attribution (Astra P2-2) is never "not the flag's": carState must cover the approach without a gap and both arms'
        # commands must be finite in the window, else the row is LOOK
        known = (ct is not None and t_wait is not None and ct[0] - lo <= GAT['cs_gap'] and st['t_ws'] - ct[-1] <= GAT['cs_gap']
                 and float(np.diff(ct).max()) <= GAT['cs_gap'] and bool(np.isfinite(a['wire'][:n][w]).all() and np.isfinite(b['wire'][:n][w]).all()))
        own = np.flatnonzero(w & (np.abs(a['wire'][:n] - b['wire'][:n]) > GAT['own']))
        row['own'] = bool(len(own)) if known else None
        if row['own']:
          row['t_own'] = round(float(t[own[0]]), 2)
          row['deep300'], row['deep1000'] = imu_deep(R, row['t_own'], st['t_ws'])
      if row['rest'] < GAT['rest_lo']:
        row['why'].append(f"rest {row['rest']} < {GAT['rest_lo']}")
      plunge = [f'{k} {row[k]}' for k in ('deep300', 'deep1000') if row[k] is not None and row[k] < GAT['deep']]
      if delayed:
        row['why'] += [f'{k} {row[k]}' for k, lim, deeper_ in (('a_stop', GAT['a_stop'], True), ('felt', GAT['felt'], False))
                       if row[k] is not None and (row[k] < lim if deeper_ else row[k] > lim)]
        if (row['felt'] is not None and row['felt'] > ENTRY['felt']) or (row['a_stop'] is not None and row['a_stop'] < ENTRY['a_stop']):
          row['why'] += plunge
      missing = [k for k in ('a_stop', 'felt') if delayed and row[k] is None] + (['attribution'] if delayed and row['own'] is None else [])
      if row['own'] and row['deep300'] is None and row['deep1000'] is None:   # no IMU (a window shorter than 1 s has no deep1000 pair)
        missing += ['deep300', 'deep1000']
      if row['why']:
        row['verdict'] = 'REVERT' if live else 'LOOK'
      elif missing:
        row['verdict'], row['why'] = 'LOOK', [f"not measured: {', '.join(missing)}"]
      elif plunge:
        row['verdict'], row['why'] = 'LOOK', [f"GAT creep-wait plunge {', '.join(plunge)}, not felt"]
      elif row['rest'] > GAT['rest_hi'] and row['rem_ws'] is not None and row['rem_ws'] >= GAT['rem']:
        row['verdict'], row['why'] = 'WATCH', [f"rest {row['rest']} with {row['rem_ws']} m of plan left"]
      if delayed:
        # the release of each arm: the first RELEASE frame or StopReq clear after the wheel stop
        rel = [next((float(t[k]) for k in np.flatnonzero(t > st['t_ws'])
                     if x_['phase'][k] == PHASES.index('RELEASE') or (x_['stopreq'][k] == 0 and x_['stopreq'][k - 1] == 1)), None)
               for x_ in (a, b)]
        if rel[0] is not None and rel[1] is not None and rel[0] - rel[1] > GAT['late_launch']:
          explained |= (t >= rel[1]) & (t <= rel[0] + GAT['launch_s'])
          row['late_release'] = round(rel[0] - rel[1], 2)
          if row['verdict'] == 'PASS':
            row['verdict'], row['why'] = 'LOOK', [f"closer rest, release +{row['late_release']} s after the flag-off replay"]
      tr['stops'].append(row)
    # HOLD / RELEASE: every frame of either arm, except the first GAT['settle'] s of each hold episode and the window of a delayed stop's
    # later release
    in_hold = np.isin(a['phase'][:n], hold_any) | np.isin(b['phase'][:n], hold_any)
    settled = np.zeros(n, bool)
    for i0, i1 in runs(in_hold):
      settled[i0:i1] = t[i0:i1] > t[i0] + GAT['settle']
    bad = dif & settled & (np.isin(a['phase'][:n], hold_rel) | np.isin(b['phase'][:n], hold_rel))
    if (bad & ~explained).any():
      tr['checks'].append(dict(rule='difference in HOLD / RELEASE', span=sp['span'], t=round(float(t[np.argmax(bad & ~explained)]), 2),
                               value=int((bad & ~explained).sum()), verdict='REVERT'))
  n_hi = sum(r['rest'] > GAT['rest_hi'] for r in tr['stops'])
  tr['share_hi'] = round(n_hi / len(tr['stops']), 2) if tr['stops'] else None
  if tr['share_hi'] is not None and tr['share_hi'] > GAT['share_hi']:
    tr['checks'].append(dict(rule='share of rests > 5 m', span='', t=0.0, value=tr['share_hi'], verdict='WATCH'))
  rev = [r for r in tr['checks'] + tr['stops'] if r['verdict'] == 'REVERT']
  tr['revert'] = [f'REVERT: {flag} = False'] if live and rev else []
  tr['verdict'] = ('REVERT' if tr['revert'] else 'FAIL' if rev else 'INCOMPLETE' if tr['spans_failed'] else
                   'WATCH' if any(r['verdict'] in ('WATCH', 'LOOK') for r in tr['checks'] + tr['stops']) else 'PASS')
  return tr



# ENTRY_COMFORT_CAP per-drive rules (~/.route_sync/work/cyc_1013/entry/PROPOSAL_v2.md, TRIALS; precedence REVERT > LOOK > NOT JUDGED > KEEP).
# The armed cohort = every stopped-lead stop whose on-arm replay armed the cap (drive_replay 'ec': armed or spent after arming), whether or
# not its command differs (a deeper planner / lane can mask it); the command difference only measures the effect. REVERT: any stopped-lead
# rest < 3.0; an armed stop with a_stop < -0.66 or felt > 1.33 (the 86-stop census p10 / p90 of today's drive_report.felt_for, after the
# 0.25 s minimum-span fix: review/felt_probe.json) or whose command peak (entry -> wheel stop) is deeper than the flag-off replay's. LOOK:
# an armed rest < 3.55 (the margin is used: check the predictor), a spend or a lane bind (the on command deeper than -EC_A - 0.02 after
# the arm), any release later than the flag-off replay's or a missing on-arm release (command / state only: closed-loop launch timing
# cannot be judged on a recorded drive), a bookmark on an armed stop, an armed peak not shallower than the flag-off replay's. NOT JUDGED:
# no armed stop, a stop without a rest, an armed stop without a_stop / felt, or (live) the logged car streams missing. KEEP otherwise.
ENTRY = dict(rest_floor=3.0, rest_look=3.55, a_stop=-0.66, felt=1.33, cap=-0.77, tol=0.01, late_launch=0.01)


def trial_entry(flag, T, base, live, fv, spans, stops, drive, R, log, bookmarked=()):
  on = drive if live else run_arm(base, {flag: True}, spans, log)
  off = run_arm(base, {flag: False}, spans, log)
  tr = dict(flag=flag, name=T['name'], in_build=fv, mode='live' if live else 'counterfactual', base=base[:10], checks=[], stops=[],
            spans_failed=[])
  if live and not all(len(R.get(k, [])) for k in ('cs', 'co')):
    tr['checks'].append(dict(rule='logged car streams', span='', t=0.0, value='carState / carOutput missing', verdict='NOT JUDGED'))
  for sp in spans:
    a, b = on.get(sp['span']), off.get(sp['span'])
    if not all(isinstance(x_, dict) for x_ in (a, b)):
      tr['spans_failed'].append(sp['span'])
      continue
    n = min(len(a['t']), len(b['t']))
    t = a['t'][:n]
    for st in stops:
      m = st['m']
      if st.get('span') != sp['span'] or st.get('kind') != 'stop' or not m.get('lead_at_stop') or (m.get('vlead_at_stop') or 0.0) > GAT['lead_v']:
        continue
      row = dict(id=st['id'], rest=m.get('rest'), armed=False, capped=False, a_stop=m.get('a_stop'), felt=m.get('felt'), peak=None, peak_off=None,
                 why=[], verdict='PASS')
      tr['stops'].append(row)
      if row['rest'] is None:
        row['verdict'], row['why'] = 'NOT JUDGED', ['no rest']
        continue
      if row['rest'] < ENTRY['rest_floor']:
        row['why'].append(f"rest {row['rest']} < {ENTRY['rest_floor']}")
      w = (t >= m['t_entry']) & (t <= st['t_ws']) if m.get('t_entry') is not None else np.zeros(n, bool)
      armed = w & (a['ec'][:n] > 0) if 'ec' in a else np.zeros(n, bool)
      look = []
      if armed.any():
        row['armed'] = True
        row['capped'] = bool((w & (a['wire'][:n] > b['wire'][:n] + ENTRY['tol'])).any())
        row['peak'], row['peak_off'] = round(float(a['wire'][:n][w].min()), 3), round(float(b['wire'][:n][w].min()), 3)
        row['why'] += [f'{k} {row[k]}' for k, lim, deeper_ in (('a_stop', ENTRY['a_stop'], True), ('felt', ENTRY['felt'], False))
                       if row[k] is not None and (row[k] < lim if deeper_ else row[k] > lim)]
        if row['peak'] < row['peak_off'] - ENTRY['tol']:
          row['why'].append(f"command peak {row['peak']} deeper than flag-off {row['peak_off']}")
        elif row['peak'] <= row['peak_off'] + ENTRY['tol']:
          look.append(f"armed, peak {row['peak']} not shallower than flag-off {row['peak_off']}")
        if row['rest'] < ENTRY['rest_look']:
          look.append(f"rest {row['rest']} < {ENTRY['rest_look']}")
        if (a['wire'][:n][w & (t >= t[np.argmax(armed)])] < ENTRY['cap']).any():
          look.append('spend or lane bind after the arm')
        if st['id'] in bookmarked:
          look.append('bookmark')
        rel = [next((float(t[k]) for k in np.flatnonzero(t > st['t_ws'])
                     if x_['phase'][k] == PHASES.index('RELEASE') or (x_['stopreq'][k] == 0 and x_['stopreq'][k - 1] == 1)), None)
               for x_ in (a, b)]
        if rel[1] is not None and rel[0] is None:
          look.append('no release on the on arm where the flag-off replay releases')
        elif rel[0] is not None and rel[1] is not None and rel[0] - rel[1] > ENTRY['late_launch']:
          look.append(f'release +{round(rel[0] - rel[1], 2)} s after the flag-off replay')
      if row['why']:
        row['verdict'] = 'REVERT' if live else 'FAIL'
      elif row['armed'] and (row['a_stop'] is None or row['felt'] is None):
        row['verdict'], row['why'] = 'NOT JUDGED', ['not measured: a_stop / felt'] + look
      elif look:
        row['verdict'], row['why'] = 'LOOK', look
  bad = [r for r in tr['stops'] if r['verdict'] in ('REVERT', 'FAIL')]
  tr['revert'] = [f'REVERT: {flag} = False'] if live and bad else []
  unjudged = any(r['verdict'] == 'NOT JUDGED' for r in tr['stops'] + tr['checks'])
  tr['verdict'] = ('REVERT' if tr['revert'] else 'FAIL' if bad else 'INCOMPLETE' if tr['spans_failed'] else
                   'LOOK' if any(r['verdict'] == 'LOOK' for r in tr['stops']) else
                   'NOT JUDGED' if unjudged or not any(r['armed'] for r in tr['stops']) else 'KEEP')
  return tr

# LANDING_LEAD_TOLERANCE per-drive rules (~/.route_sync/work/cyc_1016/capture/PROPOSAL.md; precedence REVERT > LOOK > NOT JUDGED > KEEP).
# A tolerance-eased stop = a stopped-lead stop whose on-arm replay held the landing ease on the tolerance band alone (drive_replay 'land' code
# 2: eased, strict latch False, fail-safe not latched) within 2 s before the wheel stop. REVERT: any stopped-lead rest < 3.0; a
# tolerance-eased stop with a nearer target or an identity change (the 'land' event bit) from its first tolerance frame to the wheel stop;
# a tolerance-eased stop whose rest is closer than its flag-off estimate by > 0.3 m (open loop: the extra travel of the on-arm command over
# the flag-off one, plant gain 1, double-integrated to the wheel stop; an upper bound). LOOK: a tolerance-eased stop whose a_stop is not
# shallower than the flag-off replay's command at the wheel stop (today's landing level), or without an a_stop. KEEP: >= 1
# tolerance-eased stop and no other verdict. NOT JUDGED: no tolerance-eased stop, a stop without a rest.
CAPT = dict(rest_floor=3.0, closer=0.3, window=2.0, tol=0.01)


def trial_capt(flag, T, base, live, fv, spans, stops, drive, R, log):
  on = drive if live else run_arm(base, {flag: True}, spans, log)
  off = run_arm(base, {flag: False}, spans, log)
  tr = dict(flag=flag, name=T['name'], in_build=fv, mode='live' if live else 'counterfactual', base=base[:10], checks=[], stops=[],
            spans_failed=[])
  for sp in spans:
    a, b = on.get(sp['span']), off.get(sp['span'])
    replayed = all(isinstance(x_, dict) and 'land' in x_ for x_ in (a, b))
    if not replayed:
      tr['spans_failed'].append(sp['span'])
    for st in stops:
      m = st['m']
      if st.get('span') != sp['span'] or st.get('kind') != 'stop' or not m.get('lead_at_stop') or (m.get('vlead_at_stop') or 0.0) > GAT['lead_v']:
        continue
      row = dict(id=st['id'], rest=m.get('rest'), a_stop=m.get('a_stop'), felt=m.get('felt'), tol=False, closer=None, cmd_off=None, why=[],
                 verdict='PASS')
      tr['stops'].append(row)
      # every rule reads its own evidence: the measured floor stands without a replay, the replay rules without a measured rest
      if row['rest'] is not None and row['rest'] < CAPT['rest_floor']:
        row['why'].append(f"rest {row['rest']} < {CAPT['rest_floor']}")
      unjudged = ([] if replayed else ['no replay']) + ([] if row['rest'] is not None else ['no rest'])
      look = []
      if replayed:
        n = min(len(a['t']), len(b['t']))
        t = a['t'][:n]
        w = (t >= st['t_ws'] - CAPT['window']) & (t <= st['t_ws'])
        code = a['land'][:n].astype(int)
        held = w & (code & 3 == 2) & (code & 8 == 0)
        if held.any():
          row['tol'] = True
          k0 = int(np.argmax(held))
          ease = w & (t >= t[k0])
          if (code[ease] & 4).any():
            row['why'].append('nearer target / identity change during the tolerance ease')
          dt_ = np.diff(t[ease], prepend=t[k0])
          dv = np.cumsum((a['wire'][:n][ease] - b['wire'][:n][ease]) * dt_)
          row['closer'] = round(float(np.sum(np.maximum(dv, 0.0) * dt_)), 3)
          if row['closer'] > CAPT['closer']:
            row['why'].append(f"rest estimated {row['closer']} m closer than flag-off")
          row['cmd_off'] = round(float(b['wire'][:n][int(np.flatnonzero(w)[-1])]), 3)
          if row['a_stop'] is None:
            look.append('not measured: a_stop')
          elif row['a_stop'] <= row['cmd_off'] + CAPT['tol']:
            look.append(f"a_stop {row['a_stop']} not shallower than the flag-off landing {row['cmd_off']}")
      if row['why']:
        row['verdict'] = 'REVERT' if live else 'FAIL'
      elif unjudged:
        row['verdict'], row['why'] = 'NOT JUDGED', unjudged + look
      elif look:
        row['verdict'], row['why'] = 'LOOK', look
  bad = [r for r in tr['stops'] if r['verdict'] in ('REVERT', 'FAIL')]
  tr['revert'] = [f'REVERT: {flag} = False'] if live and bad else []
  tr['verdict'] = ('REVERT' if tr['revert'] else 'FAIL' if bad else 'INCOMPLETE' if tr['spans_failed'] else
                   'LOOK' if any(r['verdict'] == 'LOOK' for r in tr['stops']) else
                   'NOT JUDGED' if not any(r['tol'] for r in tr['stops']) or any(r['verdict'] == 'NOT JUDGED' for r in tr['stops']) else 'KEEP')
  return tr


# FAST_RELEASE_TO_LANES per-drive rules (cyc_1018/release/PROPOSAL.md A; precedence FAIL > INCOMPLETE > LOOK > NOT JUDGED > KEEP). Cohort = the
# lead stops whose flag-on wire differs from flag-off by > cohort in [t_ws - window, t_ws]. The delivered decel at the wheel stop follows the
# wire lag s earlier (review1018 jup.py: lag 0.47 s, rms 0.03 on 4492.94), so the flag's effect on a_stop is d_stop = (on - off wire) at
# t_ws - lag, and the other arm's a_stop is estimated as a_stop -+ d_stop. FAIL (REVERT when live): a cohort stop with a rest below
# rest_floor, a re-deepening of the flag-on wire after the fast release started (the largest fall below its running max from the first
# differing frame to the wheel stop) > refall that the flag-off wire does not have (by > tol), or d_stop < -tol (a_stop deeper than the
# flag-off estimate). LOOK: d_stop < keep (a_stop not shallower). KEEP: every cohort stop KEEP (a stop without a measured rest = NOT JUDGED).
REL = dict(cohort=0.05, window=3.0, refall=0.20, lag=0.47, tol=0.05, keep=0.01, rest_floor=3.0)


def _refall(t, w, t0, t1):
  m = (t >= t0) & (t <= t1)
  return round(float(np.max(np.maximum.accumulate(w[m]) - w[m])), 3) if m.any() else 0.0


def trial_rel(flag, T, base, live, fv, spans, stops, drive, log):
  on = drive if live else run_arm(base, {flag: True}, spans, log)
  off = run_arm(base, {flag: False}, spans, log)
  tr = dict(flag=flag, name=T['name'], in_build=fv, mode='live' if live else 'counterfactual', base=base[:10], checks=[], stops=[],
            spans_failed=[])
  for sp in spans:
    a, b = on.get(sp['span']), off.get(sp['span'])
    if not all(isinstance(x_, dict) for x_ in (a, b)):
      tr['spans_failed'].append(sp['span'])
      continue
    n = min(len(a['t']), len(b['t']))
    t, wa, wb = a['t'][:n], a['wire'][:n], b['wire'][:n]
    for st in stops:
      m = st['m']
      if st.get('span') != sp['span'] or st.get('kind') != 'stop' or not m.get('lead_at_stop'):
        continue
      w = (t >= st['t_ws'] - REL['window']) & (t <= st['t_ws'])
      d = wa - wb
      if not w.any() or np.max(np.abs(d[w])) <= REL['cohort']:
        continue
      fast = w & (d > REL['cohort'])
      t0 = float(t[fast][0]) if fast.any() else float(st['t_ws'])
      d_stop = round(float(np.interp(st['t_ws'] - REL['lag'], t, d)), 3)
      a_stop = m.get('a_stop')
      row = dict(id=st['id'], rest=m.get('rest'), a_stop=a_stop, felt=m.get('felt'), dwire=round(float(np.max(d[w])), 3), d_stop=d_stop,
                 a_stop_other=None if a_stop is None else round(a_stop - d_stop if live else a_stop + d_stop, 3),
                 refall=_refall(t, wa, t0, st['t_ws']), refall_off=_refall(t, wb, t0, st['t_ws']), why=[], verdict='PASS')
      tr['stops'].append(row)
      if row['rest'] is not None and row['rest'] < REL['rest_floor']:
        row['why'].append(f"rest {row['rest']} < {REL['rest_floor']}")
      if row['refall'] > REL['refall'] and row['refall'] > row['refall_off'] + REL['tol']:
        row['why'].append(f"re-deepening {row['refall']} after the fast release (flag-off {row['refall_off']})")
      if d_stop < -REL['tol']:
        row['why'].append(f"a_stop deeper than flag-off: the command {REL['lag']} s before the stop is {d_stop} below it")
      look = [f"a_stop not shallower than flag-off (command {d_stop} at {REL['lag']} s before the stop)"] if d_stop < REL['keep'] else []
      if row['why']:
        row['verdict'] = 'REVERT' if live else 'FAIL'
      elif row['rest'] is None:
        row['verdict'], row['why'] = 'NOT JUDGED', ['no rest'] + look
      elif look:
        row['verdict'], row['why'] = 'LOOK', look
      else:
        row['verdict'] = 'KEEP'
  bad = [r for r in tr['stops'] if r['verdict'] in ('REVERT', 'FAIL')]
  tr['revert'] = [f'REVERT: {flag} = False'] if live and bad else []
  tr['verdict'] = ('REVERT' if tr['revert'] else 'FAIL' if bad else 'INCOMPLETE' if tr['spans_failed'] else
                   'LOOK' if any(r['verdict'] == 'LOOK' for r in tr['stops']) else
                   'KEEP' if tr['stops'] and all(r['verdict'] == 'KEEP' for r in tr['stops']) else 'NOT JUDGED')
  return tr


# STARTING_BLIP_GUARD per-drive rules (cyc_1018/release/PROPOSAL.md B). FAIL (REVERT when live): a logged stopping -> starting frame at vEgo
# >= v whose command steps up from the frame before by > rise (one frame: no ramp of the service or the legacy chain moves 0.10 in 10 ms;
# carControl and controlsState rows can be one frame apart, so the carControl row nearest the transition (within match_s) and the one
# before it are both read, each against its own predecessor); a launch (the first positive command after >= rest_s at rest) later with
# the flag on than off by > late (flag-off and flag-on onsets paired in time order, each used once). A transition without carControl
# rows within match_s is unjudged (INCOMPLETE). Counted: the flag-off replay's blips, which the guard holds.
BLIP = dict(v=1.2, rise=0.10, late=0.005, rest_v=0.05, rest_s=0.5, match_s=0.006)


def _launches(t, v, w):
  """Onsets of the first positive command after >= rest_s at rest."""
  out, still = [], 0.0
  for k in range(1, len(t)):
    still = still + (t[k] - t[k - 1]) if v[k] <= BLIP['rest_v'] else 0.0
    if w[k] > 0.0 >= w[k - 1] and still >= BLIP['rest_s']:
      out.append(float(t[k]))
  return out


def _blips(t, v, lcs, w):
  k = np.flatnonzero((lcs[1:] == 3) & (lcs[:-1] == 2)) + 1
  return [float(t[i]) for i in k if v[i] >= BLIP['v'] and w[i] > w[i - 1] + BLIP['rise']]


def _late_launches(lo_off, lo_on):
  """Each flag-off launch onset in time order against the next unused flag-on onset from 1 s before it: none within 3 s, or one more
  than late after it, is a later launch."""
  out, j = [], 0
  for x in lo_off:
    while j < len(lo_on) and lo_on[j] < x - 1.0:
      j += 1
    y = lo_on[j] if j < len(lo_on) and lo_on[j] <= x + 3.0 else None
    if y is not None:
      j += 1
    if y is None or y > x + BLIP['late']:
      out.append(dict(t_off=x, t_on=y))
  return out


def trial_blip(flag, T, base, live, fv, spans, drive, R, log):
  on = drive if live else run_arm(base, {flag: True}, spans, log)
  off = run_arm(base, {flag: False}, spans, log)
  tr = dict(flag=flag, name=T['name'], in_build=fv, mode='live' if live else 'counterfactual', base=base[:10], held=[], blips=[], late=[],
            spans_failed=[], missing=[])
  cs = R['cs']
  for sp in spans:
    a, b = on.get(sp['span']), off.get(sp['span'])
    if not all(isinstance(x_, dict) for x_ in (a, b)):
      tr['spans_failed'].append(sp['span'])
      continue
    n = min(len(a['t']), len(b['t']))
    t = a['t'][:n]
    v = at(cs, t, 1)
    tr['held'] += _blips(t, v, b['lcs'][:n], b['wire'][:n])
    if not live:
      tr['blips'] += _blips(t, v, a['lcs'][:n], a['wire'][:n])
    lo_on, lo_off = _launches(t, v, a['wire'][:n]), _launches(t, v, b['wire'][:n])
    tr['late'] += _late_launches(lo_off, lo_on)
  if live:
    ctl, cc = R.get('ctl'), R.get('cc')
    if ctl is None or cc is None or not len(ctl) or not len(cc):
      tr['missing'] = [m_ for m_, x_ in (('lcs', ctl), ('cc', cc)) if x_ is None or not len(x_)]
    else:
      st = ctl[:, 1]
      for i in np.flatnonzero((st[1:] == 3) & (st[:-1] == 2)) + 1:
        t0 = float(ctl[i, 0])
        if at(cs, t0, 1) < BLIP['v']:
          continue
        k = int(np.argmin(np.abs(cc[:, 0] - t0)))
        if k < 2 or abs(cc[k, 0] - t0) > BLIP['match_s'] or not np.isfinite(cc[k - 2:k + 1, 3]).all():
          tr['missing'].append(f'cc at {t0:.2f}')
        elif cc[k, 3] > cc[k - 1, 3] + BLIP['rise'] or cc[k - 1, 3] > cc[k - 2, 3] + BLIP['rise']:
          tr['blips'].append(t0)
  bad = bool(tr['late']) or (live and bool(tr['blips']))
  tr['revert'] = [f'REVERT: {flag} = False'] if live and bad else []
  tr['verdict'] = ('REVERT' if tr['revert'] else 'FAIL' if bad else 'INCOMPLETE' if tr['spans_failed'] or tr['missing'] else 'PASS')
  return tr


def markdown_rel(rep, tr):
  mode = 'LIVE in this build' if tr['mode'] == 'live' else f"no REL drive yet (counterfactual: {tr['base']} flag on vs off)"
  L = [f"- {mode}: {tr['verdict']}" + (f" -- {tr['revert'][0]}" if tr['revert'] else '') + f"; cohort stops {len(tr['stops'])}"]
  if tr['spans_failed']:
    L.append(f"- INCOMPLETE: spans without a replay: {tr['spans_failed']}")
  other = 'flag-off' if tr['mode'] == 'live' else 'flag-on'
  L += ['', f'| stop | rest | wire on - off max | on - off at t_ws - {REL["lag"]} s | re-deepening on / off | a_stop | {other} a_stop (est.) | felt | verdict |',
        '|---|---|---|---|---|---|---|---|---|']
  L += [f"| {r['id']} | {fmt(r['rest'])} | {fmt(r['dwire'])} | {fmt(r['d_stop'])} | {fmt(r['refall'])} / {fmt(r['refall_off'])} | {fmt(r['a_stop'])} | {fmt(r['a_stop_other'])} | " +
        f"{fmt(r['felt'])} | {r['verdict']} {'; '.join(r['why'])} |" for r in tr['stops']]
  return L


NEAR = dict(rest_floor=3.0, far_rest=5.0, window=30.0, stopped_v=1.0, moving_v=0.3, flip_abs=2, flip_per_min=1.0,
            flip_frac=0.10, span_m=4.1, release_search=3.0, launch_late=0.3, launch_gap=0.3)


def near_flips(tid, status, mask):
  ok = mask[1:] & mask[:-1] & (status[1:] > 0.5) & (status[:-1] > 0.5)
  return int(np.sum(ok & (tid[1:] != tid[:-1])))


def near_more_flips(on, off, minutes):
  return on > off + max(NEAR['flip_abs'], NEAR['flip_per_min'] * minutes, NEAR['flip_frac'] * off)


def near_release(arm, t_ws, t_launch):
  lt, ph = arm['lc_t'], arm['lc_phase']
  w = (lt > t_ws) & (lt <= t_launch + NEAR['release_search'])
  hold = np.flatnonzero(w & (ph == PHASES.index('HOLD')))
  out = np.flatnonzero(w & (lt > lt[hold[0]]) & (ph != PHASES.index('HOLD'))) if len(hold) else []
  return float(lt[out[0]]) if len(out) else None


def trial_near(flag, T, base, live, fv, spans, stops, R, log):
  from openpilot.selfdrive.controls.lib.lead_provenance import StoppingLeadAuthority
  on = run_arm(base, {flag: True}, spans, log, kind='radar')
  off = run_arm(base, {flag: False}, spans, log, kind='radar')
  tr = dict(flag=flag, name=T['name'], in_build=fv, mode='live' if live else 'counterfactual', base=base[:10], stops=[], spans_failed=[],
            looks=[], changed=0, changed_stopped=0, certified=0, minutes=0.0, appr_minutes=0.0, flips_on=0, flips_off=0, appr_flips_on=0,
            appr_flips_off=0, log_mismatch=0, unmatched=[])
  for sp in spans:
    a, b = on.get(sp['span']), off.get(sp['span'])
    if not all(isinstance(x, dict) for x in (a, b)) or not np.array_equal(a['ns'], b['ns']):
      tr['spans_failed'].append(sp['span'])
      continue
    t = (a['ns'] - int(a['origin_ns'])) * 1e-9
    eng = (t >= sp['lo']) & (at(R['cc'], t, 2) > 0)
    d_on, d_off = a['rs_l1_dRel'], b['rs_l1_dRel']
    ch = eng & ((a['rs_l1_radarTrackId'] != b['rs_l1_radarTrackId']) | (np.abs(d_on - d_off) > 1e-4))
    stopped = (b['rs_l1_status'] > 0.5) & (np.abs(b['rs_l1_vLead']) < NEAR['stopped_v'])
    appr = eng & stopped & (a['v_ego'] > NEAR['moving_v'])
    tr['changed'] += int(ch.sum())
    tr['changed_stopped'] += int((ch & stopped).sum())
    tr['minutes'] += float(eng.sum()) * 0.05 / 60.0
    tr['appr_minutes'] += float(appr.sum()) * 0.05 / 60.0
    tr['flips_on'] += near_flips(a['rs_l1_radarTrackId'], a['rs_l1_status'], eng)
    tr['flips_off'] += near_flips(b['rs_l1_radarTrackId'], b['rs_l1_status'], eng)
    tr['appr_flips_on'] += near_flips(a['rs_l1_radarTrackId'], a['rs_l1_status'], appr)
    tr['appr_flips_off'] += near_flips(b['rs_l1_radarTrackId'], b['rs_l1_status'], appr)
    if live:
      tr['log_mismatch'] += int(np.sum(eng & ((a['rs_l1_status'] != a['log_l1_status']) | (a['rs_l1_radarTrackId'] != a['log_l1_radarTrackId'])
                                             | (np.abs(d_on - a['log_l1_dRel']) > 1e-4) | (np.abs(a['rs_l1_vLead'] - a['log_l1_vLead']) > 1e-4)
                                             | (np.abs(a['rs_l1_aLeadK'] - a['log_l1_aLeadK']) > 1e-4) | (np.abs(a['rs_l2_dRel'] - a['log_l2_dRel']) > 1e-4))))
    if any(int(x['lc_lead_read']) == 0 or int(x['lc_plan_matched']) == 0 for x in (a, b)):
      tr['unmatched'].append(sp['span'])
    auth = (StoppingLeadAuthority(), StoppingLeadAuthority())
    for k in range(len(t)):
      cert = [x.update(v_ego=float(arm['v_ego'][k]), lead_status=bool(eng[k] and arm['rs_l1_status'][k] > 0.5),
                       lead_d_rel=float(arm['rs_l1_dRel'][k]), lead_track_id=int(arm['rs_l1_radarTrackId'][k]),
                       model_prob=float(arm['rs_l1_modelProb'][k])) for x, arm in zip(auth, (a, b), strict=True)]
      tr['certified'] += bool(eng[k] and cert[0] and not cert[1])
    big = ch & (a['rs_l1_status'] > 0.5) & (b['rs_l1_status'] > 0.5) & (np.abs(d_on - d_off) > NEAR['span_m'])
    tr['looks'] += [f'{x:.2f}: lead moved {d_on[k] - d_off[k]:+.2f} m (outside the 4 m rule)' for k, x in zip(np.flatnonzero(big), t[big], strict=True)]
    left_out = [(f"{s['t_ws']:.2f}", s['t_ws'], None, 'driver-rescued approach', 'look') for s in engaged_stops(R, interrupted=True)
                if sp['lo'] <= s['t_ws'] <= sp['hi']]
    for st in stops:
      m = st['m']
      if st.get('span') != sp['span']:
        continue
      reason = ('not a wheel stop' if st.get('kind') != 'stop' else 'no lead at the wheel stop' if not m.get('lead_at_stop') else
                f"lead {m.get('vlead_at_stop'):+.2f} m/s at the wheel stop" if abs(m.get('vlead_at_stop') or 0.0) >= NEAR['stopped_v'] else None)
      if reason:
        left_out.append((st['id'], st['t_ws'], m.get('rest'), reason, 'unjudged'))
        continue
      t_ws, t_launch = st['t_ws'], m.get('t_launch')
      row = dict(id=st['id'], rest=m.get('rest'), changed=int((ch & (t >= t_ws - NEAR['window']) & (t <= t_ws)).sum()),
                 bookmark=bool(m.get('bookmark')), launch=None, why=[], look=[], unjudged=[])
      tr['stops'].append(row)
      if not len(t) or t[-1] < t_ws or t[np.argmax(t >= sp['lo'])] > t_ws:
        row['unjudged'].append('radar samples do not cover the wheel stop')
      if row['rest'] is None:
        row['unjudged'].append('no rest')
      elif row['rest'] < NEAR['rest_floor']:
        row['why'].append(f"rest {row['rest']} < {NEAR['rest_floor']}")
      elif row['changed'] and row['rest'] > NEAR['far_rest']:
        row['look'].append(f"rest {row['rest']} > {NEAR['far_rest']} after a changed approach")
      harsh = [f'{k} {m[k]}' for k, bad in (('a_stop', lambda x: x <= ENTRY['a_stop']), ('felt', lambda x: x > ENTRY['felt']),
                                             ('deep300', lambda x: x < GAT['deep'])) if m.get(k) is not None and bad(m[k])]
      if row['changed'] and harsh:
        row['look'].append(f"harsh stop after a changed approach: {', '.join(harsh)}")
      last = np.flatnonzero(ch & (t >= t_ws - NEAR['window']) & (t <= t_ws) & (a['rs_l1_status'] > 0.5) & (b['rs_l1_status'] > 0.5))
      if row['rest'] is not None and len(last) and row['rest'] + d_off[last[-1]] - d_on[last[-1]] > NEAR['far_rest']:
        row['look'].append(f"rest {row['rest']} + {d_off[last[-1]] - d_on[last[-1]]:.2f} m to the lead flag off published last "
                           + f"(> {NEAR['far_rest']}: clutter in front of a stopped car reads as its own nearer return)")
      before = (t >= sp['lo']) & (t <= t_ws)
      vision = set(b['rs_l1_radarTrackId'][before & (b['rs_l1_status'] > 0.5) & (b['rs_l1_modelProb'] > 0.0)].astype(int).tolist())
      unseen = sorted(set(a['rs_l1_radarTrackId'][ch & before].astype(int).tolist()) - vision)
      if unseen:
        row['look'].append(f'flag-on lead track {unseen} never vision-matched without the flag (clutter or a real nearer object)')
      if t_launch is not None and row['changed']:
        rel = [near_release(x, t_ws, t_launch) if 'lc_t' in x else None for x in (a, b)]
        if None in rel:
          row['unjudged'].append('no replayed release in both arms')
        else:
          dt = rel[0] - rel[1]
          dgap = float(np.interp(rel[0], a['lc_t'], a['lc_gap_log']) - np.interp(rel[1], a['lc_t'], a['lc_gap_log']))
          row['launch'] = (round(dt, 2), round(dgap, 2))
          if dt > NEAR['launch_late'] or dgap > NEAR['launch_gap']:
            row['why'].append(f'release {dt:+.2f} s, gap {dgap:+.2f} m vs flag-off')
          elif dt > 0.0:
            row['look'].append(f'release {dt:+.2f} s later than flag-off')
      row['verdict'] = (('REVERT' if live else 'FAIL') if row['why'] else 'NOT JUDGED' if row['unjudged'] else 'LOOK' if row['look'] else 'PASS')
    for sid, t_ws, rest, reason, kind in left_out:
      n = int((ch & (t >= t_ws - NEAR['window']) & (t <= t_ws)).sum())
      if n:
        row = dict(id=sid, rest=rest, changed=n, bookmark=False, launch=None, why=[], look=[], unjudged=[], verdict='LOOK' if kind == 'look' else 'NOT JUDGED')
        row[kind].append(f'left out: {reason}')
        tr['stops'].append(row)
  trips = [f"stop {r['id']}: {'; '.join(r['why'])}" for r in tr['stops'] if r['why']]
  if near_more_flips(tr['flips_on'], tr['flips_off'], tr['minutes']):
    trips.append(f"identity flips {tr['flips_on']} vs flag-off {tr['flips_off']} in {tr['minutes']:.1f} engaged min")
  if near_more_flips(tr['appr_flips_on'], tr['appr_flips_off'], tr['appr_minutes']):
    trips.append(f"stopped-lead approach flips {tr['appr_flips_on']} vs flag-off {tr['appr_flips_off']} in {tr['appr_minutes']:.1f} min")
  tr['trips'] = trips
  tr['revert'] = [f"REVERT: {flag} = False ({'; '.join(trips)})"] if live and trips else []
  looks = tr['looks'] + [f"stop {r['id']}: {'; '.join(r['look'])}" for r in tr['stops'] if r['look']]
  looks += [f"{tr['certified']} ticks certified for stopping authority with the flag, not without"] if tr['certified'] else []
  tr['looks'] = looks
  unjudged = [r for r in tr['stops'] if r['unjudged'] and r['changed']]
  tr['verdict'] = ('REVERT' if tr['revert'] else 'FAIL' if trips else 'INCOMPLETE' if tr['spans_failed'] or tr['log_mismatch'] or tr['unmatched'] else
                   'LOOK' if looks else 'NOT JUDGED' if not tr['changed_stopped'] or unjudged else 'KEEP')
  return tr


def markdown_near(rep, tr):
  mode = 'LIVE in this build' if tr['mode'] == 'live' else f"no NEAR drive yet (counterfactual: {tr['base']} flag on vs off)"
  L = [f"- {mode}: {tr['verdict']}" + (f" -- {tr['revert'][0]}" if tr['revert'] else '') +
       f"; changed engaged lead ticks {tr['changed']} (stopped lead {tr['changed_stopped']}), identity flips {tr['flips_on']} vs flag-off " +
       f"{tr['flips_off']} in {tr['minutes']:.1f} engaged min, stopped-lead approach flips {tr['appr_flips_on']} vs {tr['appr_flips_off']}, " +
       f"certified with the flag only {tr['certified']} ticks"]
  if tr['spans_failed'] or tr['log_mismatch'] or tr['unmatched']:
    L.append(f"- INCOMPLETE: spans without a radar re-run {tr['spans_failed']}, flag-on re-run vs log mismatching ticks {tr['log_mismatch']}, "
             + f"spans with no matched controller lead or planner frame {tr['unmatched']}")
  L += [f'- LOOK {x}' for x in tr['looks']]
  L += ['', f"| stop | bookmarked | rest | changed ticks ({NEAR['window']:.0f} s) | release vs flag-off (s, gap m) | verdict |", '|---|---|---|---|---|---|']
  for r in tr['stops']:
    launch = '' if r['launch'] is None else f"{r['launch'][0]:+.2f}, {r['launch'][1]:+.2f}"
    L.append(f"| {r['id']} | {r['bookmark']} | {fmt(r['rest'])} | {r['changed']} | {launch} | "
             + f"{r['verdict']} {'; '.join(r['why'] + r['look'] + r['unjudged'])} |")
  return L


def markdown_blip(rep, tr):
  mode = 'LIVE in this build' if tr['mode'] == 'live' else f"no BLIP drive yet (counterfactual: {tr['base']} flag on vs off)"
  L = [f"- {mode}: {tr['verdict']}" + (f" -- {tr['revert'][0]}" if tr['revert'] else '') +
       f"; blips held (flag-off replay) {len(tr['held'])}, blips with the flag {len(tr['blips'])}, launches later than flag-off {len(tr['late'])}"]
  if tr['spans_failed'] or tr['missing']:
    L.append(f"- INCOMPLETE: spans without a replay {tr['spans_failed']}, streams not logged {tr['missing']}")
  L += [f"- blip with the flag at {x:.2f}" for x in tr['blips']] + [f"- flag-off launch {x['t_off']:.2f}: flag-on " +
                                                                    (f"{x['t_on']:.2f}" if x['t_on'] is not None else 'none within 3 s') for x in tr['late']]
  return L


def markdown_capt(rep, tr):
  mode = 'LIVE in this build' if tr['mode'] == 'live' else f"no CAPT drive yet (counterfactual: {tr['base']} flag on vs off)"
  L = [f"- {mode}: {tr['verdict']}" + (f" -- {tr['revert'][0]}" if tr['revert'] else '') +
       f"; tolerance-eased stops {sum(r['tol'] for r in tr['stops'])} of {len(tr['stops'])}"]
  if tr['spans_failed']:
    L.append(f"- INCOMPLETE: spans without a replay: {tr['spans_failed']}")
  L += ['', '| stop | rest | tolerance-eased | closer than flag-off (est.) | a_stop | flag-off landing | felt | verdict |', '|---|---|---|---|---|---|---|---|']
  L += [f"| {r['id']} | {fmt(r['rest'])} | {r['tol']} | {fmt(r['closer'])} | {fmt(r['a_stop'])} | {fmt(r['cmd_off'])} | {fmt(r['felt'])} | " +
        f"{r['verdict']} {'; '.join(r['why'])} |" for r in tr['stops']]
  return L


def markdown_entry(rep, tr):
  mode = 'LIVE in this build' if tr['mode'] == 'live' else f"no ENTRY drive yet (counterfactual: {tr['base']} flag on vs off)"
  L = [f"- {mode}: {tr['verdict']}" + (f" -- {tr['revert'][0]}" if tr['revert'] else '') +
       f"; armed stops {sum(r['armed'] for r in tr['stops'])} of {len(tr['stops'])} (capped {sum(r['capped'] for r in tr['stops'])})"]
  if tr['spans_failed']:
    L.append(f"- INCOMPLETE: spans without a replay: {tr['spans_failed']}")
  L += ['', '| stop | rest | armed / capped | command peak on / off | a_stop | felt | verdict |', '|---|---|---|---|---|---|---|']
  L += [f"| {r['id']} | {fmt(r['rest'])} | {r['armed']} / {r['capped']} | {fmt(r['peak'])} / {fmt(r['peak_off'])} | {fmt(r['a_stop'])} | {fmt(r['felt'])} | " +
        f"{r['verdict']} {'; '.join(r['why'])} |" for r in tr['stops']]
  return L


def markdown_gap(rep, tr):
  mode = 'LIVE in this build' if tr['mode'] == 'live' else f"no GAT drive yet (counterfactual: {tr['base']} flag on vs off)"
  L = [f"- {mode}: {tr['verdict']}" + (f" -- {tr['revert'][0]}" if tr['revert'] else '') + f"; share of rests > 5 m {tr['share_hi']}"]
  if tr['spans_failed']:
    L.append(f"- INCOMPLETE: spans without a replay: {tr['spans_failed']}")
  L += [f"- {c['verdict']} {c['rule']} ({c['span']} {c['t']}): {c['value']}" for c in tr['checks']]
  L += ['', '| stop | rest | delayed | arm line | a_stop | felt | deep300/1000 from the wait (- = not the flag) | plan left at stop | verdict |',
        '|---|---|---|---|---|---|---|---|---|']
  L += [f"| {r['id']} | {fmt(r['rest'])} | {r['delayed']} | {r.get('line', '-')} | {fmt(r['a_stop'])} | {fmt(r['felt'])} | {fmt(r['deep300'])}/{fmt(r['deep1000'])} | " +
        f"{fmt(r['rem_ws'])} | {r['verdict']} {'; '.join(r['why'])} |" for r in tr['stops']]
  return L


# ==== the defect bundle (cycle_20261009/PLAN.md sections 28-32; deployed 2026-10-11 in 1fec042456) ==========================
# Two arms: on = the drive's commit (a drive without the flags: the reference build, counterfactual) and off = the same code with the
# bundle flags the build has True set False. On a live drive the car rules read the LOGGED car only (sent SCC12 StopReq, controlsState
# longControlState, carControl accel, vEgo for the StopReq gate, vEgoRaw = the wheel speeds for motion, pedals, radar gap, TCS13
# accFaulted): a stream missing from the log makes the rules that read it LOOK and the route INCOMPLETE, never a replay-backed PASS.
# On a counterfactual drive the logged car is the flag-off world: the on arm stands in for StopReq, state and command, the motion and
# fault rules are not checked, and a flag-on gap is an open-loop estimate (LOOK, never a revert). Controller state (service phase,
# ownership, release cause) reads the on arm. Every causal window (gap, launch, release, motion) ends at the first driver
# intervention: gas, brake or loss of longitudinal control. Motion episodes start at rest and run until the motion ends or the driver
# intervenes.
# Attribution by signature, checked against the flags the build runs (anything else is '?' = LOOK): C4 = a service hold or its RELEASE
# in 'stopping' where off is in pid; SR = StopReq clear where off has it set, both arms in 'stopping' (SR only delays a set); C3 = a
# 'starting' frame above vEgoStarting in the event or the 5 frames before it (the reseed follows the transit); a HOLD -> RELEASE where
# off still holds is C2 when production's remembered go can fire (a planner go > 0.2 in the last 0.5 s, the lead pulling now, no go
# this frame), else C6 when its agreed dwell can (0.5 s of lead pull with the planner not braking; a go inside such a dwell would have
# released both arms), else '?'.
BR = dict(gate_v=0.01, rest_v=0.1, v_start=0.1, stopreq_s=1.55, pid_s=0.2, step=0.125, late_s=0.05, rise=0.3, launch_s=8.0, go=0.2,
          keep_s=0.5, stopped_v=0.3, stopped_s=0.5, rehold_s=dict(C2=2.0, C6=3.0), moved=dict(C2=0.3, C6=0.1), motion_s=2.0, gas_s=1.0,
          floor=3.0, after_s=3.0, roll=0.1, pull=0.5, cmd_release=0.3, move_s=1.0, mis_release_s=1.5)
RAMP, HOLD, RELEASE = (PHASES.index(p) for p in ('RAMP_TO_HOLD', 'HOLD', 'RELEASE'))
# the logged streams a live rule reads (rule -> streams) and the flags whose rules read each stream
NEEDS = {'StopReq': ('stopreq',), 'StopReq set': ('stopreq', 'lcs'), 'chatter': ('stopreq',), 'launch': ('stopreq',),
         "'starting' under hold": ('lcs',), 'pid hold': ('lcs',), "'starting' after release": ('lcs',)}
DEPS = {'stopreq': ('C4', 'SR'), 'lcs': ('C4', 'SR', 'C6'), 'fault': ('C4', 'SR')}


def bundle_checks(on, off, car, live, span='', enabled=tuple(BUNDLE)):
  """PLAN section 31 checks on one span. on / off: the replay arms; car: the car on the replay frames (t, v = vEgo, vw = vEgoRaw, gas,
  brake, act, lead, gap, vl, stopreq, lcs, wire, fault or None, stand_in = the streams a live drive did not log); enabled: the bundle
  flags the build runs. -> (diff events with their flags, check rows). A row's verdict is PASS / LOOK / REVERT; 'repeat' marks the
  accepted residual classes (PLAN 30: a release toward a lead that stops again or re-held, 'starting' at rest after a C6 release) that
  revert only when they repeat in a drive."""
  n = min(len(on['t']), len(off['t']), len(car['t']))
  t, v, vw, ph, tg = on['t'][:n], car['v'][:n], car['vw'][:n], on['phase'][:n], on['target'][:n]
  lon, loff, lcar = on['lcs'][:n], off['lcs'][:n], car['lcs'][:n]
  ST, PID, STA = LCS['stopping'], LCS['pid'], LCS['starting']
  sr, w = car['stopreq'][:n] > 0, car['wire'][:n]
  edge = lambda m: np.r_[False, m[1:] & ~m[:-1]]  # noqa: E731
  gas, brake, act = car['gas'][:n] > 0, car['brake'][:n] > 0, car['act'][:n] > 0
  gp, bp = edge(gas), edge(brake)
  drv = gas | brake | ~act   # the driver-intervention boundary
  x = np.r_[0.0, np.cumsum(np.maximum(vw[1:], 0.0) * np.diff(t))]   # wheel travel
  stand_in = set(car.get('stand_in', ()))
  rows = []

  def row(flag, rule, k, verdict, what, value=None, **kw):
    miss = sorted(set(NEEDS.get(rule, ())) & stand_in)
    if miss and verdict != 'LOOK':   # a live rule never passes or reverts on a replay stand-in for a stream the drive did not log
      verdict, what = 'LOOK', what + f" (not logged: {', '.join(miss)})"
    rows.append(dict(flag=flag, rule=rule, span=span, t=round(float(t[min(k, n - 1)]), 2), verdict=verdict, what=what,
                     value=None if value is None else round(float(value), 3), **kw))

  def until(k, s):
    return min(_i(t, t[k] + s) + 1, n)

  def end_at(k, m=None):   # the first frame >= k where m holds or the driver intervenes (n: none in the span)
    j = np.flatnonzero(drv[k:] | (m[k:] if m is not None else False))
    return k + int(j[0]) if len(j) else n

  def travel(k, j):
    return float(x[min(j, n - 1)] - x[k])
  # releases and their causes (production's conditions; a disabled flag cannot be the cause)
  pull = (car['lead'][:n] > 0) & (car['vl'][:n] - np.r_[v[:1], v[:-1]] > BR['pull'])   # the frame's command has not moved the car yet
  rel = [k for k in np.flatnonzero((ph[1:] == RELEASE) & np.isin(ph[:-1], (RAMP, HOLD))) + 1 if off['phase'][k] in (RAMP, HOLD)]
  cause = {}
  for k in rel:
    back = (t >= t[k] - BR['keep_s'] - 0.011) & (t < t[k])   # one frame of tolerance: frame times vs the service clock
    dwell = (t > t[k] - BR['keep_s'] + 0.02) & (t <= t[k])
    c2 = 'C2' in enabled and pull[k] and 0.0 < tg[k] <= BR['go'] and bool(np.any(tg[back] > BR['go']))
    c6 = 'C6' in enabled and bool(np.all(pull[dwell] & (tg[dwell] > 0.0)))
    # a go inside a full pull dwell releases both arms (production's planner go), so an on-only release after a go is C2's
    cause[k] = 'C2' if c2 else 'C6' if c6 else '?'
  dw = on['wire'][:n] - off['wire'][:n]
  # a brake command of both arms at rest moves neither car: no travel difference (the off arm's hold command is not a head start)
  dwm = np.where((vw < BR['rest_v']) & (on['wire'][:n] <= 0) & (off['wire'][:n] <= 0), 0.0, dw)
  own = np.r_[False, on['owning'][:n - 1] > 0]   # owned on the previous frame (an owned 'starting' transit)
  events = diff_events(on, off)
  for e in events:
    a, b = _i(t, e['t0']), _i(t, e['t1']) + 1
    s, s3 = slice(a, b), slice(max(a - 5, 0), b)   # C3: the on arm's owned 'starting' frame or the 5 frames before (its reseed follows it)
    masks = (('C4', s, np.isin(ph[s], (RAMP, HOLD, RELEASE)) & (lon[s] == ST) & (loff[s] == PID)),
             ('SR', s, (on['stopreq'][s] == 0) & (off['stopreq'][s] == 1) & (lon[s] == ST) & (loff[s] == ST)),
             ('C3', s3, (lon[s3] == STA) & own[s3] & (v[s3] > BR['v_start'])))
    sig = {f for f, _, m in masks if np.any(m)}
    rc = {cause[k] for k in rel if a <= k < b}
    fl = (sig & set(enabled)) | rc
    e['flags'] = sorted(fl | ({'?'} if sig - set(enabled) else set())) or ['?']
    if '?' in e['flags']:
      row('?', 'attribution', a, 'LOOK', f"cause unresolved (signatures {sorted(sig)}, release causes " +
          f"{[cause[k] for k in rel if a <= k < b]}, enabled {sorted(enabled)})")
    # every drive: no gap under the floor that the flag-off world would not have; no takeover right after the event
    kr = min((k for k in rel if a <= k < b), default=None)   # a release's window ends at the driver input after the release
    lo, hi = _i(t, e['t0'] - 0.5), min(until(b - 1, BR['after_s']), end_at(a if kr is None else kr))
    ld = car['lead'][lo:hi] > 0
    if hi > lo and ld.any():
      dt_ = np.diff(t[lo:hi], prepend=t[lo])
      dxi, gap = np.cumsum(np.cumsum(dwm[lo:hi] * dt_) * dt_), car['gap'][lo:hi]   # open-loop travel difference on - off
      j2 = lv = []
      if live and kr is not None:   # the off arm's own release counts only before the logged car moves (then it replays the on car:
        mv1 = np.flatnonzero(v[kr:hi] > v[kr] + BR['gate_v'])   # the planner reacts to vEgo rising, before vEgoRaw reaches rest_v)
        lv = np.flatnonzero(~np.isin(off['phase'][kr:hi], (RAMP, HOLD)))
        j2 = lv[lv <= mv1[0]] if len(mv1) else lv
      if len(j2):   # flag off releases the same hold later: after the release its car is the logged car delayed by that much
        tt = t[lo:hi]
        xs = np.where(tt < t[kr], x[lo:hi], np.interp(np.maximum(tt - (t[kr + j2[0]] - t[kr]), t[kr]), t, x))
        g_on, g_off = float(np.min(gap[ld])), float(np.min((gap + x[lo:hi] - xs)[ld]))
      elif live:   # the log is the on world; flag off was dxi behind it, at most the travel since the change (x_off >= its start); an off
        # arm that leaves the hold only after the logged car moved replays the on car, not its own go: today's car holds at rest
        dx = np.maximum(x[lo:hi] - x[lo if kr is None else kr], 0.0)
        g_on, g_off = float(np.min(gap[ld])), float(np.min((gap + (dx if len(lv) else np.minimum(dxi, dx)))[ld]))
      else:      # the log is the off world; the on world is an open-loop estimate
        g_on, g_off = float(np.min((gap - dxi)[ld])), float(np.min(gap[ld]))
      if g_on < BR['floor'] <= g_off:
        # the flags whose frames carry the command difference that moved the car (a release moves it; C4 / SR change state only)
        mover = rc | {f for f, sl, m in masks if f in enabled and np.any(m & (dwm[sl] > 1e-4))}   # only a higher command moves it closer
        for f in sorted(mover & set(e['flags'])) or e['flags']:
          row(f, 'gap floor', a, 'REVERT' if live and f != '?' else 'LOOK', f'gap {g_on:.2f} m < 3.0, flag off {g_off:.2f} m' +
              ('' if live else ' (counterfactual: flag-on gap is an open-loop estimate)'), g_on)
    tk = bp[a:until(b - 1, BR['gas_s'])].copy()   # a brake press up to 1 s after the event, a gas press in its first 1 s
    tk[:until(a, BR['gas_s']) - a] |= gp[a:until(a, BR['gas_s'])]
    k = np.flatnonzero(tk) if np.any(np.abs(dw[s]) > 1e-4) or np.any(on['stopreq'][s] != off['stopreq'][s]) else []   # felt events only
    if len(k):
      what = 'brake' if bp[a + k[0]] else 'gas'
      for f in e['flags']:
        row(f, 'takeover', a + k[0], 'LOOK', f'driver {what} {t[a + k[0]] - t[a]:.2f} s into the event')

  def flags_at(t0, t1):
    return sorted({f for e in events if e['t0'] <= t1 and e['t1'] >= t0 for f in e['flags']} - {'?'})
  # service holds at rest: C4 (StopReq, no 'starting', no pid hold) and the launch after every hold
  hold = np.isin(ph, (RAMP, HOLD)) & (v < BR['rest_v']) & ~drv
  for h0, h1 in runs(hold):
    c4 = 'C4' in enabled and bool(np.any((lon[h0:h1] == ST) & (loff[h0:h1] == PID)))
    if 'C4' in enabled:
      for i0, _ in runs(lcar[h0:h1] == STA):
        k = h0 + i0
        today = bool(np.any(loff[max(k - 5, 0):k + 6] == STA))   # flag off has it too: today's, not the bundle's
        bad = bool(car['lead'][k] and car['vl'][k] < BR['stopped_v']) and not today
        row('hold' if today else 'C4', "'starting' under hold", k, 'PASS' if today else 'REVERT' if bad else 'LOOK',
            "'starting' at rest under a service hold" + (' (flag off too)' if today else ' behind a stopped lead' if bad else ''))
      for i0, i1 in runs(lcar[h0:h1] == PID):
        if t[h0 + i1 - 1] - t[h0 + i0] > BR['pid_s']:
          row('C4', 'pid hold', h0 + i0, 'LOOK', f'service hold at rest in pid for {t[h0 + i1 - 1] - t[h0 + i0]:.2f} s', t[h0 + i1 - 1] - t[h0 + i0])
    g = np.flatnonzero(v[h0:h1] < BR['gate_v'])
    if len(g):
      kg = h0 + g[0]
      ks = np.flatnonzero(sr[kg:h1])
      d = float(t[kg + ks[0]] - t[kg]) if len(ks) else None
      if c4 or d is not None or t[h1 - 1] - t[kg] >= BR['stopreq_s']:
        ok = d is not None and d <= BR['stopreq_s']
        row('C4' if c4 else 'hold', 'StopReq', kg, 'PASS' if ok or not c4 else 'LOOK',
            (f'StopReq {d:.2f} s after the hold reached vEgo < 0.01' if d is not None else f'no StopReq in {t[h1 - 1] - t[kg]:.2f} s') +
            (' (C4 hold)' if c4 else ''), d)
    elif c4:
      row('C4', 'StopReq', h0, 'PASS', f'C4 hold at rest {t[h1 - 1] - t[h0]:.2f} s, vEgo never below 0.01 (no StopReq gate)')
    # launch: the car's first move command (wire > 0, StopReq clear; live: logged and sent) and its rise to 0.3 vs the off arm, then the
    # first wheel motion (flag off has no physical launch: a late motion is LOOK); all before the driver intervenes
    kc = end_at(h0)
    ke = min(until(h1 - 1, BR['launch_s']), kc)

    def first(m, ke=ke, h0=h0):
      k = np.flatnonzero(m[h0:ke])
      return float(t[h0 + k[0]]) if len(k) else None
    go_on, go_off = first((w > 0) & ~sr), first((off['wire'][:n] > 0) & (off['stopreq'][:n] == 0))
    up_on, up_off = first(w >= BR['rise']), first(off['wire'][:n] >= BR['rise'])
    if go_off is None:
      continue
    # a window the driver cut before the on-side launch: the cut time bounds the on side from below (later than that = really late;
    # within late_s of the flag-off launch = not judged slower)
    tc = float(t[kc]) if kc == ke and kc < n else None
    g_on, u_on = go_on if go_on is not None else tc, up_on if up_on is not None else tc
    late = min(max(np.inf if g_on is None else g_on - go_off,
                   -np.inf if up_off is None else np.inf if u_on is None else u_on - up_off), 99.0)
    bad = late > BR['late_s']
    fl = ['C4'] if c4 else (flags_at(go_off - 0.5, go_on if go_on is not None else t[ke - 1]) or ['?']) if bad else ['hold']
    pg = first(tg > BR['go'])
    hidden = tc is not None and (go_on is None or (up_on is None and up_off is not None))   # the cut hides the on-side launch
    for f in fl:
      row(f, 'launch', _i(t, go_off), ('LOOK' if f == '?' else 'REVERT') if bad else 'LOOK' if hidden else 'PASS',
          f"planner go {fmt(pg)}, first move command on/off {fmt(go_on)}/{go_off:.2f}, rise to {BR['rise']} on/off {fmt(up_on)}/{fmt(up_off)}" +
          (f', driver input at {tc:.2f}' if tc is not None and (go_on is None or up_on is None) else ''), late)
    mv = first(vw > BR['rest_v'])
    if live and not bad and (mv is not None or t[ke - 1] - go_off >= BR['move_s']) and (mv is None or mv - go_off > BR['move_s']):
      fm = 'C4' if c4 else (flags_at(t[h0], go_off) or ['hold'])[0]   # a hold no flag acted on: today's launch (info)
      row(fm, 'first motion', _i(t, go_off), 'LOOK', f'first wheel motion {fmt(mv)}, {BR["move_s"]} s after the flag-off move ' +
          f'command {go_off:.2f} (no flag-off physical launch to compare)', None if mv is None else mv - go_off)
  # C2 / C6 releases: the lead stopping again (with the car's motion, re-hold or not), a re-hold, gas, 'starting' after a C6 release
  for k in rel:
    f = cause[k]
    hard = 'REVERT' if f != '?' else 'LOOK'
    wr = until(k, BR['rehold_s'].get(f, 3.0))
    we = min(wr, end_at(k + 1))
    # a re-hold is the service braking toward a hold again (a glide behind a moving lead is normal following, not a re-hold)
    rh = np.flatnonzero(np.isin(ph[k + 1:we], (PHASES.index('PRE_STOP_EASE'), RAMP, HOLD)))
    k_rh = k + 1 + int(rh[0]) if len(rh) else None
    # the lead's stop is a fact about the lead: observed without the driver cut, a stop that begins in the window for its full 0.5 s
    # (radard adds the current vEgo to a 0.15 s old relative speed: corrected, so braking behind a moving lead is no stop), and only a
    # stop that begins before the driver's first input + 0.3 s (after it the driver drives); its onset (where the uncorrected reading
    # fell under 0.3 m/s: the correction can split one stop when the car stops hard) splits a mis-release (within 1.5 s) from a queue
    # creep (the lead departed and stopped again later; the car follows a creeping queue and stops again)
    lw = until(k, BR['rehold_s'].get(f, 3.0) + BR['stopped_s'])
    kd = end_at(k + 1)
    w0 = min(wr, _i(t, t[kd] + 0.3) + 1 if kd < n else n)
    vlc = car['vl'][k:lw] - (v[k:lw] - v[np.searchsorted(t, t[k:lw] - 0.15)])
    raw = runs(car['vl'][k:lw] < BR['stopped_v'])
    onsets = [t[k + next((a for a, b in raw if a <= j0 < b), j0)] - t[k] for j0, j1 in runs((car['lead'][k:lw] > 0) & (vlc < BR['stopped_v']))
              if k + j0 < w0 and t[k + j1 - 1] - t[k + j0] >= BR['stopped_s']]
    stops = any(o <= BR['mis_release_s'] for o in onsets)
    later = next((o for o in onsets if o > BR['mis_release_s']), None)
    ko = np.flatnonzero(~np.isin(off['phase'][k:until(k, 0.25)], (RAMP, HOLD)))   # flag off releases it too (< 0.25 s later)
    if len(ko):
      hard = 'LOOK'
    moved = None
    if live:   # from rest until the car rests again after moving, or the driver intervenes
      again = np.zeros(n, bool)
      again[k + 1:] = (vw[k + 1:] < BR['rest_v']) & np.maximum.accumulate(vw[k:] > BR['rest_v'])[:-1]
      moved = travel(k, end_at(k, again))
    what = f"{f} release (lead {car['vl'][k]:.2f} m/s at {car['gap'][k]:.2f} m" + (f', flag off {t[k + ko[0]] - t[k]:.2f} s later' if len(ko) else '') + ')'
    tail = (f', re-hold {t[k_rh] - t[k]:.2f} s later' if k_rh is not None else '') + (f', car moved {moved:.2f} m' if live else '')
    bad = live and moved > BR['moved'].get(f, 0.1)
    if stops:
      row(f, 'lead stops again', k, hard if bad else 'LOOK', f'{what}: the lead stopped again' + tail, moved,
          repeat=None if bad else 're-hold')
    elif later is not None and (k_rh is None or t[k_rh] - t[k] >= later):   # a re-hold before the lead stops is a re-hold
      row(f, 'lead stops later', k, 'LOOK', f'{what}: the lead stopped again {later:.2f} s after the release (queue creep)' + tail, moved)
    elif k_rh is not None:   # C2's rule: a re-hold after car motion > 0.3 m reverts (motion up to the re-hold); C6's needs a stop
      bad = live and f == 'C2' and travel(k, min(k_rh, end_at(k, again))) > BR['moved']['C2']
      row(f, 're-hold', k_rh, hard if bad else 'LOOK', f'{what}: re-hold while the lead moves' + tail, t[k_rh] - t[k],
          repeat=None if bad else 're-hold')
    else:
      row(f, 'release', k, 'PASS', f'{what}: the lead keeps moving' + tail)
    if f == 'C6' and live:
      m2 = min(until(k, BR['motion_s']), end_at(k + 1))   # no motion before 2 s or before the driver had to act: a no-op release
      if k_rh is None and not np.any(vw[k:m2] > BR['rest_v']):
        row(f, 'no motion', k, 'LOOK', f'{what}: no wheel motion within 2 s' + (f' (driver input at {t[m2]:.2f})' if m2 < until(k, BR['motion_s']) else ''))
      if np.any(gas[k:until(k, BR['gas_s'])]):
        row(f, 'gas', k, 'LOOK', f'{what}: driver gas within 1 s')
    if f == 'C6':
      st = np.flatnonzero((lcar[k:we] == STA) & (vw[k:we] < BR['rest_v']))
      if len(st):
        k0 = k + int(st[0])
        creep = travel(k0, end_at(k0, lcar != STA)) if live else None   # the whole 'starting' episode from rest
        bad = creep is not None and creep > BR['roll']
        row(f, "'starting' after release", k0, 'REVERT' if bad else 'LOOK', f"{what}: 'starting' at rest {t[k0] - t[k]:.2f} s later" +
            (f', creep {creep:.2f} m' if creep is not None else ''), creep, repeat=None if bad else 'starting')
  # C3: owned 'starting' transits on a rolling approach, the car's one-frame command step (a gas press is the driver's override)
  if 'C3' in enabled:
    for k in np.flatnonzero((lon == STA) & np.r_[False, on['owning'][:n - 1] > 0] & (v > BR['v_start']) & ~gas):
      step = max(abs(w[k] - w[k - 1]), abs(w[min(k + 1, n - 1)] - w[k]))
      row('C3', 'owned transit', k, 'REVERT' if step > BR['step'] else 'PASS', f'one-frame command step {step:.3f}' +
          ('' if on['owning'][k] else ' (the owned frame was lost)'), step)
  # SR: from the gate (stopping at vEgo < 0.01, no StopReq) or a re-hold after a release (RELEASE -> RAMP_TO_HOLD / HOLD at rest,
  # where the car may still crawl) until StopReq, the end of stopping, a release command or the driver: set within 1.5 s; a hold that
  # rolls unset reverts; no new chatter
  if 'SR' in enabled:
    done = 0   # every unset episode of a 'stopping' run at rest (a command rise ends one; the next settle or re-hold starts another)
    reh = np.zeros(n, bool)   # a re-hold: the first RAMP_TO_HOLD / HOLD frame after a RELEASE whose command is not a release command
    for k in np.flatnonzero(np.isin(ph[1:], (RAMP, HOLD)) & (ph[:-1] == RELEASE)) + 1:
      j = np.flatnonzero(w[k:] <= 0)
      if len(j) and np.all(np.isin(ph[k:k + j[0] + 1], (RAMP, HOLD))):
        reh[k + j[0]] = True
    for j0, i1 in runs((lcar == ST) & (v <= BR['rest_v']) & ~drv):
      for i0 in j0 + np.flatnonzero(((v[j0:i1] < BR['gate_v']) | reh[j0:i1]) & ~sr[j0:i1] & (ph[j0:i1] != RELEASE)):
        if i0 < done:
          continue
        e_ = end_at(i0, sr | (lcar != ST) | (w >= w[i0] + BR['cmd_release']) | (w > 0))
        done = max(e_, i0 + 1)
        d = float(t[e_] - t[i0]) if e_ < n and sr[e_] else None
        # an unset hold that rolls reverts, even if StopReq comes in time; after a re-hold, from the frame its command stops falling
        # (the motion while it falls is the release's)
        fall = np.flatnonzero(np.diff(w[i0:e_]) >= 0) if reh[i0] else [0]
        roll = travel(i0 + int(fall[0]) if len(fall) else e_, e_) if live else None
        if roll is not None and roll > BR['roll']:
          row('SR', 'StopReq set', i0, 'REVERT', f"{'no StopReq' if d is None else f'StopReq {d:.2f} s'} after settling, car rolled {roll:.2f} m", d)
        elif d is not None and d <= BR['stopreq_s']:
          row('SR', 'StopReq set', i0, 'PASS', f'StopReq {d:.2f} s after settling', d)
        elif t[min(e_, n - 1)] - t[i0] >= BR['stopreq_s']:
          row('SR', 'StopReq set', i0, 'LOOK', f"{'no StopReq' if d is None else f'StopReq {d:.2f} s'} after settling" +
              (f', car rolled {roll:.2f} m' if roll is not None else ''), d)

    def chatter(s):
      return [a for a, b in SG.chatter(dict(stopreq=s.astype(int), t=t, v_true=v), 0, n, rest_v=BR['rest_v'])
              if not drv[_i(t, a - 0.5):_i(t, b + 0.5) + 1].any()]
    off_ch = chatter(off['stopreq'][:n] > 0)
    for c in chatter(sr):
      if not any(abs(c - y) <= 0.1 for y in off_ch):
        row('SR', 'chatter', _i(t, c), 'LOOK', 'StopReq clear -> set at rest within 1 s (flag off not)')
  # ACC fault while engaged: a new one in a C4 hold / at a stop reverts; one already active at the span start has an unknown onset
  if car['fault'] is not None:
    fa = np.nan_to_num(car['fault'][:n]) > 0.5

    def fault_flags(sl):
      return [f for f, m in (('C4', (lon[sl] == ST) & (loff[sl] == PID)), ('SR', lcar[sl] == ST)) if f in enabled and np.any(m)]
    for k in np.flatnonzero(edge(fa)):
      if act[_i(t, t[k] - 1.0):k + 1].any():
        f = (fault_flags(slice(_i(t, t[k] - 1.0), k + 1)) or ['?'])[0]
        row(f, 'ACC fault', k, 'REVERT' if f != '?' else 'LOOK', 'TCS13 accFaulted' + (' in a C4 hold' if f == 'C4' else ' at a stop' if f == 'SR' else ''))
    if fa[0] and act[0]:
      for f in fault_flags(slice(0, runs(fa)[0][1])) or ['?']:
        row(f, 'ACC fault', 0, 'LOOK', 'TCS13 accFaulted already active at the span start (onset and cause unknown)')
  return events, rows


def covers(arr, t, gap=0.5):
  """A logged stream (rows [t, ...]) has a sample within `gap` s of every time in t (the engaged frames the rules read)."""
  if not len(t):
    return True
  if arr is None or not len(arr):
    return False
  ts = arr[:, 0]
  j = np.clip(np.searchsorted(ts, t), 1, max(len(ts) - 1, 1))
  return bool(np.all(np.minimum(np.abs(ts[np.minimum(j, len(ts) - 1)] - t), np.abs(ts[j - 1] - t)) <= gap))


def bundle_windows(R):
  """Bundle events the stop census can miss: logged 'starting' frames of engaged driving above vEgoStarting (C3's rolling transit) and
  accFaulted onsets while engaged. -> [route time] (replay_spans windows them like takeovers)."""
  cs, cc, ctl, ca = R.get('cs'), R.get('cc'), R.get('ctl'), R.get('car')
  if cs is None or cc is None or ctl is None or not (len(cs) and len(cc) and len(ctl)):
    return []
  t = ctl[:, 0]
  out = t[(ctl[:, 1] == LCS['starting']) & (at(cs, t, 1) > BR['v_start']) & (at(cc, t, 2) > 0.5)].tolist()
  if ca is not None and len(ca):
    fa = ca[:, 1] > 0.5
    out += [float(ca[j, 0]) for j in np.flatnonzero(np.r_[fa[:1], fa[1:] & ~fa[:-1]])
            if at(cc, ca[j, 0], 2) > 0.5 or at(cc, ca[j, 0] - 1.0, 2) > 0.5]
  return sorted(out)


def bundle_decide(rows):
  """Per flag: REVERT on a REVERT row or a residual class that repeats in the drive, LOOK on a LOOK row, else PASS ('?' never reverts)."""
  out = {}
  for f in list(BUNDLE) + ['?']:
    rs = [r for r in rows if r['flag'] == f]
    rep = defaultdict(int)
    for r in rs:
      if r['verdict'] == 'LOOK' and r.get('repeat'):
        rep[r['repeat']] += 1
    rev = any(r['verdict'] == 'REVERT' for r in rs) or any(c >= 2 for c in rep.values())   # '?' rows are LOOK rows only
    out[f] = 'REVERT' if rev else 'LOOK' if any(r['verdict'] == 'LOOK' for r in rs) else 'PASS'
  return out


def trial_bundle(key, T, base, live, fv, spans, drive, R, log):
  """The defect bundle: on arm vs off arm (the build's bundle flags False), events per flag and the section-31 checks."""
  offf = {f: False for f in T['flags'] if (fv.get(f) if live else DR.flag_value(base, f)) is True}
  enabled = tuple(s for s, f in BUNDLE.items() if f in offf)
  on = drive if live else run_arm(base, {}, spans, log)
  off = run_arm(base, offf, spans, log)
  sc, ctl, cs, ca = R.get('scc12'), R.get('ctl'), R['cs'], R.get('car')
  missing = [m for m, x_ in (('stopreq', sc), ('lcs', ctl), ('fault', ca)) if live and (x_ is None or not len(x_))]
  tr = dict(flag=key, name=T['name'], in_build=fv, mode='live' if live else 'counterfactual', base=base[:10], off_flags=sorted(offf),
            events=[], checks=[], spans_failed=[], missing=missing, missing_spans=[])
  same_as_drive = True   # None: the drive's own build has no replay (an older replay API), identity unknown
  for s in spans:
    a, b, c = on.get(s['span']), off.get(s['span']), drive.get(s['span'])
    if not all(isinstance(x_, dict) for x_ in (a, b)):   # counterfactual: the drive's own replay only feeds the identity line
      tr['spans_failed'].append(s['span'])
      continue
    if not live and same_as_drive is not None:
      same_as_drive = None if not isinstance(c, dict) else same_as_drive and len(b['t']) == len(c['t']) and \
        all(np.array_equal(b[k], c[k], equal_nan=True) for k in DR.COLS)
    inp = DR.inputs(DR.frames_for(s))
    t = inp['t']
    # a stream must cover this span (a time gap or a segment scanned without it is missing here, never read stale)
    ms = missing + [m for m, x_ in (('stopreq', sc), ('lcs', ctl), ('fault', ca))
                    if live and m not in missing and not covers(x_, t[inp['act'] > 0])]
    if len(ms) > len(missing):
      tr['missing_spans'].append(dict(span=s['span'], streams=ms[len(missing):]))
      tr['checks'] += [dict(flag=f, rule='not logged', span=s['span'], t=round(float(t[0]), 2), verdict='LOOK', value=None,
                            what=f'{m} not covered on engaged frames of this span (a log gap' +
                                 (", or a scan from before 2026-10-11: delete the route's scan files to rescan)" if m == 'fault' else ')'))
                       for m in ms[len(missing):] for f in DEPS[m] if f in enabled]
    lg = live and 'stopreq' not in ms, live and 'lcs' not in ms
    car = dict(inp, vw=at(cs, t, 6), stopreq=at(sc, t, 2) if lg[0] else a['stopreq'], lcs=at(ctl, t, 1) if lg[1] else a['lcs'],
               wire=inp['rec'] if live else a['wire'], fault=at(ca, t, 1) if live and 'fault' not in ms else None, stand_in=ms)
    ev, rows = bundle_checks(a, b, car, live, s['span'], enabled)
    tr['events'] += [dict(e, span=s['span']) for e in ev]
    tr['checks'] += rows
  tr['checks'] += [dict(flag=f, rule='not logged', span='', t=0.0, verdict='LOOK', value=None,
                        what=f"{m} missing from this drive's scan" + (" (a scan from before 2026-10-11 lacks accFaulted: delete the route's " +
                             'scan files to rescan)' if m == 'fault' else '') + ': its rules are unchecked') for m in missing for f in DEPS[m] if f in enabled]
  if not live:
    tr['off_equals_drive'] = None if same_as_drive is None else bool(same_as_drive) and not tr['spans_failed']
  tr['decision'] = bundle_decide(tr['checks'])
  rev = [f for f in BUNDLE if tr['decision'][f] == 'REVERT']
  tr['trips'] = [dict(rule=f, evidence=[r for r in tr['checks'] if r['flag'] == f and r['verdict'] != 'PASS']) for f in rev]
  tr['revert'] = [f'REVERT: {BUNDLE[f]} = False ({f})' for f in rev] if live else []
  tr['verdict'] = ('REVERT' if tr['revert'] else 'INCOMPLETE' if tr['spans_failed'] or missing or tr['missing_spans'] else
                   'LOOK' if 'LOOK' in tr['decision'].values() else 'PASS')
  return tr


def stop_can(R, lo, hi):
  """0x472 powertrain torque q (signed 13 bit: + creep, - regen) in [lo, hi] (route time) from the rlog segments covering it."""
  from openpilot.tools.stopping.review.triage_one import read_events
  out = []
  for seg in R['segments']:
    d = np.load(WORK / 'scan' / f'{seg}.npz')['cs']
    if not len(d) or d[-1, 0] < lo or d[0, 0] > hi:
      continue
    origin = None
    for ev in read_events(str(DR.RD / seg / 'rlog.zst')):
      origin = ev.logMonoTime if origin is None else origin
      t = (ev.logMonoTime - origin) * 1e-9
      if lo <= t <= hi and ev.which() == 'can':
        for c in ev.can:
          if c.src == 0 and c.address == 1138 and len(c.dat) > 1:
            x = c.dat[0] | ((c.dat[1] & 0x1F) << 8)
            out.append((t, x - 0x2000 if x & 0x1000 else x))
  return np.array(sorted(out), dtype=float).reshape(-1, 2)


def trial_land(flag, T, live, fv, stops, R):
  """DELIVERED_LANDING on the LOGGED landings of the lead stops (the eased landing is a plant effect: an open-loop replay cannot score it).
  Live: the safety rules on every lead stop, the comfort rules and KEEP on the eased ones (the command rose >= LAND['ease'] above its
  value at v_land); missing evidence is INCOMPLETE, never a PASS. Otherwise today's landings as the baseline."""
  from openpilot.tools.stopping.sim.harness import _mpp
  cs, cc, pul, imu = R['cs'], R['cc'], R.get('pul'), R.get('imu')
  tr = dict(flag=flag, name=T['name'], in_build=fv, mode='live' if live else 'baseline', stops=[], checks=[], spans_failed=[], missing=[])
  for st in stops:
    m = st['m']
    if st['kind'] != 'stop' or not m['lead_at_stop']:
      continue
    miss, tws = [], m.get('t_flag') or st['t_ws']   # the standstill edge: the last pulse tick before it (later ticks are rollback)
    k0, k1 = rng(pul, tws - 2.0, tws + 2.0) if pul is not None and len(pul) else (0, 0)
    if k1 - k0 < 20:
      miss.append('pulse')
      t_ws, count = tws, None
    else:
      raw = np.round(pul[k0:k1, 1:5] / LAND['pulse_scale'])    # wrap-corrected cumulative mean raw count (kcs1_reps.derive)
      count = np.r_[0.0, np.cumsum((np.diff(raw, axis=0) % 256).mean(axis=1))]
      moved = np.flatnonzero(np.diff(count) != 0)
      before = moved[pul[k0 + moved + 1, 0] <= tws]
      t_ws = float(pul[k0 + before[-1] + 1, 0]) if len(before) else tws
    # the stop ends at the first driver input, disengagement or launch (a departure is no roll and no rest)
    j0, j1 = rng(cs, t_ws, t_ws + 1.5)
    q0, q1 = rng(cc, t_ws, t_ws + 1.5)
    # (cycle 2026-10-16) or the service's RELEASE: the planner's go behind a departing lead is a launch, not a roll (22a7_521.24)
    ends = [float(cs[j0 + i, 0]) for i in np.flatnonzero((cs[j0:j1, 4] > 0) | (cs[j0:j1, 5] > 0))[:1]] + \
           [float(cc[q0 + i, 0]) for i in np.flatnonzero(cc[q0:q1, 2] < 0.5)[:1]] + [m['t_launch'], t_ws + 1.5] + \
           [tl for tl, ph, _ in R.get('logs', []) if ph == 'RELEASE' and tl > t_ws][:1]
    t_end = min(x for x in ends if x is not None and x > t_ws)
    a_pre1 = swing = None
    sel = (imu[:, 0] >= t_ws - 2.0) & (imu[:, 0] <= t_end) if imu is not None and len(imu) else None
    if sel is None or sel.sum() < 100:
      miss.append('imu')
    else:
      bt, bl = body_accel(dict(R, imu=imu[sel]), t_ws - 1.0)
      a5 = np.convolve(bl, np.ones(5) / 5, mode='same')
      r = bt - t_ws
      rest_w = (r >= 0.7) & (bt <= t_end)
      if rest_w.sum() < 30:
        miss.append('rest window')
      else:
        a = a5 - float(np.median(bl[rest_w]))
        a_pre1 = float(np.mean(a[(r >= -0.15) & (r <= 0.0)]))
        swing = float(a[(r >= 0.0) & (r <= 0.6)].max() - a[(r >= -0.3) & (r <= 0.1)].min())
    c0, c1 = rng(cc, t_ws - 2.0, t_ws)
    v_c, cmd = at(cs, cc[c0:c1, 0], 1), cc[c0:c1, 3]
    low = np.flatnonzero(v_c < LAND['v_land'])
    ease = float(cmd[low].max() - cmd[low[0]]) if len(low) else 0.0
    # the creep guard's own ease ends at A_FLOOR (from a guarded command only a rise above A_FLOOR is the landing ease); an arrival release
    # still running ends at the deepest flat landing A_HOLD_SECURE
    ref = (max(float(cmd[low[0]]), LAND['floor']) if cmd[low[0]] >= LAND['guard'] else max(float(cmd[low[0]]), LAND['hold'])) if len(low) else 0.0
    eased = bool(len(low)) and float(cmd[low].max()) >= ref + LAND['ease']
    top = low[0] + int(np.argmax(cmd[low[0]:])) if len(low) else 0
    regrab = float(cmd[top:].max() - cmd[top:].min()) if eased else 0.0
    # a stall-guard re-grab: the first deepening after the ease top starts while the car under-delivers (the fail-safe's stall predicate)
    dip = np.flatnonzero(cmd[top:] < cmd[top] - LAND['ease']) if eased else []
    t_dip = float(cc[c0 + top + dip[0], 0]) if len(dip) else None
    stall_regrab = (t_dip is not None and float(at(cs, t_dip, 2)) > LAND['stall_a'] and float(at(cs, t_dip, 1)) > LAND['stall_v'])
    s0, s1 = rng(cs, t_ws - 1.0, t_ws)
    vv = cs[s0:s1, 1]
    rise = float(np.max(vv - np.minimum.accumulate(vv))) if len(vv) else 0.0
    above = np.flatnonzero(cs[max(s0 - 300, 0):s1, 1] >= 0.35)
    t035 = round(t_ws - float(cs[max(s0 - 300, 0) + above[-1], 0]), 2) if len(above) else None
    roll = None
    if count is not None:
      w = (pul[k0:k1, 0] > t_ws) & (pul[k0:k1, 0] <= t_end)
      base = count[np.searchsorted(pul[k0:k1, 0], t_ws, side='right') - 1]
      roll = float((count[w].max() - base) * _mpp()) if w.any() else 0.0
    for key in ('rest', 'min_gap'):
      if m[key] is None:
        miss.append(key)
    q = stop_can(R, t_ws - 0.6, t_ws + 0.6) if live and eased else None
    qb = None if q is None or not len(q) else float(q[(q[:, 0] >= t_ws - 0.5) & (q[:, 0] <= t_ws), 1].max(initial=-1e9))
    row = dict(stop=st['id'], t_ws=round(t_ws, 2), eased=eased, ease=round(ease, 3), cmd_ws=round(float(at(cc, t_ws, 3)), 3),
               a_pre1=None if a_pre1 is None else round(a_pre1, 3), swing=None if swing is None else round(swing, 3),
               golden=swing is not None and swing <= LAND['golden'], a_stop=m['a_stop'], rest=m['rest'], min_gap=m['min_gap'], t035=t035,
               rise=round(rise, 3), roll_m=None if roll is None else round(roll, 3), t_end=round(t_end - t_ws, 2), regrab=round(regrab, 3),
               stall_regrab=stall_regrab,
               q_before=qb, bookmark=bool(m.get('bookmark')), missing=miss)
    tr['stops'].append(row)
    if not live:
      continue
    if miss:
      tr['missing'].append(f"{st['id']}: {', '.join(miss)}")
    rules = [('stall', rise > LAND['stall'], 'REVERT', f'speed rose {rise:.3f} m/s in the last 1 s'),
             ('roll', roll is not None and roll > LAND['roll'], 'REVERT', f'{roll} m after the wheel stop before a driver input or launch'),
             ('rest', m['rest'] is not None and m['rest'] < LAND['rest'], 'REVERT', f"rest {m['rest']} m"),
             ('min gap', m['min_gap'] is not None and m['min_gap'] < LAND['rest'], 'REVERT', f"min gap {m['min_gap']} m"),
             ('missing', bool(miss), 'LOOK', f"no evidence: {', '.join(miss)}"),
             ('bookmark', row['bookmark'], 'LOOK', 'the driver bookmarked this stop')]
    if eased:
      rules += [('re-grab', regrab > LAND['regrab'], 'LOOK', f'command deepened {regrab:.3f} after the ease (a lane, the fail-safe or the monitor)'),
                ('stall re-grab', stall_regrab, 'LOOK', f'the stall guard re-deepened the ease by {regrab:.3f}'),
                ('creep', qb is not None and qb > LAND['creep_q'], 'LOOK', f'creep q {qb} in the last 0.5 s'),
                ('slow', t035 is not None and t035 > LAND['slow_s'], 'LOOK', f'{t035} s from 0.35 m/s to the stop')]
    tr['checks'] += [dict(rule=rule, stop=st['id'], verdict=verdict if bad else 'PASS', what=what) for rule, bad, verdict, what in rules]
  ez = [r for r in tr['stops'] if r['eased']] if live else tr['stops']
  scored = [r for r in ez if r['swing'] is not None]
  tr['golden'] = (sum(r['golden'] for r in scored), len(scored))
  big = [r['stop'] for r in tr['stops'] if r['stall_regrab'] and r['regrab'] > LAND['stall_regrab']]
  if live and len(big) >= LAND['stall_regrab_n']:
    tr['checks'].append(dict(rule='stall re-grabs', stop=', '.join(big), verdict='REVERT',
                             what=f"{len(big)} stall-guard re-grabs deeper than {LAND['stall_regrab']} in one drive"))
  bad = [c for c in tr['checks'] if c['verdict'] == 'REVERT']
  complete = len(scored) == len(ez)
  keep = None if not live or len(scored) < LAND['keep_n'] or not complete else tr['golden'][0] >= LAND['keep'] * len(scored)
  tr['revert'] = ['REVERT: DELIVERED_LANDING = False'] if live and (bad or keep is False) else []
  tr['verdict'] = ('n/a' if not live else 'REVERT' if tr['revert'] else 'INCOMPLETE' if tr['missing'] else
                   'LOOK' if any(c['verdict'] == 'LOOK' for c in tr['checks']) else 'PASS' if keep else 'PASS (too few eased stops for KEEP)')
  return tr


def markdown_land(rep, tr):
  g, n = tr['golden']
  L = [f"- LIVE: eased {n} of {len(tr['stops'])} lead stops, golden (swing <= {LAND['golden']}) {g}/{n}; KEEP needs >= " +
       f"{LAND['keep']:.0%} from {LAND['keep_n']} eased stops; decision: " + (f"**{tr['revert'][0]}**" if tr['revert'] else tr['verdict'])
       if tr['mode'] == 'live' else
       f"- not in this build (flags {tr['in_build']}): today's landings as the baseline, golden {g}/{n} lead stops", '',
       '| stop | eased | ease | cmd@ws | a_pre1 | swing | golden | a_stop | rest | min gap | 0.35->stop s | rise | roll m (to s) | re-grab | q | missing |',
       '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
  L += [f"| {r['stop']} | {r['eased']} | {r['ease']} | {r['cmd_ws']} | {fmt(r['a_pre1'])} | {fmt(r['swing'])} | {r['golden']} | {fmt(r['a_stop'])} | " +
        f"{fmt(r['rest'])} | {fmt(r['min_gap'])} | {fmt(r['t035'])} | {r['rise']} | {fmt(r['roll_m'])} ({r['t_end']}) | {r['regrab']} | " +
        f"{fmt(r['q_before'])} | {', '.join(r['missing'])} |" for r in tr['stops']]
  L += [''] + [f"- {c['verdict']} {c['rule']} {c['stop']}: {c['what']}" for c in tr['checks'] if c['verdict'] != 'PASS']
  return L


# ==== report ===============================================================================================================
def attention(m, fid_ok):
  a = []
  if m.get('bookmark'):
    a.append('BOOKMARK')
  if m['rest'] is not None and (m['rest'] < ATTN['rest_lo'] or m['rest'] > ATTN['rest_hi']):
    a.append(f"rest {m['rest']}")
  if m['a_stop'] is not None and m['a_stop'] <= ATTN['a_stop']:
    a.append(f"a_stop {m['a_stop']}")
  if m['entry_bite'] is not None and m['entry_bite'] <= ATTN['bite']:
    a.append(f"bite {m['entry_bite']}")
  if any(m[k] is not None and m[k] <= ATTN[k] for k in ('deep300', 'deep1000')):
    a.append(f"plunge {m['deep300']}/{m['deep1000']}")
  if m['takeover_approach'] or m['takeover_hold']:
    a.append('takeover')
  if m['stopreq_pairs']:
    a.append(f"StopReq chatter x{len(m['stopreq_pairs'])}")
  if m['hold_in_pid']:
    a.append('hold in pid')
  if m['starting_under_hold']:
    a.append("'starting' under hold")
  if not fid_ok:
    a.append('fidelity')
  return a


def fmt(x, nd=2):
  return '-' if x is None else (f'{x:.{nd}f}' if isinstance(x, float) else str(x))


def report_route(route, log=print):
  """Stage B for one scanned route. Returns the report dict (also written to REPORTS)."""
  t0 = time.monotonic()
  R = load_route(route)
  rep = dict(route=route, generated=dt.datetime.now().astimezone().isoformat(timespec='seconds'), segments=len(R['segments']),
             commits=R['commits'], dirty=R['dirty'], scan_errors=R['errors'], bookmarks=R['bookmarks'])
  # segments synced as a qlog only: no rule runs there (10 Hz / 4 Hz streams), so the route is INCOMPLETE until their rlogs arrive
  rep['qlog_only'] = sorted((os.path.basename(os.path.dirname(p)) for p in glob.glob(str(DR.RD / f'{route}--*' / 'qlog.zst'))
                             if not os.path.exists(os.path.join(os.path.dirname(p), 'rlog.zst'))), key=lambda s: int(s.rsplit('--', 1)[1]))
  qnote = [f"{len(rep['qlog_only'])} segments without an rlog (qlog only, rules not run): {', '.join(rep['qlog_only'])}"] if rep['qlog_only'] else []
  have_n = {int(sg.rsplit('--', 1)[1]) for sg in route_segments(route) + rep['qlog_only']}
  absent = sorted(set(range(max(have_n) + 1)) - have_n) if have_n else []
  qnote += [f'segments absent from the cache (no rlog, no qlog): {absent}'] if absent else []
  engaged = len(R.get('cc', [])) and bool(np.any(R['cc'][:, 2] > 0))
  rep['engaged_s'] = round(float(np.sum(np.diff(R['cc'][:, 0])[R['cc'][1:, 2] > 0])), 1) if engaged else 0.0
  if not engaged:
    rep.update(stops=[], holds=[], bookmark_matches=match_bookmarks(R['bookmarks'], [], []), races=[], trials={}, incomplete=qnote,
               replay='no engaged driving', summary=('INCOMPLETE ' if qnote else '') + f'{route}: no engaged driving ({len(R["segments"])} ' +
                                                    f'segments with an rlog), bookmarks {len(R["bookmarks"])}')
    return write(rep)
  commit = R['commits'][0] if R['commits'] else None
  sha = DR.full_sha(commit) if commit else None
  rep['commit'] = commit[:10] if commit else None
  stops = engaged_stops(R)
  hlds = holds(R)
  for s in stops:
    s['id'] = f"{route[4:8]}_{s['t_ws']:.2f}"
    s['m'] = stop_metrics(R, s)
  bm = match_bookmarks(R['bookmarks'], stops, hlds)
  for b in bm:
    for s in stops:
      if b.get('stop') == s['id']:
        s['m'].setdefault('bookmark', []).append(b['t'])
  # driver-rescued approaches and pedal takeovers: trial replay windows only (the stop table keeps the census rule)
  rescued, tko = engaged_stops(R, interrupted=True), takeovers(R)
  spans = replay_spans(route, R, stops + rescued, hlds, tko + bundle_windows(R))   # + rolling transits and faults the census misses
  rep.update(spans=[dict(s) for s in spans], bookmark_matches=bm, holds=hlds, interrupted=[dict(kind=s['kind'], t_ws=s['t_ws']) for s in rescued],
             takeovers=tko)
  rep['races'] = release_end_races(R)
  # replays: the drive's own code (fidelity) + per trial flag on/off
  arms, fid, trials = {}, None, {}
  if len(R['commits']) > 1:
    rep['note_commits'] = 'several commits in one route: the replay uses the first'
  for s in stops:
    s['span'] = next((x['span'] for x in spans if x['lo'] <= s['t_ws'] <= x['hi']), None)
  if sha is None:
    rep['replay'] = f'skipped: commit {commit} not in the local repo'
  elif not spans:
    rep['replay'] = 'no stop or hold span'
  else:
    arms['drive'] = run_arm(sha, {}, spans, log)
    fid = fidelity(R, spans, arms['drive'])
    rep['fidelity'] = fid
    # differing python files outside drive_replay.MAPPED load from the working tree (tooling_check2 fix 8): named per replayed commit
    rep['unpinned'] = {sha[:10]: DR.snapshot(sha, {})[2]}
    for flag, T in TRIALS.items():
      fvs = {f: DR.flag_value(sha, f) for f in T.get('flags', (flag,))}
      fv = fvs.get(flag, fvs)
      live = True in fvs.values()   # a bundle is live with any of its flags on (after a revert: the rest)
      if flag == 'DELIVERED_LANDING':
        trials[flag] = trial_land(flag, T, live, fv, stops, R)
        continue
      base = sha if live else DR.full_sha(T['ref'])
      if base is None:
        trials[flag] = dict(flag=flag, name=T['name'], in_build=fv, mode='skipped', note=f"reference {T['ref']} not in the local repo")
        continue
      if base[:10] not in rep['unpinned']:
        rep['unpinned'][base[:10]] = DR.snapshot(base, {})[2]
      if flag == 'SANTA_FE_STOP_LINE':
        trials[flag] = trial_line(flag, T, base, live, fv, spans, stops, arms['drive'], R, log)
      elif 'flags' in T:
        trials[flag] = trial_bundle(flag, T, base, live, fv, spans, arms['drive'], R, log)
      elif flag == 'GAP_AWARE_TERMINAL':
        trials[flag] = trial_gap(flag, T, base, live, fv, spans, stops, arms['drive'], R, log)
      elif flag == 'ENTRY_COMFORT_CAP':
        trials[flag] = trial_entry(flag, T, base, live, fv, spans, stops, arms['drive'], R, log,
                                   bookmarked={b_['stop'] for b_ in bm})
      elif flag == 'LANDING_LEAD_TOLERANCE':
        trials[flag] = trial_capt(flag, T, base, live, fv, spans, stops, arms['drive'], R, log)
      elif flag == 'LAUNCH_FOLLOW':
        trials[flag] = trial_launch(flag, T, base, live, fv, spans, arms['drive'], R, log)
      elif flag == 'FAST_RELEASE_TO_LANES':
        trials[flag] = trial_rel(flag, T, base, live, fv, spans, stops, arms['drive'], log)
      elif flag == 'RADARD_NEAREST_RETURN':
        trials[flag] = trial_near(flag, T, base, live, fv, spans, stops, R, log)
      elif flag == 'STARTING_BLIP_GUARD':
        trials[flag] = trial_blip(flag, T, base, live, fv, spans, arms['drive'], R, log)
      else:
        trials[flag] = trial_e3(flag, T, base, live, fv, spans, arms['drive'], log)
  rep['trials'] = trials
  # INCOMPLETE: a rule set that could not be checked (a failed span replay, a skipped trial, no replay of the drive's commit): never a
  # PASS; the route is not marked reported, so the next run retries (failed spans have no cache file)
  rep['incomplete'] = qnote + ([rep['replay']] if str(rep.get('replay', '')).startswith('skipped') else []) + \
    [f"{tr['name']}: {tr['note']}" if tr['mode'] == 'skipped' else f"{tr['name']}: {len(tr['spans_failed'])} spans without a replay"
     for tr in trials.values() if tr['mode'] == 'skipped' or tr['spans_failed']] + \
    [f"{tr['name']}: not logged {tr['missing']}" for tr in trials.values() if tr.get('missing')] + \
    [f"{tr['name']}: {len(tr['missing_spans'])} spans without a logged stream" for tr in trials.values() if tr.get('missing_spans')]
  fid_ok = fid is None or fid['ok'] is not False   # no replay / no span is not a drift
  for s in stops:
    s['m']['attention'] = attention(s['m'], fid_ok)
  rep['stops'] = [dict(id=s['id'], **s['m']) for s in stops]
  n_attn = sum(bool(s['attention']) for s in rep['stops'])
  tparts = []
  for tr in trials.values():
    if tr['mode'] == 'skipped':
      tparts.append(f"{tr['name']}: {tr['note']}")
    elif tr['name'] == 'LINE':
      acted = sum(r['acted'] for r in tr['stops'])
      tripped = ','.join(t_['rule'] for t_ in tr['trips']) or 'none'
      tparts.append(f"LINE live: {acted}/{len(tr['stops'])} stops line/band, " + (tr['revert'][0] if tr['revert'] else f"rules {tr['verdict']}")
                    if tr['mode'] == 'live' else
                    f"no LINE drive yet (counterfactual: {acted}/{len(tr['stops'])} stops line/band, rules that would trip: {tripped}"
                    + ('; INCOMPLETE' if tr['spans_failed'] else '') + ')')
    elif tr['name'] == 'BUNDLE':
      cnt = ' '.join(f"{f} {sum(f in e['flags'] for e in tr['events'])}" for f in list(BUNDLE) + ['?'])
      dec = ', '.join(f'{d}-{f}' for f, d in tr['decision'].items() if d != 'PASS') or 'PASS'
      tparts.append(f'BUNDLE live: events {cnt}; {dec}' + ('; INCOMPLETE' if tr['spans_failed'] or tr.get('missing') or tr.get('missing_spans') else '')
                    if tr['mode'] == 'live' else
                    f'no BUNDLE drive yet (counterfactual: events {cnt}; would be {dec}' + ('; INCOMPLETE' if tr['spans_failed'] else '') + ')')
    elif tr['name'] == 'LAND':
      g, n = tr['golden']
      tparts.append(f"LAND live: golden {g}/{n} eased, " + (tr['revert'][0] if tr['revert'] else f"rules {tr['verdict']}") if tr['mode'] == 'live'
                    else f'no LAND drive yet (golden {g}/{n} lead stops)')
    elif tr['name'] == 'GAT':
      delayed = sum(r['delayed'] for r in tr['stops'])
      tparts.append(f"GAT {'live' if tr['mode'] == 'live' else 'counterfactual'}: {delayed}/{len(tr['stops'])} stops delayed, share > 5 m " +
                    f"{tr['share_hi']}, {tr['revert'][0] if tr['revert'] else tr['verdict']}")
    elif tr['name'] == 'ENTRY':
      capped = sum(r['armed'] for r in tr['stops'])
      tparts.append(f"ENTRY {'live' if tr['mode'] == 'live' else 'counterfactual'}: {capped}/{len(tr['stops'])} stops armed, " +
                    f"{tr['revert'][0] if tr['revert'] else tr['verdict']}")
    elif tr['name'] == 'CAPT':
      held = sum(r['tol'] for r in tr['stops'])
      tparts.append(f"CAPT {'live' if tr['mode'] == 'live' else 'counterfactual'}: {held}/{len(tr['stops'])} stops tolerance-eased, " +
                    f"{tr['revert'][0] if tr['revert'] else tr['verdict']}")
    elif tr['name'] == 'LAUNCH':
      fo = sum(c['flag_only'] for c in tr['checks'])
      tparts.append(f"LAUNCH live: {fo} early clears, " + (tr['revert'][0] if tr['revert'] else f"rules {tr['verdict']}") if tr['mode'] == 'live'
                    else f"no LAUNCH drive yet (counterfactual: {fo} early clears, rules that would trip: " +
                    (','.join(x['rule'] for x in tr['trips']) or 'none') + ('; INCOMPLETE' if tr['spans_failed'] else '') + ')')
    elif tr['name'] == 'REL':
      tparts.append(f"REL {'live' if tr['mode'] == 'live' else 'counterfactual'}: {len(tr['stops'])} cohort stops, " +
                    f"{tr['revert'][0] if tr['revert'] else tr['verdict']}")
    elif tr['name'] == 'BLIP':
      tparts.append(f"BLIP {'live' if tr['mode'] == 'live' else 'counterfactual'}: {len(tr['held'])} blips held, {len(tr['blips'])} with the flag, " +
                    f"{tr['revert'][0] if tr['revert'] else tr['verdict']}")
    elif tr['name'] == 'NEAR':
      tparts.append(f"NEAR {'live' if tr['mode'] == 'live' else 'counterfactual'}: {tr['changed']} changed lead ticks ({tr['changed_stopped']} " +
                    f"stopped lead), flips {tr['flips_on']} vs {tr['flips_off']}, {tr['revert'][0] if tr['revert'] else tr['verdict']}")
    elif tr['mode'] == 'live':
      tparts.append(f"{tr['name']} live: {len(tr['checks'])} re-holds, " + ('REVERT' if tr['revert'] else f"rules {tr['verdict']}"))
    else:
      tparts.append(f"no {tr['name']} drive yet (counterfactual: {len(tr['checks'])} firings" + ('; INCOMPLETE' if tr['spans_failed'] else '') + ')')
  races = sum(r['race'] for r in rep['races'])
  rep['summary'] = (('INCOMPLETE ' if rep['incomplete'] else '') + f"{route} @{rep['commit']}: {rep['engaged_s'] / 60:.0f} min engaged, " +
                    f"{len(stops)} engaged stops, {len(hlds)} holds, {len(rescued)} interrupted approaches, {len(tko)} takeovers, {n_attn} ATTENTION, " +
                    f"bookmarks {len(R['bookmarks'])}, release-end races {races}, " +
                    f"fidelity {'n/a' if not fid or fid['ok'] is None else 'OK' if fid['ok'] else 'DRIFT'}; " + '; '.join(tparts))
  rep['runtime_s'] = round(time.monotonic() - t0, 1)
  return write(rep)


def write(rep):
  REPORTS.mkdir(parents=True, exist_ok=True)
  (REPORTS / f"{rep['route']}.json").write_text(json.dumps(rep, indent=1, default=lambda o: o.item() if hasattr(o, 'item') else str(o)))
  (REPORTS / f"{rep['route']}.md").write_text(markdown(rep))
  idx = REPORTS / 'INDEX.md'
  lines = [x for x in (idx.read_text().splitlines() if idx.exists() else [])
           if x and not x.startswith((f"- {rep['route']}", f"- INCOMPLETE {rep['route']}"))]
  lines = [x for x in lines if not x.startswith('#')]
  idx.write_text('# Drive reports (tools/stopping/drive_report.py)\n\n' + '\n'.join(sorted(lines + [f"- {rep['summary']}"])) + '\n')
  return rep


def markdown_e3(rep, tr):
  L = []
  if tr['mode'] == 'live':
    L.append("- LIVE in this build. Revert rules (PLAN section 60; the grab rule relative to the flag-off replay): " +
             (tr['revert'][0] if tr['revert'] else tr['verdict']))
  else:
    L.append(f"- no {tr['name']} drive yet: build {rep.get('commit')} " + ('has no ' + tr['flag'] + ' flag.' if tr['in_build'] is None
                                                                          else f"has {tr['flag']} = False."))
    L.append(f"- counterfactual: {tr['base']} with the flag on vs off on this drive's logged inputs (open loop; motion and grab " +
             f"rules need a live drive). Flag-off arm == this build's replay: {tr.get('off_equals_drive')}.")
  if tr['spans_failed']:
    L.append(f"- INCOMPLETE: spans without a replay (rules not checked; retried on the next run): {tr['spans_failed']}")
  L += ['', '| re-hold | gap | vLead | brake | StopReq clear on/off | later | violations | notes |', '|---|---|---|---|---|---|---|---|']
  for c in tr['checks']:
    L.append(f"| {c['t']:.2f} | {c['gap']} | {c['vlead']} | {c['brake']} | {fmt(c['stopreq_clear_on'])}/{fmt(c['stopreq_clear_off'])} | " +
             f"{fmt(c['later_s'])} | {'; '.join(c['violations']) or 'none'} | {'; '.join(c['notes'])} |")
  if not tr['checks']:
    L.append('| none | | | | | | | |')
  L += ['', f"Events (frames where command, phase, StopReq or LongControl state differ, flag on vs off): {len(tr['events'])}", '']
  for e in tr['events'][:40]:
    L.append(f"- {e['t0']:.2f}-{e['t1']:.2f} ({e['frames']} frames) dwire {e['min_dwire']:+.3f}..{e['max_dwire']:+.3f} " +
             f"phase on {e['phase_on']} / off {e['phase_off']}, lcs on {e['lcs_on']} / off {e['lcs_off']}, StopReq on " +
             f"{e['stopreq_on']} / off {e['stopreq_off']}" + (' [re-hold]' if e['rehold'] else ''))
  return L


def markdown_line(rep, tr):
  L = []
  if tr['mode'] == 'live':
    L.append(f"- LIVE in this build (flag-off reference: {tr['base']} with {tr['flag']} = False; the drive replays the logged plan, " +
             "the flag-off arm the logged plan + its planner delta).")
    L.append('- Revert rules (relative to the flag-off replay of this drive): ' + (f"**{tr['revert'][0]}**" if tr['revert'] else tr['verdict']))
  else:
    L.append(f"- no LINE drive yet: build {rep.get('commit')} " + ('has no ' + tr['flag'] + ' flag.' if tr['in_build'] is None
                                                                  else f"has {tr['flag']} = False."))
    L.append(f"- counterfactual: {tr['base']} flag on vs off as if the trial were live (the flag-off arm replays the logged plan, " +
             "the flag-on arm the logged plan + its planner delta). Rules that would trip: " +
             (', '.join(t['rule'] for t in tr['trips']) or 'none') + ('; INCOMPLETE (spans without a replay)' if tr['spans_failed'] else ''))
  for t in tr['trips']:
    L.append(f"  - {t['rule']} ({t['why']}):")
    L += [f"    - {e['span']} {e['t']:.2f} v {fmt(e['v'])}: {e['what']}" for e in t['evidence']]
  pf = tr['plan_fidelity']
  if pf:
    n = sum(x['ticks'] for x in pf)
    bad = sum(x['over_005'] for x in pf)
    L.append(f"- planner fidelity (reference arm vs the logged aTarget, engaged ticks in the spans): {bad}/{n} ticks > 0.05 " +
             f"(worst {max((x['max'] or 0.0) for x in pf):.3f}; bound ms per span {[x['bound_ms'] for x in pf]}); delta frames matched " +
             f"{sum(x['delta_frames_matched'] for x in pf)}/{sum(x['frames'] for x in pf)}")
  if tr['spans_failed']:
    L.append(f"- INCOMPLETE: spans without a replay (rules not checked; retried on the next run): {tr['spans_failed']}")
  who = ' (the trial drove)' if tr['mode'] == 'live' else ' (as if live: this drive stands in for the flag-on world)'
  L += ['', 'Per stop (for the ratings). Line, band, extra brake, entry bite and launch: replay arms, flag on / flag off. Rest, ' +
        f'wheel-stop gap, a_stop and stop wire: on = LOGGED{who}, off = logged minus the trial\'s command effect (open loop: an ' +
        'upper bound, gaps clipped at 0; only its sign and the 0.2 m / 0.05 thresholds enter the rules).', '',
        '| stop | line (t, v, gap, armed s) | extra brake plan/wire | band | entry bite on/off | rest on/off | wheel-stop gap on/off ' +
        '| a_stop on/off | wire@stop on/off | go on/off (dgap) | rules | rating |', '|---|---|---|---|---|---|---|---|---|---|---|---|']
  for r in tr['stops']:
    ln = f"{r['line_t']:.2f}, {r['line_v']}, {r['line_gap']}, {r['line_s']}" if r['line'] and r['line_t'] is not None else \
      ('yes' if r['line'] else '-')
    go = f"{fmt(r.get('go_on'))}/{fmt(r.get('go_off'))} ({fmt(r.get('h5_dgap'))})" if r['kind'] == 'stop' else 'rolling'
    L.append(f"| {r['id']} | {ln} | {r['plan_extra']:.2f}/{r['wire_deeper']:.2f} | {'yes' if r['band'] else '-'} | " +
             f"{fmt(r['bite_on'])}/{fmt(r['bite_off'])} | {fmt(r['rest_on'])}/{fmt(r['rest_off'])} | {fmt(r['ws_on'])}/{fmt(r['ws_off'])} | " +
             f"{fmt(r['a_on'])}/{fmt(r['a_off'])} | {fmt(r['wire_stop_on'])}/{fmt(r['wire_stop_off'])} | {go} | " +
             f"{', '.join(r['rules']) or '-'} | |")
  if not tr['stops']:
    L.append('| none | | | | | | | | | | | |')
  L += ['', f"Rule events (all, incl. below the revert counts): {len(tr['events'])}", '']
  L += [f"- {e['rule']} {e['span']} {e['t']:.2f} v {fmt(e['v'])}: {e['what']}" for e in tr['events'][:60]]
  return L


def markdown_bundle(rep, tr):
  L = []
  if tr['mode'] == 'live':
    L.append(f"- LIVE in this build; off arm: {tr['base']} with {', '.join(tr['off_flags'])} = False. Decision (PLAN section 31, revert = " +
             'the flag False): ' + (f"**{'; '.join(tr['revert'])}**" if tr['revert'] else tr['verdict']))
    if tr.get('missing'):
      L.append(f"- INCOMPLETE: not in this drive's scan: {tr['missing']} (their rules are LOOK; accFaulted needs a scan from 2026-10-11 on: " +
               'delete the route\'s scan files to rescan).')
    if tr.get('missing_spans'):
      L.append(f"- INCOMPLETE: spans where a logged stream has a gap (their rules are LOOK): {tr['missing_spans']}")
  else:
    L.append(f"- no BUNDLE drive yet: build {rep.get('commit')} flags {tr['in_build']}.")
    L.append(f"- counterfactual: {tr['base']} on vs {', '.join(tr['off_flags'])} = False on this drive's logged inputs (open loop: StopReq, " +
             "state and command from the on arm; the motion and fault rules need a live drive). Flag-off arm == this build's replay: " +
             f"{tr.get('off_equals_drive')}. Would be: " + (', '.join(f'{d}-{f}' for f, d in tr['decision'].items() if d != 'PASS') or 'PASS'))
  if tr['spans_failed']:
    L.append(f"- INCOMPLETE: spans without a replay (rules not checked; retried on the next run): {tr['spans_failed']}")
  L += ['', '| flag | events | check rows | LOOK | REVERT | decision |', '|---|---|---|---|---|---|']
  for f in list(BUNDLE) + ['?']:
    rs = [r for r in tr['checks'] if r['flag'] == f]
    L.append(f"| {f} {BUNDLE.get(f, '(unattributed)')} | {sum(f in e['flags'] for e in tr['events'])} | {len(rs)} | " +
             f"{sum(r['verdict'] == 'LOOK' for r in rs)} | {sum(r['verdict'] == 'REVERT' for r in rs)} | {tr['decision'][f]} |")
  quiet = [r for r in tr['checks'] if r['verdict'] == 'PASS' and (r['flag'] == 'hold' or (r['flag'], r['rule']) == ('SR', 'StopReq set'))]
  d = [r['value'] for r in quiet if r['rule'] in ('StopReq', 'StopReq set') and r['value'] is not None]
  L += ['', f"Checks (not listed: {len(quiet)} PASS rows of holds without a bundle event and of SR settles; StopReq after the gate max " +
        f"{fmt(max(d) if d else None)} s):", '']
  L += [f"- {r['verdict']} {r['flag']} {r['rule']} {r['span']} {r['t']:.2f}: {r['what']}" for r in tr['checks'] if r not in quiet] or ['- none']
  L += ['', f"Events (frames where command, phase, StopReq or LongControl state differ, on vs off): {len(tr['events'])}", '']
  for e in tr['events'][:40]:
    L.append(f"- {'/'.join(e['flags'])} {e['t0']:.2f}-{e['t1']:.2f} ({e['frames']} frames) dwire {e['min_dwire']:+.3f}..{e['max_dwire']:+.3f} " +
             f"phase on {e['phase_on']} / off {e['phase_off']}, lcs on {e['lcs_on']} / off {e['lcs_off']}, StopReq on {e['stopreq_on']} / off " +
             f"{e['stopreq_off']}")
  return L


def markdown(rep):
  L = [f"# Drive {rep['route']}", '', rep['summary'], '',
       f"- commit {rep.get('commit')} (dirty {rep['dirty']}), segments {rep['segments']}, engaged {rep['engaged_s']} s, " +
       f"report {rep['generated']}"]
  if rep.get('incomplete'):
    L.append(f"- **INCOMPLETE** (rules not checked; the next run retries): {rep['incomplete']}")
  if rep.get('scan_errors'):
    L.append(f"- scan errors: {rep['scan_errors'][:5]}")
  fid = rep.get('fidelity')
  if fid:
    L.append(f"- fidelity (replay of the drive's commit vs the log, {fid['frames']} frames): command mean abs error {fid['mean_abs']}, "
             + f"{fid['over_005']} frames > 0.05 (worst {fid['worst'][0]:.3f} at {fid['worst'][1]}), StopReq toggles replay/log "
             + f"{fid['stopreq_toggles']} unmatched {fid['stopreq_unmatched']}, logged phase changes {fid['phase_changes']} unmatched "
             + f"{fid['phase_unmatched']}, span errors {len(fid['errors'])} -> " +
             {True: 'OK', False: 'SIM OUT OF SYNC WITH CAR', None: 'n/a (no stop or hold span)'}[fid['ok']])
  elif rep.get('replay'):
    L.append(f"- replay {rep['replay']}")
  for c, files in (rep.get('unpinned') or {}).items():
    if files:
      L.append(f"- replay of {c}: {len(files)} differing python files outside the pinned directories load from the working tree: "
               + ', '.join(files[:10]) + (' ...' if len(files) > 10 else ''))
  # every section renders on every drive (tooling_check fix 7: a drive with 0 census stops still has bookmarks, holds, races and
  # trial evidence)
  L += ['', '## Stops (ATTENTION first)', '']
  if rep.get('stops'):
    L += ['| stop | kind | rest | rest_med | min gap | entry bite | pumps wire/aEgo | a_stop | j300 | felt | deepen 0.3/1 s | wire@stop | launch | ' +
          'attention |', '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for s in sorted(rep['stops'], key=lambda s: (not s['attention'], s['t_ws'])):
      L.append(f"| {s['id']} | {s['kind']} | {fmt(s['rest'])} | {fmt(s['rest_med'])} | {fmt(s['min_gap'])} | {fmt(s['entry_bite'], 3)} | " +
               f"{fmt(s.get('pumps_wire'))}/{fmt(s.get('pumps_aego'))} | {fmt(s['a_stop'])} | {fmt(s['j300'])} | {fmt(s['felt'])} | " +
               f"{fmt(s.get('deep300'))}/{fmt(s.get('deep1000'))} | {fmt(s['wire_at_stop'])} | {fmt(s['launch_by'])} | {', '.join(s['attention'])} |")
  else:
    L.append(f"- no engaged census stop; holds (engaged standstill >= 1 s): {len(rep.get('holds') or [])}")
  L += ['', '## Interrupted approaches and takeovers (trial replay windows; not in the stop table)', '']
  L += [f"- interrupted {x['kind']} at {x['t_ws']:.2f}" for x in rep.get('interrupted') or []]
  L += [f"- pedal takeover at {t:.2f}" for t in rep.get('takeovers') or []] or (['- none'] if not rep.get('interrupted') else [])
  L += ['', '## Bookmarks', '']
  L += [f"- {b['t']:.2f} -> {b.get('stop') or ('hold ' + str(b.get('hold')) if b.get('hold') else 'unmatched')} ({b['how']})"
        for b in rep.get('bookmark_matches') or []] or ['- none']
  L += ['', '## Release-end races (logged; the class E3 removes)', '']
  races = rep.get('races') or []
  L += [f"- {r['t']:.2f} gap {r['gap']} m: travel {r['travel_before_lead']} m before the lead departed ({r['t_lead_departs']}), " +
        f"starting {r['starting']}, StopReq clear {r['stopreq_clear']}, re-entry {r['reentry']}, gas {r['driver_gas']}"
        + (' **RACE**' if r['race'] else '') for r in races] or ['- none']
  for flag, T in TRIALS.items():
    tr = (rep.get('trials') or {}).get(flag)
    L += ['', f"## Trial {T['name']} ({flag})", '']
    if tr is None:
      L.append(f"- no replay ({rep.get('replay') or 'n/a'})")
    elif tr['mode'] == 'skipped':
      L.append(f"- {tr['note']}")
    elif tr['name'] == 'LINE':
      L += markdown_line(rep, tr)
    elif tr['name'] == 'BUNDLE':
      L += markdown_bundle(rep, tr)
    elif tr['name'] == 'LAND':
      L += markdown_land(rep, tr)
    elif tr['name'] == 'GAT':
      L += markdown_gap(rep, tr)
    elif tr['name'] == 'ENTRY':
      L += markdown_entry(rep, tr)
    elif tr['name'] == 'CAPT':
      L += markdown_capt(rep, tr)
    elif tr['name'] == 'LAUNCH':
      L += markdown_launch(rep, tr)
    elif tr['name'] == 'REL':
      L += markdown_rel(rep, tr)
    elif tr['name'] == 'BLIP':
      L += markdown_blip(rep, tr)
    elif tr['name'] == 'NEAR':
      L += markdown_near(rep, tr)
    else:
      L += markdown_e3(rep, tr)
  L += ['', '## Stop details', '']
  for s in rep['stops']:
    L.append(f"- {s['id']}: entry {fmt(s['t_entry'])} {s['entry_phase'] or ''} v {fmt(s['v_entry'])}, StopReq pairs {s['stopreq_pairs']}, " +
             f"hold in pid {s['hold_in_pid']}, starting under hold {s['starting_under_hold']}, takeover approach/hold " +
             f"{s['takeover_approach']}/{s['takeover_hold']}, phases {s['phases'][:8]}")
  return '\n'.join(L) + '\n'


# ==== CLI ==================================================================================================================
def local_routes():
  return sorted({os.path.basename(os.path.dirname(p)).rsplit('--', 1)[0] for p in glob.glob(str(DR.RD / '0000*--*--*' / 'rlog.zst'))})


def main(argv=None):
  ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  ap.add_argument('--routes', help='comma-separated route names or prefixes (e.g. 00002232,00002235); default: new routes')
  ap.add_argument('--rebuild', action='store_true', help='report again even if the state has the route')
  ap.add_argument('--hook', action='store_true', help='print the post-sync hook line and exit')
  args = ap.parse_args(argv)
  if args.hook:
    print('.venv/bin/python tools/route_sync/refresh_routes.py --include-rlog && .venv/bin/python tools/stopping/drive_report.py')
    return 0
  state_p = WORK / 'state.json'
  state = json.loads(state_p.read_text()) if state_p.exists() else {}
  have = local_routes()
  if args.routes:
    keys = [k.strip() for k in args.routes.split(',') if k.strip()]
    routes = [r for r in have if any(r.startswith(k) for k in keys)]
    if not routes:
      print(f'no local route matches --routes {args.routes} ({len(have)} local routes with rlogs in {DR.RD})')
      return 2
  elif state:
    floor = min(state)
    routes = [r for r in have if r >= floor and (r not in state or state[r]['rlogs'] < len(route_segments(r)))]
  else:
    print('empty state: name the first routes with --routes (later runs report every newer route)')
    return 2
  if not args.rebuild and args.routes:
    routes = [r for r in routes if r not in state or state[r]['rlogs'] < len(route_segments(r))]
  if state and not args.routes:   # a route synced without any rlog never gets a report: name it (no rule runs on qlogs)
    qr = sorted({os.path.basename(os.path.dirname(p)).rsplit('--', 1)[0] for p in glob.glob(str(DR.RD / '0000*--*--*' / 'qlog.zst'))} -
                set(have))
    if [r for r in qr if r >= min(state)]:
      print(f'routes with qlogs only (sync their rlogs; no rule runs on a qlog): {[r for r in qr if r >= min(state)]}')
  if not routes:
    print('no new routes' + (' (every named route is reported; --rebuild reports it again)' if args.routes else ''))
    return 0
  t0 = time.monotonic()
  segs = [s for r in routes for s in route_segments(r) if not (WORK / 'scan' / f'{s}.npz').exists()]
  if segs:
    with get_context('spawn').Pool(PROCESSES) as pool:
      for i, (seg, msg) in enumerate(pool.imap_unordered(scan_segment, sorted(segs), chunksize=1)):
        if 'err=None' not in msg:
          print(f'  scan {seg}: {msg}', flush=True)
        if (i + 1) % 50 == 0:
          print(f'  scanned {i + 1}/{len(segs)} {time.monotonic() - t0:.0f} s', flush=True)
    print(f'stage A: {len(segs)} segments in {time.monotonic() - t0:.0f} s', flush=True)
  incomplete = []
  for r in routes:
    rep = report_route(r, log=lambda x: print(x, flush=True))
    print(rep['summary'], flush=True)
    for tr in (rep.get('trials') or {}).values():
      for line in tr.get('revert') or []:
        print(f"  {line}  ({tr['name']} evidence in {REPORTS / (r + '.md')})", flush=True)
        for tp in tr.get('trips') or []:   # LAUNCH trips name their rows by time ('at'), the others carry 'evidence'
          rows = [f"{e['t']:.2f} {e['what']}" for e in tp.get('evidence', [])] or [fmt(x) for x in tp.get('at', [])]
          print(f"    {tp['rule']}: " + '; '.join(rows[:3]), flush=True)
    if rep.get('incomplete'):   # not marked reported: the next run retries the failed spans
      incomplete.append(r)
      continue
    # a route is reported again only when its rlog count grows (a pruned route keeps its fuller report)
    state[r] = dict(rlogs=max(len(route_segments(r)), state.get(r, {}).get('rlogs', 0)), reported=rep['generated'])
    state_p.parent.mkdir(parents=True, exist_ok=True)
    state_p.write_text(json.dumps(state, indent=1, sort_keys=True))
  print(f'done in {time.monotonic() - t0:.0f} s; reports in {REPORTS}' + (f'; INCOMPLETE (retried next run): {incomplete}' if incomplete else ''))
  return 3 if incomplete else 0


if __name__ == '__main__':
  sys.exit(main())
