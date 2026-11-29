import numpy as np
import pytest

from openpilot.tools.stopping import drive_report as D

N = 200
T = np.arange(N) * 0.05
R = {'cc': np.array([[0.0, 0.0, 1.0]])}
SPANS = [dict(span='sp', route='r', lo=0.0, hi=10.0)]
LC_T = np.arange(0.0, 12.0, 0.01)


def arm(d, tid=7, v_ego=None, log_d=None, prob=0.0, release=None):
  d = np.broadcast_to(np.asarray(d, dtype=float), (N,)).copy()
  tid = np.broadcast_to(np.asarray(tid, dtype=float), (N,)).copy()
  out = dict(ns=(T * 1e9).astype(np.int64), origin_ns=np.array(0, dtype=np.int64), v_ego=np.full(N, 2.0) if v_ego is None else v_ego,
             rs_l1_status=np.ones(N), rs_l1_radarTrackId=tid, rs_l1_dRel=d, rs_l1_vLead=np.zeros(N), rs_l1_modelProb=np.full(N, prob),
             log_l1_status=np.ones(N), log_l1_radarTrackId=tid, log_l1_dRel=d if log_d is None else log_d, log_l1_vLead=np.zeros(N),
             rs_l2_dRel=np.zeros(N), log_l2_dRel=np.zeros(N))
  if release is not None:
    out.update(lc_t=LC_T, lc_wire=np.where(LC_T >= release, 0.5, -0.7), lc_gap_log=4.2 + np.maximum(LC_T - 8.5, 0.0))
  return out


def stop(rest, t_launch=None, bookmark=None):
  return dict(id='s1', span='sp', kind='stop', t_ws=8.0, m=dict(rest=rest, lead_at_stop=True, vlead_at_stop=0.0, t_launch=t_launch, bookmark=bookmark))


def run(monkeypatch, on, off, stops, live=True, spans=SPANS):
  monkeypatch.setattr(D, 'run_arm', lambda base, overrides, spans, log, kind='replay', ref_key=None:
                      {'sp': on if overrides['RADARD_NEAREST_RETURN'] else off})
  return D.trial_near('RADARD_NEAREST_RETURN', D.TRIALS['RADARD_NEAREST_RETURN'], 'f' * 40, live, live, spans, stops, R, print)


def nearer(k=3.0):
  return np.where(T < 6.0, 15.0 - T, 9.0) - np.where((T > 4.0) & (T < 8.5), k, 0.0)


CHANGED = np.where((T > 4.0) & (T < 8.5), 9, 7)


def test_a_nearer_stopped_lead_that_rests_in_the_band_keeps(monkeypatch):
  tr = run(monkeypatch, arm(nearer(), tid=CHANGED), arm(nearer(0.0)), [stop(4.2, bookmark=[8.5])])
  assert tr['verdict'] == 'KEEP' and tr['changed_stopped'] > 0 and tr['stops'][0]['shift'] == pytest.approx(3.0)
  assert tr['stops'][0]['bookmark'] and '| s1 | True | 4.20 |' in '\n'.join(D.markdown_near({}, tr))


@pytest.mark.parametrize('rest, why', [(2.9, 'rest 2.9 < 3.0'), (6.0, 'rest 6.0 > 5.0 behind a lead 3.0 m nearer than flag-off')])
def test_a_rest_under_the_floor_or_far_behind_a_nearer_lead_reverts(monkeypatch, rest, why):
  tr = run(monkeypatch, arm(nearer(), tid=CHANGED), arm(nearer(0.0)), [stop(rest)])
  assert tr['verdict'] == 'REVERT' and tr['stops'][0]['why'] == [why]
  assert tr['revert'][0].startswith('REVERT: RADARD_NEAREST_RETURN = False')


def test_a_far_rest_after_a_change_early_in_the_approach_is_a_look(monkeypatch):
  off = np.maximum(15.0 - T, 6.4)
  on = off - np.where((T > 0.5) & (T < 2.5), 2.7, 0.0)
  tr = run(monkeypatch, arm(on, tid=np.where((T > 0.5) & (T < 2.5), 9, 7)), arm(off), [stop(6.4)])
  assert tr['verdict'] == 'LOOK' and tr['stops'][0]['look'] == ['rest 6.4 > 5.0 after a changed approach']


def test_more_identity_flips_than_flag_off_fail_the_counterfactual(monkeypatch):
  flicker = np.where(np.arange(N) % 2 == 0, 7, 9)
  tr = run(monkeypatch, arm(nearer(0.0), tid=flicker), arm(nearer(0.0)), [stop(4.2)], live=False)
  assert tr['verdict'] == 'FAIL' and tr['flips_off'] == 0 and tr['flips_on'] == N - 1 and tr['revert'] == []


@pytest.mark.parametrize('release_on, gap_rate, verdict', [(9.0, 1.0, 'KEEP'), (9.1, 1.0, 'LOOK'), (9.4, 1.0, 'REVERT'), (9.2, 2.0, 'REVERT')])
def test_a_launch_after_a_changed_lead_is_compared_between_the_arms(monkeypatch, release_on, gap_rate, verdict):
  on, off = arm(nearer(), tid=CHANGED, release=release_on), arm(nearer(0.0), release=9.0)
  on['lc_gap_log'] = 4.2 + gap_rate * np.maximum(LC_T - 8.5, 0.0)
  tr = run(monkeypatch, on, off, [stop(4.2, t_launch=9.5)])
  assert tr['verdict'] == verdict, tr['stops'][0]


def test_a_launch_without_a_replayed_release_is_not_judged(monkeypatch):
  tr = run(monkeypatch, arm(nearer(), tid=CHANGED), arm(nearer(0.0)), [stop(4.2, t_launch=9.5)])
  assert tr['verdict'] == 'NOT JUDGED' and tr['stops'][0]['unjudged'] == ['no replayed release in both arms']


def test_ticks_certified_only_with_the_flag_are_a_look(monkeypatch):
  close = np.full(N, 3.0)
  tr = run(monkeypatch, arm(close, tid=9, prob=0.95), arm(close, tid=9), [stop(4.2)])
  assert tr['certified'] > 0 and tr['verdict'] == 'LOOK'


def test_no_changed_lead_is_not_judged_and_a_missing_span_is_incomplete(monkeypatch):
  assert run(monkeypatch, arm(nearer(0.0)), arm(nearer(0.0)), [stop(4.2)])['verdict'] == 'NOT JUDGED'
  assert run(monkeypatch, 'ERROR missing rlog', arm(nearer(0.0)), [stop(4.2)])['verdict'] == 'INCOMPLETE'


def test_incomplete_evidence_never_keeps(monkeypatch):
  on, off = arm(nearer(), tid=CHANGED), arm(nearer(0.0))
  assert run(monkeypatch, on, off, [stop(None)])['verdict'] == 'NOT JUDGED'
  assert run(monkeypatch, on, off, [], spans=[dict(SPANS[0], lo=8.6)])['verdict'] == 'NOT JUDGED'
  cut = {k: v[:120] if v.ndim else v for k, v in on.items()}, {k: v[:120] if v.ndim else v for k, v in off.items()}
  assert run(monkeypatch, *cut, [stop(4.2)])['stops'][0]['unjudged'] == ['radar samples do not cover the wheel stop']
  for key, value in (('log_l1_status', np.zeros(N)), ('log_l1_vLead', np.full(N, 8.0)), ('log_l2_dRel', np.full(N, 40.0))):
    assert run(monkeypatch, dict(on, **{key: value}), off, [stop(4.2)])['verdict'] == 'INCOMPLETE', key


def test_a_live_rerun_that_differs_from_the_log_is_incomplete(monkeypatch):
  on = arm(nearer(), tid=CHANGED, log_d=nearer(0.0))
  tr = run(monkeypatch, on, arm(nearer(0.0)), [stop(4.2)])
  assert tr['verdict'] == 'INCOMPLETE' and tr['log_mismatch'] > 0
