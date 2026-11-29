import numpy as np
import pytest

from openpilot.tools.stopping import drive_report as D

N = 200
T = np.arange(N) * 0.05
R = {'cc': np.array([[0.0, 0.0, 1.0]])}
SPANS = [dict(span='sp', route='r', lo=0.0, hi=10.0)]


def arm(d, tid=7, v_ego=None, log_d=None):
  d = np.broadcast_to(np.asarray(d, dtype=float), (N,)).copy()
  tid = np.broadcast_to(np.asarray(tid, dtype=float), (N,)).copy()
  return dict(ns=(T * 1e9).astype(np.int64), origin_ns=np.array(0, dtype=np.int64),
              v_ego=np.full(N, 2.0) if v_ego is None else v_ego, rs_l1_status=np.ones(N), rs_l1_radarTrackId=tid, rs_l1_dRel=d,
              rs_l1_vLead=np.zeros(N), log_l1_radarTrackId=tid, log_l1_dRel=d if log_d is None else log_d)


def stop(rest, t_launch=None, bookmark=None):
  return dict(id='s1', span='sp', kind='stop', t_ws=8.0, m=dict(rest=rest, lead_at_stop=True, vlead_at_stop=0.0, t_launch=t_launch, bookmark=bookmark))


def run(monkeypatch, on, off, stops, live=True):
  monkeypatch.setattr(D, 'run_arm', lambda base, overrides, spans, log, kind='replay', ref_key=None:
                      {'sp': on if overrides['RADARD_NEAREST_RETURN'] else off})
  return D.trial_near('RADARD_NEAREST_RETURN', D.TRIALS['RADARD_NEAREST_RETURN'], 'f' * 40, live, live, SPANS, stops, R, print)


def nearer(k=3.0):
  return np.where(T < 6.0, 15.0 - T, 9.0) - np.where((T > 4.0) & (T < 8.5), k, 0.0)


def test_a_nearer_stopped_lead_that_rests_in_the_band_keeps(monkeypatch):
  tr = run(monkeypatch, arm(nearer(), tid=np.where((T > 4.0) & (T < 8.5), 9, 7)), arm(nearer(0.0)), [stop(4.2, bookmark=[8.5])])
  assert tr['verdict'] == 'KEEP' and tr['changed_stopped'] > 0 and tr['stops'][0]['shift'] == pytest.approx(3.0)
  assert tr['stops'][0]['bookmark'] and '| s1 | True | 4.20 |' in '\n'.join(D.markdown_near({}, tr))


@pytest.mark.parametrize('rest, why', [(2.9, 'rest 2.9 < 3.0'), (6.0, 'rest 6.0 > 5.0 behind a lead 3.0 m nearer than flag-off')])
def test_a_rest_under_the_floor_or_far_behind_a_nearer_lead_reverts(monkeypatch, rest, why):
  tr = run(monkeypatch, arm(nearer(), tid=np.where((T > 4.0) & (T < 8.5), 9, 7)), arm(nearer(0.0)), [stop(rest)])
  assert tr['verdict'] == 'REVERT' and tr['stops'][0]['why'] == [why]
  assert tr['revert'][0].startswith('REVERT: RADARD_NEAREST_RETURN = False')


def test_more_identity_flips_than_flag_off_fail_the_counterfactual(monkeypatch):
  flicker = np.where(np.arange(N) % 2 == 0, 7, 9)
  tr = run(monkeypatch, arm(nearer(0.0), tid=flicker), arm(nearer(0.0)), [stop(4.2)], live=False)
  assert tr['verdict'] == 'FAIL' and tr['flips_off'] == 0 and tr['flips_on'] == N - 1 and tr['revert'] == []


def test_a_launch_after_a_changed_lead_is_a_look(monkeypatch):
  tr = run(monkeypatch, arm(nearer(), tid=np.where((T > 4.0) & (T < 8.5), 9, 7)), arm(nearer(0.0)), [stop(4.2, t_launch=9.0)])
  assert tr['verdict'] == 'LOOK' and tr['stops'][0]['look']


def test_no_changed_lead_is_not_judged_and_a_missing_span_is_incomplete(monkeypatch):
  assert run(monkeypatch, arm(nearer(0.0)), arm(nearer(0.0)), [stop(4.2)])['verdict'] == 'NOT JUDGED'
  assert run(monkeypatch, 'ERROR missing rlog', arm(nearer(0.0)), [stop(4.2)])['verdict'] == 'INCOMPLETE'


def test_a_live_rerun_that_differs_from_the_log_is_incomplete(monkeypatch):
  on = arm(nearer(), tid=np.where((T > 4.0) & (T < 8.5), 9, 7), log_d=nearer(0.0))
  tr = run(monkeypatch, on, arm(nearer(0.0)), [stop(4.2)])
  assert tr['verdict'] == 'INCOMPLETE' and tr['log_mismatch'] > 0
