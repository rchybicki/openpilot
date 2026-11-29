import numpy as np
import pytest

from openpilot.tools.stopping import drive_report as D

N = 200
T = np.arange(N) * 0.05
R = {'cc': np.array([[0.0, 0.0, 1.0]])}
SPANS = [dict(span='sp', route='r', lo=0.0, hi=10.0)]
LC_T = np.arange(0.0, 12.0, 0.01)
TRUE_D = np.where(T < 6.0, 15.0 - T, 9.0)


def arm(d, tid=7, v_ego=None, log_d=None, prob=0.0, release=None):
  d = np.broadcast_to(np.asarray(d, dtype=float), (N,)).copy()
  tid = np.broadcast_to(np.asarray(tid, dtype=float), (N,)).copy()
  out = dict(ns=(T * 1e9).astype(np.int64), origin_ns=np.array(0, dtype=np.int64), v_ego=np.full(N, 2.0) if v_ego is None else v_ego,
             rs_l1_status=np.ones(N), rs_l1_radarTrackId=tid, rs_l1_dRel=d, rs_l1_vLead=np.zeros(N),
             rs_l1_modelProb=np.broadcast_to(np.asarray(prob, dtype=float), (N,)).copy(), log_l1_status=np.ones(N), log_l1_radarTrackId=tid,
             log_l1_dRel=d if log_d is None else log_d, log_l1_vLead=np.zeros(N), rs_l2_dRel=np.zeros(N), log_l2_dRel=np.zeros(N))
  if release is not None:
    out.update(lc_t=LC_T, lc_wire=np.where(LC_T >= release, 0.5, -0.7), lc_gap_log=4.2 + np.maximum(LC_T - 8.5, 0.0))
  return out


def excursion(until=6.5, k=3.0, release_on=None, release_off=None):
  far = (T > 4.0) & (T < until)
  on = arm(TRUE_D, tid=9, prob=0.95, release=release_on)
  off = arm(TRUE_D + np.where(far, k, 0.0), tid=np.where(far, 7, 9), prob=0.95, release=release_off)
  return on, off


def stop(rest, t_launch=None, bookmark=None):
  return dict(id='s1', span='sp', kind='stop', t_ws=8.0, m=dict(rest=rest, lead_at_stop=True, vlead_at_stop=0.0, t_launch=t_launch, bookmark=bookmark))


def run(monkeypatch, on, off, stops, live=True, spans=SPANS):
  monkeypatch.setattr(D, 'run_arm', lambda base, overrides, spans, log, kind='replay', ref_key=None:
                      {'sp': on if overrides['RADARD_NEAREST_RETURN'] else off})
  return D.trial_near('RADARD_NEAREST_RETURN', D.TRIALS['RADARD_NEAREST_RETURN'], 'f' * 40, live, live, spans, stops, R, print)


def test_the_flag_keeping_a_vision_matched_stopped_car_keeps(monkeypatch):
  tr = run(monkeypatch, *excursion(k=0.6), [stop(4.2, bookmark=[8.5])])
  assert tr['verdict'] == 'KEEP' and tr['changed_stopped'] > 0 and tr['stops'][0]['changed'] > 0
  assert tr['stops'][0]['bookmark'] and '| s1 | True | 4.20 |' in '\n'.join(D.markdown_near({}, tr))


def test_a_rest_far_behind_the_lead_flag_off_published_last_is_a_look(monkeypatch):
  tr = run(monkeypatch, *excursion(k=3.0), [stop(3.3)])
  assert tr['verdict'] == 'LOOK' and tr['stops'][0]['look'][0].startswith('rest 3.3 + 3.00 m to the lead flag off published last')


def test_a_rest_under_the_floor_reverts(monkeypatch):
  tr = run(monkeypatch, *excursion(), [stop(2.9)])
  assert tr['verdict'] == 'REVERT' and tr['stops'][0]['why'] == ['rest 2.9 < 3.0']
  assert tr['revert'][0].startswith('REVERT: RADARD_NEAREST_RETURN = False')


@pytest.mark.parametrize('metric, value', [('a_stop', -0.66), ('felt', 1.34), ('deep300', -0.61)])
def test_a_harsh_changed_stop_is_a_look(monkeypatch, metric, value):
  s = stop(4.2)
  s['m'][metric] = value
  tr = run(monkeypatch, *excursion(k=0.6), [s])
  assert tr['verdict'] == 'LOOK' and tr['stops'][0]['look'] == [f'harsh stop after a changed approach: {metric} {value}']


@pytest.mark.parametrize('vlead', [0.5, -0.9])
def test_a_changed_stop_behind_a_creeping_lead_is_judged_against_the_floor(monkeypatch, vlead):
  s = stop(2.5)
  s['m']['vlead_at_stop'] = vlead
  tr = run(monkeypatch, *excursion(k=0.6), [s])
  assert tr['verdict'] == 'REVERT' and tr['stops'][0]['why'] == ['rest 2.5 < 3.0']
  s['m']['vlead_at_stop'] = D.NEAR['stopped_v']
  assert run(monkeypatch, *excursion(k=0.6), [s])['stops'] == []


def test_a_far_rest_after_a_change_early_in_the_approach_is_a_look(monkeypatch):
  on, off = excursion()
  tr = run(monkeypatch, on, off, [stop(6.4)])
  assert tr['verdict'] == 'LOOK' and 'rest 6.4 > 5.0 after a changed approach' in tr['stops'][0]['look']


def test_a_flag_on_lead_that_vision_never_matched_is_a_look(monkeypatch):
  clutter = (T > 4.0) & (T < 6.5)
  on = arm(TRUE_D - np.where(clutter, 3.0, 0.0), tid=np.where(clutter, 9, 7), prob=0.95)
  tr = run(monkeypatch, on, arm(TRUE_D, tid=7, prob=0.95), [stop(4.2)])
  assert tr['verdict'] == 'LOOK'
  assert 'flag-on lead track [9] never vision-matched without the flag (clutter or a real nearer object)' in tr['stops'][0]['look']


def test_more_identity_flips_than_flag_off_fail_the_counterfactual(monkeypatch):
  flicker = np.where(np.arange(N) % 2 == 0, 7, 9)
  tr = run(monkeypatch, arm(TRUE_D, tid=flicker, prob=0.95), arm(TRUE_D, tid=7, prob=0.95), [stop(4.2)], live=False)
  assert tr['verdict'] == 'FAIL' and tr['flips_off'] == 0 and tr['flips_on'] == N - 1 and tr['revert'] == []


@pytest.mark.parametrize('release_on, gap_rate, verdict', [(9.0, 1.0, 'KEEP'), (9.1, 1.0, 'LOOK'), (9.4, 1.0, 'REVERT'), (9.2, 2.0, 'REVERT')])
def test_a_launch_after_a_changed_lead_is_compared_between_the_arms(monkeypatch, release_on, gap_rate, verdict):
  on, off = excursion(k=0.6, release_on=release_on, release_off=9.0)
  on['lc_gap_log'] = 4.2 + gap_rate * np.maximum(LC_T - 8.5, 0.0)
  tr = run(monkeypatch, on, off, [stop(4.2, t_launch=9.5)])
  assert tr['verdict'] == verdict, tr['stops'][0]


def test_a_launch_without_a_replayed_release_is_not_judged(monkeypatch):
  tr = run(monkeypatch, *excursion(k=0.6), [stop(4.2, t_launch=9.5)])
  assert tr['verdict'] == 'NOT JUDGED' and tr['stops'][0]['unjudged'] == ['no replayed release in both arms']


def test_ticks_certified_only_with_the_flag_are_a_look(monkeypatch):
  close = np.full(N, 3.0)
  tr = run(monkeypatch, arm(close, tid=9, prob=0.95), arm(close, tid=9), [stop(4.2)])
  assert tr['certified'] > 0 and tr['verdict'] == 'LOOK'


def test_no_changed_lead_is_not_judged_and_a_missing_span_is_incomplete(monkeypatch):
  on, _ = excursion()
  assert run(monkeypatch, on, on, [stop(4.2)])['verdict'] == 'NOT JUDGED'
  assert run(monkeypatch, 'ERROR missing rlog', on, [stop(4.2)])['verdict'] == 'INCOMPLETE'


def test_incomplete_evidence_never_keeps(monkeypatch):
  on, off = excursion()
  assert run(monkeypatch, on, off, [stop(None)])['verdict'] == 'NOT JUDGED'
  assert run(monkeypatch, on, off, [], spans=[dict(SPANS[0], lo=6.6)])['verdict'] == 'NOT JUDGED'
  cut = {k: v[:120] if v.ndim else v for k, v in on.items()}, {k: v[:120] if v.ndim else v for k, v in off.items()}
  assert run(monkeypatch, *cut, [stop(4.2)])['stops'][0]['unjudged'] == ['radar samples do not cover the wheel stop']
  for key, value in (('log_l1_status', np.zeros(N)), ('log_l1_vLead', np.full(N, 8.0)), ('log_l2_dRel', np.full(N, 40.0))):
    assert run(monkeypatch, dict(on, **{key: value}), off, [stop(4.2)])['verdict'] == 'INCOMPLETE', key


def test_a_live_rerun_that_differs_from_the_log_is_incomplete(monkeypatch):
  on, off = excursion()
  tr = run(monkeypatch, dict(on, log_l1_dRel=off['rs_l1_dRel']), off, [stop(4.2)])
  assert tr['verdict'] == 'INCOMPLETE' and tr['log_mismatch'] > 0
