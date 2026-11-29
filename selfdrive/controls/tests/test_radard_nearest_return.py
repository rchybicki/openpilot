import json
from pathlib import Path
from types import SimpleNamespace

import pytest

import openpilot.selfdrive.controls.radard as radard
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib import stopping_flags
from openpilot.selfdrive.controls.tests import test_radard_lane_change_leads as lane_change

FIXTURE = json.loads((Path(__file__).parent / 'radard_2a0e_association.json').read_text())
TRUE_TRACK = 650819
FAR_RETURNS = {651562, 651649}
LEAD_FIELDS = ('status', 'radarTrackId', 'dRel', 'yRel', 'vRel', 'modelProb')
LaneChangeState = radard.LaneChangeState


def model_in(state):
  return SimpleNamespace(meta=SimpleNamespace(laneChangeState=state))


def tracks_of(points, v_ego):
  kp = radard.KalmanParams(DT_MDL)
  tracks = {}
  for tid, d, y, v_rel, measured in points:
    tracks[tid] = radard.Track(tid, v_rel + v_ego, kp)
    tracks[tid].update(d, y, v_rel, v_rel + v_ego, measured)
  return tracks


def model_lead(x, y=0.0, v=0.0, prob=0.95, x_std=2.0, y_std=0.5, v_std=1.0):
  return SimpleNamespace(x=[x], y=[y], v=[v], a=[0.0], xStd=[x_std], yStd=[y_std], vStd=[v_std], prob=prob)


def leads_of(tick):
  tracks = tracks_of(tick['points'], tick['v_ego'])
  plan = SimpleNamespace(increasedStoppedDistance=FIXTURE['isd'])
  toggles = SimpleNamespace(lead_detection_probability=FIXTURE['lead_detection_probability'])
  model = model_in(tick['lane_change_state'])
  leads = [SimpleNamespace(**ld) for ld in tick['leads']]
  for ld in leads:
    for k in ('x', 'y', 'v', 'a', 'xStd', 'yStd', 'vStd'):
      setattr(ld, k, [getattr(ld, k)])
  one = radard.get_lead(tick['v_ego'], True, tracks, leads[0], tick['model_v_ego'], model, plan, toggles, low_speed_override=True)
  two = radard.get_lead(tick['v_ego'], True, tracks, leads[1], tick['model_v_ego'], model, plan, toggles, low_speed_override=False)
  return one, two


def fixture_leads(monkeypatch, flag):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
  return [leads_of(tick) for tick in FIXTURE['ticks']]


def fields(lead):
  return {k: lead.get(k) for k in LEAD_FIELDS} if lead['status'] else {'status': False}


def excursion(tick):
  return tick['lead_one']['radarTrackId'] in FAR_RETURNS


def lead_one(points, lead, v_ego=10.0, state=LaneChangeState.off):
  tracks = tracks_of(points, v_ego)
  plan = SimpleNamespace(increasedStoppedDistance=0.0)
  toggles = SimpleNamespace(lead_detection_probability=0.35)
  return radard.get_lead(v_ego, True, tracks, lead, v_ego, model_in(state), plan, toggles, low_speed_override=True)


def test_2a0e_fixture_covers_the_excursion():
  assert sum(map(excursion, FIXTURE['ticks'])) == 17
  assert all(any(p[0] == TRUE_TRACK for p in tick['points']) for tick in FIXTURE['ticks'])
  assert min(tick['v_ego'] for tick in FIXTURE['ticks'] if excursion(tick)) >= radard.V_EGO_STATIONARY


def test_flag_off_reproduces_the_logged_leads_of_2a0e(monkeypatch):
  for tick, (one, two) in zip(FIXTURE['ticks'], fixture_leads(monkeypatch, False), strict=True):
    assert fields(one) == fields(tick['lead_one']), tick['t']
    assert fields(two) == fields(tick['lead_two']), tick['t']


def test_flag_on_keeps_the_true_track_of_the_stopped_car_on_2a0e(monkeypatch):
  for tick, (one, two) in zip(FIXTURE['ticks'], fixture_leads(monkeypatch, True), strict=True):
    true_d = next(p[1] for p in tick['points'] if p[0] == TRUE_TRACK)
    assert (one['radarTrackId'], one['dRel']) == (TRUE_TRACK, pytest.approx(true_d)), tick['t']
    assert fields(two) == fields(tick['lead_two']), tick['t']
    if tick['t'] < 1728.45 or tick['v_ego'] < radard.V_EGO_STATIONARY:
      assert fields(one) == fields(tick['lead_one']), tick['t']


def test_flag_on_never_publishes_a_farther_or_faster_lead_on_2a0e(monkeypatch):
  off, on = fixture_leads(monkeypatch, False), fixture_leads(monkeypatch, True)
  for (a, _), (b, _) in zip(off, on, strict=True):
    assert b['dRel'] <= a['dRel'] + 1e-9
    assert b['vLead'] <= a['vLead'] + radard.NEAREST_RETURN_V_MPS


V_EGO = 20.0
MOVING_LEAD = (1, 30.0, 0.0, -2.0, True)


@pytest.mark.parametrize('name, nearer', [
  ('adjacent_lane_car', (2, 28.0, 3.4, -2.0, True)),
  ('lane_change_old_lane_car', (2, 27.0, -3.0, -2.0, True)),
  ('half_lane_offset', (2, 28.5, 0.6, -2.0, True)),
  ('stationary_return_under_a_moving_lead', (2, 28.0, 0.1, -V_EGO, True)),
  ('slower_object_outside_the_speed_window', (2, 28.0, 0.1, -2.6, True)),
  ('co_moving_return_of_a_moving_lead', (2, 27.0, 0.3, -2.4, True)),
  ('nearer_than_the_span', (2, 25.5, 0.0, -2.0, True)),
  ('inside_the_minimum_spacing', (2, 29.75, 0.0, -2.0, True)),
])
@pytest.mark.parametrize('flag', [False, True])
def test_a_moving_lead_keeps_its_match(monkeypatch, flag, name, nearer):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
  lead = lead_one([MOVING_LEAD, nearer], model_lead(31.5, v=18.0), v_ego=V_EGO)
  assert (lead['radarTrackId'], lead['dRel']) == (1, 30.0)


def test_a_departing_lead_keeps_its_match_and_speeds(monkeypatch):
  tracks = [(1, 25.0, 0.0, 0.4, True), (2, 22.0, 0.0, 0.86, True)]
  out = {}
  for flag in (False, True):
    monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
    out[flag] = lead_one(tracks, model_lead(26.52, v=5.4), v_ego=5.0)
  assert out[True] == out[False] and out[True]['radarTrackId'] == 1


STOPPED_LEAD, STOPPED_RETURN = (1, 10.0, 0.0, -6.0, True), (2, 8.0, 0.1, -6.0, True)


@pytest.mark.parametrize('state, expected', [(LaneChangeState.off, 2), (LaneChangeState.preLaneChange, 1),
                                             (LaneChangeState.laneChangeStarting, 1), (LaneChangeState.laneChangeFinishing, 1)])
def test_a_stopped_lead_takes_its_nearer_return_only_outside_a_lane_change(monkeypatch, state, expected):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  assert lead_one([STOPPED_LEAD, STOPPED_RETURN], model_lead(11.5), v_ego=6.0, state=state)['radarTrackId'] == expected


def test_below_the_stationary_speed_the_low_speed_override_keeps_its_choice(monkeypatch):
  tracks = [(1, 12.0, 0.9, 5.0, True), (2, 8.5, 1.3, 5.1, True), (3, 9.0, 0.0, -3.0, True)]
  out = {}
  for flag in (False, True):
    monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
    out[flag] = lead_one(tracks, model_lead(13.52, y=-0.9, v=8.0), v_ego=3.0)
  assert out[True] == out[False] and (out[True]['radarTrackId'], out[True]['modelProb']) == (3, 0.0)
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  assert lead_one([STOPPED_LEAD, STOPPED_RETURN], model_lead(11.5), v_ego=3.9)['modelProb'] == 0.0


def test_a_lane_change_publishes_what_flag_off_publishes(monkeypatch):
  monkeypatch.setitem(lane_change.CASES, 'exempt', (lane_change.LaneChangeDirection.left, [(100, 30.0, 0.55, 20.0), (200, 27.0, 0.15, 20.0)],
                                                    [(31.52, 0.95), (31.52, 0.95)]))
  out = {}
  for flag in (False, True):
    monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
    out[flag] = lane_change.run_case('exempt')
  assert out[True] == out[False]


def tracked(tid, d, speeds, v_ego, y=0.0):
  track = radard.Track(tid, speeds[0], radard.KalmanParams(DT_MDL))
  for v in speeds:
    track.update(d, y, v - v_ego, v, True)
  return track


@pytest.mark.parametrize('match_speeds, nearer_speeds, nearer_d, nearer_y', [
  pytest.param([3.65 - 0.075 * k for k in range(41)], [0.9] * 41, 11.6, 0.0, id='braking'),
  pytest.param([0.0] * 41, [0.95] * 40 + [0.45], 11.6, 0.0, id='vLeadK'),
  pytest.param([2.1] * 20 + [2.1 - 0.03 * k for k in range(1, 41)], [1.55] * 29 + [1.55 - 0.02 * k for k in range(1, 32)], 11.65, 0.0, id='tau_braking'),
  pytest.param([0.0] * 34 + [0.03 * k for k in range(1, 27)], [-0.4] * 30 + [-0.4 + 0.04 * k for k in range(1, 31)], 11.69, 0.0, id='tau_accelerating'),
  pytest.param([1.0 - 0.03 * k for k in range(26)], [0.28] * 41, 11.6, 0.0, id='aLeadK'),
  pytest.param([0.9] * 41, [0.3] * 41, 11.6, 0.0, id='vRel'),
  pytest.param([0.0] * 41, [0.0] * 41, 11.6, 0.6, id='yRel'),
  pytest.param([0.0] * 41, [0.0] * 41, 11.8, 0.0, id='min_spacing'),
  pytest.param([0.97] * 41, [1.01] * 41, 11.6, 0.0, id='nearer_moving'),
  pytest.param([1.2] * 41, [0.9] * 41, 11.6, 0.0, id='match_moving'),
])
def test_a_nearer_return_that_fails_one_condition_keeps_the_match(monkeypatch, match_speeds, nearer_speeds, nearer_d, nearer_y):
  out = {}
  for flag in (False, True):
    monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
    tracks = {1: tracked(1, 12.0, match_speeds, 5.0), 2: tracked(2, nearer_d, nearer_speeds, 5.0, nearer_y)}
    lead = radard.get_lead(5.0, True, tracks, model_lead(13.52, v=match_speeds[-1]), 5.0, model_in(LaneChangeState.off),
                           SimpleNamespace(increasedStoppedDistance=0.0), SimpleNamespace(lead_detection_probability=0.35))
    out[flag] = (lead['radarTrackId'], lead['aLeadK'], lead['aLeadTau'])
  assert out[True] == out[False] and out[True][0] == 1


@pytest.mark.parametrize('v_ego', [3.9, 4.2, 6.0])
def test_lead_two_publishes_what_flag_off_publishes(monkeypatch, v_ego):
  out = {}
  for flag in (False, True):
    monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
    tracks = tracks_of([(1, 10.0, 0.0, -v_ego, True), (2, 8.0, 0.1, -v_ego, True)], v_ego)
    out[flag] = radard.get_lead(v_ego, True, tracks, model_lead(11.5), v_ego, model_in(LaneChangeState.off), SimpleNamespace(increasedStoppedDistance=0.0),
                                SimpleNamespace(lead_detection_probability=0.35), low_speed_override=False)
  assert out[True] == out[False] and out[True]['radarTrackId'] == 1


def test_a_return_in_the_radar_glitch_range_does_not_switch(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  lead = lead_one([(1, 3.0, 0.0, -6.0, True), (2, 0.6, 0.0, -6.0, True)], model_lead(4.5), v_ego=6.0)
  assert (lead['radarTrackId'], lead['dRel']) == (1, 3.0)


@pytest.mark.parametrize('match, nearer', [((1, 12.0, 0.8), (2, 9.0, 1.2)), ((1, 29.0, 0.0), (2, 26.0, 0.1))])
@pytest.mark.parametrize('v_ego', [3.97, 3.99, 4.0, 4.01, 4.2])
def test_a_return_outside_the_low_speed_area_keeps_the_match_on_both_sides_of_the_stationary_speed(monkeypatch, match, nearer, v_ego):
  points = [(*match, -v_ego, True), (*nearer, -v_ego, True)]
  out = {}
  for flag in (False, True):
    monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
    lead = lead_one(points, model_lead(match[1] + radard.RADAR_TO_CAMERA, y=-match[2]), v_ego=v_ego)
    out[flag] = (lead['radarTrackId'], lead['dRel'])
  assert out[True] == out[False] == (1, match[1])


@pytest.mark.parametrize('flag, expected', [(False, (1, 10.0)), (True, (2, 7.0))])
def test_cost_stationary_clutter_in_front_of_a_stopped_lead_is_published_as_the_lead(monkeypatch, flag, expected):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
  lead = lead_one([(1, 10.0, 0.0, -6.0, True), (2, 7.0, 0.3, -6.0, False)], model_lead(11.5), v_ego=6.0)
  assert (lead['radarTrackId'], lead['dRel']) == expected


def test_the_nearest_of_several_returns_wins(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  returns = [(1, 13.0, 0.2, -6.0, True), (2, 11.5, 0.1, -6.1, True), (3, 10.0, -0.1, -6.2, True)]
  lead = lead_one(returns, model_lead(14.5), v_ego=6.0)
  assert (lead['radarTrackId'], lead['dRel']) == (3, 10.0)


def test_the_chain_does_not_follow_returns_beyond_the_span_of_the_match(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  returns = [(1, 13.0, 0.0, -6.0, True), (2, 10.0, 0.0, -6.0, True), (3, 7.0, 0.0, -6.0, True)]
  lead = lead_one(returns, model_lead(14.5), v_ego=6.0)
  assert (lead['radarTrackId'], lead['dRel']) == (2, 10.0)
