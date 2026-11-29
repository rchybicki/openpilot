import json
from pathlib import Path
from types import SimpleNamespace

import pytest

import openpilot.selfdrive.controls.radard as radard
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib import stopping_flags

FIXTURE = json.loads((Path(__file__).parent / 'radard_2a0e_association.json').read_text())
TRUE_TRACK = 650819
FAR_RETURNS = {651562, 651649}
LEAD_FIELDS = ('status', 'radarTrackId', 'dRel', 'yRel', 'vRel', 'modelProb')


def tracks_of(points, v_ego):
  kp = radard.KalmanParams(DT_MDL)
  tracks = {}
  for tid, d, y, v_rel, measured in points:
    tracks[tid] = radard.Track(tid, v_rel + v_ego, kp)
    tracks[tid].update(d, y, v_rel, v_rel + v_ego, measured)
  return tracks


def model_lead(x, y=0.0, v=0.0, prob=0.95, x_std=2.0, y_std=0.5, v_std=1.0):
  return SimpleNamespace(x=[x], y=[y], v=[v], a=[0.0], xStd=[x_std], yStd=[y_std], vStd=[v_std], prob=prob)


def leads_of(tick, isd, lead_prob):
  tracks = tracks_of(tick['points'], tick['v_ego'])
  plan = SimpleNamespace(increasedStoppedDistance=isd)
  toggles = SimpleNamespace(lead_detection_probability=lead_prob)
  leads = [SimpleNamespace(**ld) for ld in tick['leads']]
  for ld in leads:
    for k in ('x', 'y', 'v', 'a', 'xStd', 'yStd', 'vStd'):
      setattr(ld, k, [getattr(ld, k)])
  one = radard.get_lead(tick['v_ego'], True, tracks, leads[0], tick['model_v_ego'], None, plan, toggles, low_speed_override=True)
  two = radard.get_lead(tick['v_ego'], True, tracks, leads[1], tick['model_v_ego'], None, plan, toggles, low_speed_override=False)
  return one, two


def fixture_leads():
  return [leads_of(tick, FIXTURE['isd'], FIXTURE['lead_detection_probability']) for tick in FIXTURE['ticks']]


def published(lead):
  return {k: lead.get(k) for k in LEAD_FIELDS} if lead['status'] else {'status': False}


def logged(lead):
  return {k: lead[k] for k in LEAD_FIELDS} if lead['status'] else {'status': False}


def excursion(tick):
  return tick['lead_one']['radarTrackId'] in FAR_RETURNS


def test_2a0e_fixture_covers_the_excursion():
  assert sum(map(excursion, FIXTURE['ticks'])) == 17
  assert all(any(p[0] == TRUE_TRACK for p in tick['points']) for tick in FIXTURE['ticks'])


def test_flag_off_reproduces_the_logged_leads_of_2a0e(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', False)
  for tick, (one, two) in zip(FIXTURE['ticks'], fixture_leads(), strict=True):
    assert published(one) == logged(tick['lead_one']), tick['t']
    assert published(two) == logged(tick['lead_two']), tick['t']


def test_flag_on_keeps_the_true_track_of_the_stopped_car_on_2a0e(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  for tick, (one, two) in zip(FIXTURE['ticks'], fixture_leads(), strict=True):
    true_d = next(p[1] for p in tick['points'] if p[0] == TRUE_TRACK)
    assert (one['radarTrackId'], one['dRel']) == (TRUE_TRACK, pytest.approx(true_d)), tick['t']
    assert (two['radarTrackId'], two['dRel']) == (TRUE_TRACK, pytest.approx(true_d)), tick['t']
    if tick['t'] < 1728.45:
      assert (published(one), published(two)) == (logged(tick['lead_one']), logged(tick['lead_two'])), tick['t']


def test_flag_on_below_the_stationary_speed_the_lead_stays_vision_matched_on_2a0e(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  slow = [(tick, one) for tick, (one, _) in zip(FIXTURE['ticks'], fixture_leads(), strict=True) if tick['v_ego'] < radard.V_EGO_STATIONARY]
  assert len(slow) == 6
  for tick, one in slow:
    assert tick['lead_one']['modelProb'] == 0.0
    assert (one['modelProb'], one['fcw']) == (pytest.approx(tick['leads'][0]['prob']), True), tick['t']


def lead_one(points, lead, v_ego=10.0):
  tracks = tracks_of(points, v_ego)
  plan = SimpleNamespace(increasedStoppedDistance=0.0)
  toggles = SimpleNamespace(lead_detection_probability=0.35)
  return radard.get_lead(v_ego, True, tracks, lead, v_ego, None, plan, toggles, low_speed_override=True)


V_EGO = 20.0
MOVING_LEAD = (1, 30.0, 0.0, -2.0, True)


@pytest.mark.parametrize('name, nearer', [
  ('adjacent_lane_car', (2, 28.0, 3.4, -2.0, True)),
  ('lane_change_old_lane_car', (2, 27.0, -3.0, -2.0, True)),
  ('half_lane_offset', (2, 28.5, 0.6, -2.0, True)),
  ('stationary_return_under_a_moving_lead', (2, 28.0, 0.1, -V_EGO, True)),
  ('slower_object_outside_the_speed_window', (2, 28.0, 0.1, -2.6, True)),
  ('nearer_than_the_span', (2, 25.5, 0.0, -2.0, True)),
  ('inside_the_minimum_spacing', (2, 29.75, 0.0, -2.0, True)),
])
@pytest.mark.parametrize('flag', [False, True])
def test_nearer_return_of_another_object_does_not_switch(monkeypatch, flag, name, nearer):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
  lead = lead_one([MOVING_LEAD, nearer], model_lead(31.5, v=18.0), v_ego=V_EGO)
  assert (lead['radarTrackId'], lead['dRel']) == (1, 30.0)


def test_a_return_in_the_radar_glitch_range_does_not_switch(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  lead = lead_one([(1, 3.0, 0.0, -6.0, True), (2, 0.6, 0.0, -6.0, True)], model_lead(4.5, v=0.0), v_ego=6.0)
  assert (lead['radarTrackId'], lead['dRel']) == (1, 3.0)


def test_nearer_slower_object_inside_the_speed_window_becomes_the_lead(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  lead = lead_one([MOVING_LEAD, (2, 27.0, 0.3, -2.4, True)], model_lead(31.5, v=18.0), v_ego=V_EGO)
  assert (lead['radarTrackId'], lead['dRel'], lead['vLead']) == (2, 27.0, pytest.approx(17.6))


@pytest.mark.parametrize('flag, expected', [(False, (1, 10.0)), (True, (2, 7.0))])
def test_stationary_clutter_in_front_of_a_stopped_lead_becomes_the_lead(monkeypatch, flag, expected):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', flag)
  v_ego = 6.0
  stopped_lead, clutter = (1, 10.0, 0.0, -v_ego, True), (2, 7.0, 0.3, -v_ego, False)
  lead = lead_one([stopped_lead, clutter], model_lead(11.5, v=0.0), v_ego=v_ego)
  assert (lead['radarTrackId'], lead['dRel']) == expected


def test_the_nearest_of_several_returns_wins(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  returns = [(1, 13.0, 0.2, -6.0, True), (2, 11.5, 0.1, -6.1, True), (3, 10.0, -0.1, -6.2, True)]
  lead = lead_one(returns, model_lead(14.5, v=0.0), v_ego=6.0)
  assert (lead['radarTrackId'], lead['dRel']) == (3, 10.0)


def test_the_chain_does_not_follow_returns_beyond_the_span_of_the_match(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'RADARD_NEAREST_RETURN', True)
  returns = [(1, 13.0, 0.0, -6.0, True), (2, 10.0, 0.0, -6.0, True), (3, 7.0, 0.0, -6.0, True)]
  lead = lead_one(returns, model_lead(14.5, v=0.0), v_ego=6.0)
  assert (lead['radarTrackId'], lead['dRel']) == (2, 10.0)
