import json

import pytest

from cereal import messaging
from openpilot.tools.stopping.sim import recorded

PLAN = dict(tFollow=1.45, increasedStoppedDistance=2.5, dangerFactor=0.9)


def new_plan(t):
  plan = messaging.new_message('frogpilotPlan')
  plan.logMonoTime = t
  for k, v in PLAN.items():
    setattr(plan.frogpilotPlan, k, v)
  return plan


def new_state(t, toggles):
  state = messaging.new_message('frogpilotProcessState')
  state.logMonoTime = t
  state.frogpilotProcessState.frogpilotToggles = json.dumps(toggles)
  return state


def new_base_log():
  cs = messaging.new_message('carState')
  cs.logMonoTime, cs.carState.vEgo = 2, 3.5
  msgs = (new_plan(1), cs, new_state(3, {'stop': 1}), new_plan(4), new_state(5, {'stop': 2}), new_plan(6))
  return b''.join(m.to_bytes() for m in msgs)


def old_base_log():
  ev = recorded.log().Event.new_message()
  plan = ev.init('frogpilotPlan')
  for k, v in PLAN.items():
    setattr(plan, k, v)
  plan.frogpilotToggles = json.dumps({'stop': 9})
  return ev.to_bytes()


def plan_stops(events):
  return [json.loads(e.frogpilotPlan.frogpilotToggles)['stop'] for e in events if e.which() == 'frogpilotPlan']


@pytest.mark.skipif(recorded.tree_is_recorded(), reason='the tree decodes the logs with the recording schema')
def test_a_new_base_log_reads_its_frogpilot_events_in_the_recorded_schema_with_the_latest_toggles():
  events = recorded.read_events(new_base_log(), previous=lambda: json.dumps({'stop': 0}))

  assert [e.which() for e in events] == ['frogpilotPlan', 'carState', 'frogpilotProcessState', 'frogpilotPlan', 'frogpilotProcessState',
                                         'frogpilotPlan']
  plans = [e for e in events if e.which() == 'frogpilotPlan']
  assert all(recorded.is_recorded(p) for p in plans)
  assert plan_stops(events) == [0, 1, 2]
  assert [p.logMonoTime for p in plans] == [1, 4, 6]
  for k, v in PLAN.items():
    assert getattr(plans[0].frogpilotPlan, k) == pytest.approx(v), k
  assert events[1].carState.vEgo == pytest.approx(3.5)
  assert not recorded.is_recorded(events[2])


@pytest.mark.skipif(recorded.tree_is_recorded(), reason='the tree decodes the logs with the recording schema')
def test_an_old_base_log_keeps_its_own_frogpilot_plan():
  (plan,) = recorded.read_events(old_base_log())

  assert recorded.is_recorded(plan)
  assert json.loads(plan.frogpilotPlan.frogpilotToggles) == {'stop': 9}
  assert plan.frogpilotPlan.increasedStoppedDistance == pytest.approx(2.5)


@pytest.mark.skipif(recorded.tree_is_recorded(), reason='the tree decodes the logs with the recording schema')
def test_without_an_earlier_state_a_plan_keeps_the_files_first_state():
  assert plan_stops(recorded.read_events(new_base_log())) == [1, 1, 2]


@pytest.mark.skipif(recorded.tree_is_recorded(), reason='the tree decodes the logs with the recording schema')
def test_a_plan_before_a_segments_first_state_takes_the_previous_segments_last_state(tmp_path):
  for seg, msgs in ((0, (new_state(1, {'stop': 4}), new_plan(2), new_state(3, {'stop': 5}))), (1, (new_plan(4), new_state(5, {'stop': 6}), new_plan(6)))):
    (tmp_path / f'route--{seg}').mkdir()
    (tmp_path / f'route--{seg}' / 'rlog').write_bytes(b''.join(m.to_bytes() for m in msgs))

  assert plan_stops(recorded.read_rlog(tmp_path / 'route--1' / 'rlog')) == [5, 6]
  assert plan_stops(recorded.read_rlog(tmp_path / 'route--0' / 'rlog')) == [4]
