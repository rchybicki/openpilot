import math
import random
from dataclasses import replace

import pytest

from openpilot.selfdrive.controls.lib import stopping_flags
from openpilot.selfdrive.controls.lib.stopping_service import StoppingService
from openpilot.selfdrive.controls.lib.tests.test_longcontrol_fast_release import DummyCarState, DummyFrogPilotToggles
from openpilot.selfdrive.controls.lib.tests.test_stopping_service import make_signals
from openpilot.selfdrive.controls.tests import test_stopping_stage1 as stage1
from openpilot.selfdrive.controls.tests.test_delivered_landing import APPROACH, DT, HAZARDS, run

lc = stage1.lc

EASE_EDGE = stopping_flags.A_LAND_DELIVERED + stopping_flags.AEGO_LAND_BIAS
STALL_EDGE = stopping_flags.A_LAND_STALL
BRAKING, SETTLED, STALLED = -.6, -.26, -.1
EASE_STEP = stopping_flags.J_LAND * DT
BACKOFF_STEP = StoppingService().p.J_TERMINAL_DESCENT * DT

BASE_2963857BA1_COMMANDS = {
  .30: [-.5, -.488, -.38, -.38, -.38, -.38, -.422, -.482] + [-.5] * 23,
  .12: [-.5, -.488] + [-.38] * 9 + [-.44] + [-.5] * 6,
}


@pytest.fixture(autouse=True)
def flags(monkeypatch):
  monkeypatch.setattr(stopping_flags, 'FLAT_LANDING', True)
  monkeypatch.setattr(stopping_flags, 'DELIVERED_LANDING', True)
  monkeypatch.setattr(stopping_flags, 'LANDING_LEAD_TOLERANCE', True)
  monkeypatch.setattr(stopping_flags, 'LANDING_BACKOFF', True)


class Landing:
  def __init__(self, gap=5., v=.44):
    self.svc = StoppingService()
    self.approach(v)
    self.gap, self.age = gap, 10.

  def approach(self, v):
    self.svc._last_cmd, self.svc._floor_v_peak = -.5, .6
    self.v = v

  def frame(self, a_ego, *, v=None, gap=None, age=None, a_coast=0., latch=True, dropout=False, dts=10., a_target=None, fcw=False, lead_a=0.,
            engaged=True):
    self.v = self.v - .0005 if v is None else v
    self.age += DT
    signals = replace(make_signals(d_gap=self.gap if gap is None else gap, a_coast=a_coast, latch=latch, dropout=dropout,
                                   gap_source='decay' if dropout else None), track_age_s=self.age if age is None else age)
    result = self.svc.update(engaged=engaged, v_ego=self.v, a_ego=a_ego, a_target=a_target, should_stop=True, dts_planner=dts, planner_min_limit=-3.5,
                             signals=signals, lead_status=not dropout, lead_v=0., wire_accel=self.svc._last_cmd, dt=DT,
                             a_target_trajectory=a_target, prev_wire=self.svc._last_cmd, fcw=fcw, lead_a=lead_a)
    self.debug = result.debug
    return self.svc._land_up, result.accel

  def frames(self, n, a_ego, **inputs):
    return [self.frame(a_ego, **inputs) for _ in range(n)]


def steps(rows, column):
  return [b[column] - a[column] for a, b in zip(rows, rows[1:], strict=False)]


def test_stall_backs_off_then_holds_then_eases_again():
  landing = Landing()
  rows = landing.frames(12, BRAKING)
  easing = len(rows)
  rows += landing.frames(8, STALLED)
  settling = len(rows)
  rows += landing.frames(35, SETTLED)
  easing_again = len(rows)
  rows += landing.frames(6, BRAKING)
  for column in (0, 1):
    change = steps(rows, column)
    assert change[:easing - 1] == pytest.approx([EASE_STEP] * (easing - 1))
    assert change[easing - 1:settling - 1] == pytest.approx([-BACKOFF_STEP] * 8)
    assert change[settling - 1:easing_again - 1] == pytest.approx([0.] * 35)
    assert change[easing_again - 1:] == pytest.approx([EASE_STEP] * 6)
  assert not landing.svc._land_failsafe


@pytest.mark.parametrize('a_ego, step', [(STALL_EDGE + 1e-6, -BACKOFF_STEP), (STALL_EDGE, 0.), (SETTLED, 0.), (EASE_EDGE, 0.), (EASE_EDGE - 1e-6, EASE_STEP)])
def test_hysteresis_edges(a_ego, step):
  landing = Landing()
  landing.frames(8, BRAKING)
  before = landing.frames(40, SETTLED)[-1]
  assert landing.frame(a_ego)[0] - before[0] == pytest.approx(step, abs=1e-12)
  assert not landing.svc._land_failsafe


def test_complete_back_off_ends_at_the_flat_landing_and_may_ease_again():
  landing = Landing()
  landing.frames(12, BRAKING)
  up, command = landing.frames(60, STALLED)[-1]
  assert up == 0. and command == pytest.approx(stopping_flags.A_FLOOR) and landing.svc.landing_up is None
  assert not landing.svc._land_failsafe
  assert landing.frame(BRAKING)[0] == pytest.approx(EASE_STEP)


def test_repeated_stalls_stay_between_the_flat_landing_and_the_command_bound():
  landing = Landing()
  rows = [row for _ in range(6) for a_ego in (BRAKING, STALLED) for row in landing.frames(25, a_ego)]
  assert all(stopping_flags.A_FLOOR - 1e-9 <= command <= stopping_flags.A_LAND_CMD_MIN + 1e-9 for _, command in rows)
  assert max(steps(rows, 1)) <= EASE_STEP + 1e-9 and min(steps(rows, 1)) >= -BACKOFF_STEP - 1e-9
  assert sum(b > 0. >= a for a, b in zip(steps(rows, 0), steps(rows, 0)[1:], strict=False)) == 5


def test_re_press_near_rest_is_unchanged():
  landing = Landing()
  landing.frames(12, BRAKING)
  rows = landing.frames(5, BRAKING, v=landing.svc.p.V_CREEP_HOLD_SECURE)
  assert steps(rows, 0) == pytest.approx([-BACKOFF_STEP] * 4)


def _internal(attribute):
  def apply(landing):
    setattr(landing.svc, attribute, True)
    return {}
  return apply


SAFETY_LANE = dict(a_target=-1., lead_a=-.4)
THIN_GAP = StoppingService().p.D_REST_MIN + StoppingService().p.NORM_GAP_MARGIN_M
LATCHES = {
  'nearer_radar_gap': lambda landing: dict(gap=landing.gap - .6),
  'nearer_planner_stop': lambda landing: dict(dts=0.),
  'track_age': lambda landing: dict(age=.6),
  'unconfirmed_lead': lambda landing: dict(latch=False),
  'thin_gap': lambda landing: dict(gap=THIN_GAP - .05),
  'uphill': lambda landing: dict(a_coast=landing.svc.p.NORM_A_COAST_MIN),
  'monitor': _internal('_mon_triggered'),
  'fast_deepen': _internal('_fast_deepen'),
  'dropout': lambda landing: dict(dropout=True),
  'fcw': lambda landing: dict(fcw=True),
  'missing_acceleration': lambda landing: dict(a_ego=math.nan),
  'deeper_safety_lane': lambda landing: SAFETY_LANE,
}
LANDING_STATES = {'easing': (1, BRAKING), 'stalled': (3, STALLED), 'settled': (3, SETTLED), 'backed_off': (60, STALLED)}


def lane_binds_below_the_flat_landing(debug):
  return debug['safety_binding'] and not debug['attr_live'] and debug['a_plan'] < stopping_flags.A_FLOOR


@pytest.mark.parametrize('before', list(LANDING_STATES))
@pytest.mark.parametrize('hazard', list(LATCHES))
def test_every_hazard_still_latches_for_good(hazard, before):
  landing = Landing(gap=THIN_GAP + .1 if hazard == 'thin_gap' else 5.)
  landing.frames(12, BRAKING)
  frames, a_ego = LANDING_STATES[before]
  landing.frames(frames, a_ego)
  assert not landing.svc._land_failsafe
  landing.frame(**{'a_ego': a_ego, **LATCHES[hazard](landing)})
  assert landing.svc._land_failsafe
  assert hazard != 'deeper_safety_lane' or lane_binds_below_the_flat_landing(landing.debug)
  landing.svc._mon_triggered = landing.svc._fast_deepen = False
  ups = [landing.svc._land_up] + [up for up, _ in landing.frames(60, BRAKING)]
  assert landing.svc._land_failsafe
  assert all(b == pytest.approx(max(a - BACKOFF_STEP, 0.)) for a, b in zip(ups, ups[1:], strict=False))


def with_and_without_the_flag(monkeypatch, drive):
  out = []
  for on in (True, False):
    monkeypatch.setattr(stopping_flags, 'LANDING_BACKOFF', on)
    landing = Landing()
    out.append((landing, drive(landing)))
  return out


@pytest.mark.parametrize('pulse', [1, 5, 20])
@pytest.mark.parametrize('eased, stalled, ease_left', [(5, 12, 0.), (5, 30, 0.), (8, 15, BACKOFF_STEP), (8, 16, 0.)])
def test_a_safety_lane_after_the_back_off_ends_the_ease_for_this_stop(monkeypatch, eased, stalled, ease_left, pulse):
  def drive(landing):
    rows = landing.frames(eased, BRAKING) + landing.frames(stalled, STALLED)
    assert rows[-1][0] == pytest.approx(ease_left, abs=1e-12)
    for _ in range(pulse):
      rows.append(landing.frame(STALLED, **SAFETY_LANE))
      assert lane_binds_below_the_flat_landing(landing.debug) and rows[-1][0] == 0.
    return rows + landing.frames(60, BRAKING)

  (landing, on), (_, off) = with_and_without_the_flag(monkeypatch, drive)
  assert landing.svc._land_failsafe
  assert [command for _, command in on] == [command for _, command in off]
  assert on[-1] == (0., pytest.approx(stopping_flags.A_FLOOR))
  assert min(command for _, command in on) < stopping_flags.A_FLOOR - .01


def test_a_safety_lane_above_the_descent_speed_still_ends_the_ease(monkeypatch):
  def drive(landing):
    rows = landing.frames(5, BRAKING) + landing.frames(12, STALLED)
    for _ in range(5):
      rows.append(landing.frame(STALLED, v=landing.svc.p.V_DESCENT_START + .02, **SAFETY_LANE))
      assert lane_binds_below_the_flat_landing(landing.debug)
    landing.v = .44
    return rows + landing.frames(60, BRAKING)

  (landing, on), (_, off) = with_and_without_the_flag(monkeypatch, drive)
  assert landing.svc._land_failsafe and [command for _, command in on] == [command for _, command in off]


def test_a_lane_lighter_than_the_flat_landing_leaves_the_stall_recovery():
  landing = Landing()
  landing.frames(5, BRAKING)
  landing.frames(12, STALLED)
  for _ in range(5):
    landing.frame(STALLED, v=landing.svc.p.V_DESCENT_START + .02, a_target=-.3, lead_a=-.4)
    assert landing.debug['safety_binding'] and landing.debug['a_plan'] == pytest.approx(-.3)
  landing.v = .44
  rows = landing.frames(40, BRAKING)
  assert rows[-1][0] > .1 and not landing.svc._land_failsafe


def test_a_safety_lane_before_the_first_ease_does_not_latch(monkeypatch):
  def drive(landing):
    rows = landing.frames(5, SETTLED, **SAFETY_LANE)
    assert lane_binds_below_the_flat_landing(landing.debug) and not landing.svc._land_failsafe
    return rows + landing.frames(40, SETTLED) + landing.frames(12, BRAKING)

  (landing, on), (_, off) = with_and_without_the_flag(monkeypatch, drive)
  assert on == off and on[-1][0] > 0. and not landing.svc._land_failsafe


def disengage(landing):
  landing.frame(BRAKING, engaged=False)


def depart(landing):
  landing.svc._creep_floor_armed = False


@pytest.mark.parametrize('leave', [disengage, depart])
def test_the_next_landing_starts_clean(leave):
  landing = Landing()
  landing.frames(5, BRAKING)
  landing.frames(12, STALLED)
  landing.frames(5, STALLED, **SAFETY_LANE)
  leave(landing)
  landing.approach(.44)
  landing.frames(5, SETTLED, **SAFETY_LANE)
  assert lane_binds_below_the_flat_landing(landing.debug) and not landing.svc._land_failsafe
  landing.frames(40, SETTLED)
  rows = landing.frames(12, BRAKING) + landing.frames(5, STALLED) + landing.frames(5, BRAKING)
  assert rows[-1][0] > rows[16][0] > 0. and not landing.svc._land_failsafe


@pytest.mark.parametrize('hazard', list(HAZARDS))
def test_closed_loop_hazards_fall_back_as_without_the_flag(monkeypatch, hazard):
  commands = {}
  for on in (False, True):
    monkeypatch.setattr(stopping_flags, 'LANDING_BACKOFF', on)
    _, rows = run(gap=5., hazard=HAZARDS[hazard], hazard_v=.38)
    commands[on] = [row['cmd'] for row in rows]
  assert commands[True] == commands[False]


def test_never_brakes_deeper_than_the_latched_landing_on_the_same_inputs(monkeypatch):
  def commands(on, seed):
    monkeypatch.setattr(stopping_flags, 'LANDING_BACKOFF', on)
    rng = random.Random(seed)
    landing = Landing()
    rows = []
    for _ in range(24):
      a_ego, inputs = rng.uniform(-.8, .1), rng.choice([{}, {}, {}, {}, {}, dict(a_target=rng.uniform(-.7, -.3)),
                                                              dict(a_target=rng.uniform(-1.2, -.3), lead_a=-.4)])
      rows += landing.frames(rng.randint(3, 25), a_ego, **inputs)
    return [command for _, command in rows]
  softer = 0
  for seed in range(40):
    on, off = commands(True, seed), commands(False, seed)
    assert all(a >= b - 1e-9 for a, b in zip(on, off, strict=True))
    softer += any(a > b + .01 for a, b in zip(on, off, strict=True))
  assert softer >= 20


@pytest.mark.parametrize('loss_v', list(BASE_2963857BA1_COMMANDS))
def test_flag_off_reproduces_the_base_commands(monkeypatch, loss_v):
  monkeypatch.setattr(stopping_flags, 'LANDING_BACKOFF', False)
  _, rows = run(loss_v=loss_v)
  assert [row['cmd'] for row in rows[::10]] == pytest.approx(BASE_2963857BA1_COMMANDS[loss_v], abs=1e-12)


@pytest.mark.parametrize('stall_frames', [1, 10])
def test_flag_off_latches_on_the_first_stalled_frame(monkeypatch, stall_frames):
  monkeypatch.setattr(stopping_flags, 'LANDING_BACKOFF', False)
  landing = Landing()
  landing.frames(12, BRAKING)
  landing.frame(STALLED)
  assert landing.svc._land_failsafe
  rows = landing.frames(stall_frames - 1, STALLED) + landing.frames(60, BRAKING)
  assert all(change <= 0. for change in steps(rows, 0)) and rows[-1][0] == 0.


@pytest.mark.parametrize('loss_v', [.30, .12])
def test_closed_loop_release_loss_backs_off_without_latching(loss_v):
  svc, rows = run(loss_v=loss_v)
  moving = [row for row in rows if row['phase'] in APPROACH]
  first = next(i for i, row in enumerate(rows) if row['v'] <= loss_v)
  assert not any(row['land_failsafe'] for row in rows)
  assert min(steps([(row['cmd'],) for row in moving], 0)) >= -BACKOFF_STEP - 1e-9
  assert min(row['cmd'] for row in moving[first:]) == pytest.approx(stopping_flags.A_FLOOR)


def long_control_wire(control, v, a_ego, *, gap=None, a_target=-.1, lead_a=0.):
  state = DummyCarState(v_ego=v, a_ego=a_ego, brake_pressed=False, standstill=False)
  state.gasPressed, state.canValid, state.canTimeout = False, True, False
  return float(control.update(True, state, a_target, False, -1., (-3.5, 2.), DummyFrogPilotToggles(), lead_status=True, lead_v=0.,
                              lead_d_rel=5. + v if gap is None else gap, lead_track_id=1, lead_model_prob=1., lead_a=lead_a,
                              a_target_trajectory=a_target))


@pytest.mark.parametrize('on', [False, True])
def test_wire_eases_again_after_a_stall_only_with_the_flag(lc, monkeypatch, on):
  monkeypatch.setattr(stopping_flags, 'LANDING_BACKOFF', on)
  stage1.arm(lc)
  for i in range(190):
    long_control_wire(lc, 1.2 - .004 * i, -.4)
  profile = [BRAKING] * 20 + [STALLED] * 40 + [BRAKING] * 40
  wires = [long_control_wire(lc, .44 - .001 * (i + 1), a_ego) for i, a_ego in enumerate(profile)]
  eased, stalled, final = wires[19], wires[59], wires[99]
  assert lc._service_live_owning and lc._service_shadow_svc._land_failsafe is not on
  assert eased > stopping_flags.A_FLOOR + .1 and stalled < eased - .1
  assert (final > stalled + .1) is on
  guard_ease = (stopping_flags.A_FLOOR - stopping_flags.A_GUARD) / (stopping_flags.V_GUARD_EASE[1] - stopping_flags.V_GUARD_EASE[0]) * .001
  change = [b - a for a, b in zip(wires, wires[1:], strict=False)]
  assert max(change) <= EASE_STEP + guard_ease + 1e-9 and min(change) >= -BACKOFF_STEP - 1e-9


@pytest.mark.parametrize('stalled', [10, 45])
def test_wire_stays_at_the_flat_landing_after_a_safety_lane(lc, monkeypatch, stalled):
  monkeypatch.setattr(stopping_flags, 'ATTRIBUTED_SAFETY', 'live')
  svc, debug, update = lc._service_shadow_svc, {}, lc._service_shadow_svc.update

  def record(**inputs):
    result = update(**inputs)
    debug.update(result.debug)
    return result
  monkeypatch.setattr(svc, 'update', record)
  stage1.arm(lc)
  v, gap = 1.2, 10.
  rows = []
  for frames, a_ego, inputs in ((190, -.4, {}), (15, -.5, {}), (stalled, -.1, {}), (5, -.1, dict(a_target=-.7, lead_a=-.4)), (40, -.5, {})):
    for _ in range(frames):
      v += a_ego * DT
      gap -= v * DT
      rows.append(long_control_wire(lc, v, a_ego, gap=gap, **inputs))
      assert lc._service_live_owning and lc._final_floor_armed
      if inputs:
        assert lane_binds_below_the_flat_landing(debug) and debug['attr_reason'] == 'lead_braking'
  recovery = rows[-40:]
  assert min(rows) == pytest.approx(-.7) and not svc._mon_triggered
  assert svc._land_failsafe
  assert max(recovery) <= stopping_flags.A_FLOOR + 1e-9
