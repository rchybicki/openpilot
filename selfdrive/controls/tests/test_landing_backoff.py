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
    self.svc._last_cmd, self.svc._floor_v_peak = -.5, .6
    self.v, self.gap, self.age = v, gap, 10.

  def frame(self, a_ego, *, v=None, gap=None, age=None, a_coast=0., latch=True, dropout=False, dts=10., a_target=None, fcw=False):
    self.v = self.v - .0005 if v is None else v
    self.age += DT
    signals = replace(make_signals(d_gap=self.gap if gap is None else gap, a_coast=a_coast, latch=latch, dropout=dropout,
                                   gap_source='decay' if dropout else None), track_age_s=self.age if age is None else age)
    result = self.svc.update(engaged=True, v_ego=self.v, a_ego=a_ego, a_target=a_target, should_stop=True, dts_planner=dts, planner_min_limit=-3.5,
                             signals=signals, lead_status=not dropout, lead_v=0., wire_accel=self.svc._last_cmd, dt=DT,
                             a_target_trajectory=a_target, prev_wire=self.svc._last_cmd, fcw=fcw)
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
  'deeper_safety_lane': lambda landing: dict(a_target=-1.),
}
LANDING_STATES = {'easing': (1, BRAKING), 'stalled': (3, STALLED), 'settled': (3, SETTLED), 'backed_off': (60, STALLED)}
NEEDS_AN_ACTIVE_EASE = ('deeper_safety_lane', 'backed_off')


@pytest.mark.parametrize('hazard, before', [(h, b) for h in LATCHES for b in LANDING_STATES if (h, b) != NEEDS_AN_ACTIVE_EASE])
def test_every_hazard_still_latches_for_good(hazard, before):
  landing = Landing(gap=THIN_GAP + .1 if hazard == 'thin_gap' else 5.)
  landing.frames(12, BRAKING)
  frames, a_ego = LANDING_STATES[before]
  landing.frames(frames, a_ego)
  assert not landing.svc._land_failsafe
  landing.frame(**{'a_ego': a_ego, **LATCHES[hazard](landing)})
  assert landing.svc._land_failsafe
  landing.svc._mon_triggered = landing.svc._fast_deepen = False
  ups = [landing.svc._land_up] + [up for up, _ in landing.frames(60, BRAKING)]
  assert landing.svc._land_failsafe
  assert all(b == pytest.approx(max(a - BACKOFF_STEP, 0.)) for a, b in zip(ups, ups[1:], strict=False))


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
      a_ego, inputs = rng.uniform(-.8, .1), rng.choice([{}, {}, {}, {}, {}, dict(a_target=rng.uniform(-.7, -.3))])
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


def long_control_wire(control, v, a_ego):
  state = DummyCarState(v_ego=v, a_ego=a_ego, brake_pressed=False, standstill=False)
  state.gasPressed, state.canValid, state.canTimeout = False, True, False
  return float(control.update(True, state, -.1, False, -1., (-3.5, 2.), DummyFrogPilotToggles(), lead_status=True, lead_v=0.,
                              lead_d_rel=5. + v, lead_track_id=1, lead_model_prob=1.))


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
