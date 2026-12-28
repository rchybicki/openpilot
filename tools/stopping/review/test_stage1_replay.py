"""Gate-2 replay regression against git HEAD, using the locally saved natural stops."""
import json

import pytest

from openpilot.tools.stopping.review.plant_data import OUTPUT, natural_entries
from openpilot.tools.stopping.review.stage1_replay import replay_stop


SHARDS = 4


@pytest.fixture(scope='module')
def natural_stops():
  paths = sorted(OUTPUT.glob('inputs*.json'))
  if not paths:
    pytest.skip('local natural-stop corpus is not installed')
  inputs = {}
  for path in paths:
    for key, value in json.loads(path.read_text()).items():
      assert key not in inputs or inputs[key] == value
      inputs[key] = value
  entries = {entry['id']: entry for entry in natural_entries()}
  return [(entries[key], value) for key, value in inputs.items()]


@pytest.mark.parametrize('shard', range(SHARDS))
def test_saved_natural_inputs_are_bit_identical_with_flags_off(natural_stops, shard):
  for entry, value in natural_stops[shard::SHARDS]:
    result = replay_stop(entry, value, arms=('HEAD', 'off', 'flat'))
    assert result['off_bit_identical'] and result['frames'] > 0
    head_landing = result['arms']['HEAD']['wheel_stop']['u']
    # FLAT_LANDING alone never lands deeper than HEAD.
    assert result['arms']['flat']['wheel_stop']['u'] >= head_landing - 1e-9, entry['id']
