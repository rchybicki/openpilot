import json
import subprocess
import sys
from pathlib import Path

import pytest
import zstandard

from openpilot.tools.stopping.review.triage_one import LOG


def _stop_log():
  raw = b""
  for i in range(3000):
    t = i * 0.01
    for which in ("selfdriveState", "controlsState", "carOutput", "carState"):
      event = LOG.Event.new_message()
      event.logMonoTime = int(t * 1e9)
      event.init(which)
      if which == "selfdriveState":
        event.selfdriveState.enabled = True
      elif which == "carState":
        event.carState.vEgo = max(5.0 - t, 0.0)
        event.carState.aEgo = -1.0 if t < 5.0 else 0.0
      raw += event.to_bytes()
  return zstandard.ZstdCompressor(level=1).compress(raw)


@pytest.mark.parametrize("kept", [1.0, 0.97])
def test_a_log_cut_by_a_reboot_keeps_its_stop(tmp_path, kept):
  log = tmp_path / "rlog.zst"
  data = _stop_log()
  log.write_bytes(data[:int(len(data) * kept)])
  script = Path(__file__).resolve().parent / "deep_stop.py"
  out = subprocess.run([sys.executable, str(script), str(log)], capture_output=True, text=True, check=True).stdout
  assert [event["t_settle"] for event in json.loads(out)["events"]] == [5.0]
