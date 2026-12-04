"""Locked markdown worklog append helper for stopping report scripts."""

from __future__ import annotations

import fcntl
import os
from pathlib import Path


def append_worklog_block(worklog: Path, block: str) -> None:
  worklog.parent.mkdir(parents=True, exist_ok=True)
  with worklog.open("a+b") as fh:
    fcntl.flock(fh.fileno(), fcntl.LOCK_EX)
    try:
      fh.seek(0, os.SEEK_END)
      size = fh.tell()
      if size == 0:
        prefix = ""
      else:
        fh.seek(max(0, size - 2))
        tail = fh.read(2)
        prefix = "" if tail.endswith(b"\n\n") else ("\n" if tail.endswith(b"\n") else "\n\n")
        fh.seek(0, os.SEEK_END)
      fh.write((prefix + block).encode("utf-8"))
      fh.flush()
    finally:
      fcntl.flock(fh.fileno(), fcntl.LOCK_UN)
