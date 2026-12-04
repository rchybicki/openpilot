"""Executable checks enforcing repository agent-doc rules.

Pure Python; runs without scons bindings (`pytest --noconftest common/tests/test_repo_agent_rules.py`).
"""

from __future__ import annotations

import ast
import pathlib
import re
import subprocess

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
PARAMS_KEYS_H = REPO_ROOT / "common" / "params_keys.h"

PYTHON_SCAN_ROOTS = ("selfdrive", "common", "system", "frogpilot", "tools")
CPP_SCAN_ROOTS = ("selfdrive", "common", "system", "frogpilot")
MULTIPROC_TOOL_ROOTS = (
  "tools/stopping",
  "tools/longitudinal",
  "tools/lateral",
  "tools/lane_change",
  "tools/route_sync",
  "skills",
)

PYTHON_PARAM_METHODS = frozenset({
  "get",
  "get_bool",
  "get_int",
  "get_float",
  "get_nonblocking",
  "put",
  "put_bool",
  "put_int",
  "put_float",
  "put_nonblocking",
  "put_bool_nonblocking",
  "remove",
  "check_key",
  "get_type",
  "get_default_value",
})

PARAM_VAR_RE = re.compile(r"^params(?:_memory|_cache|_default|_tracking)?$")

CPP_PARAM_CALL_RE = re.compile(
  r'\b(?:Params\s*\([^)]*\)|[A-Za-z_]*[Pp]arams(?:_memory|_cache|_default|_tracking|Memory)?)\s*(?:\.|->)\s*'
  + r'(?:get|getBool|getInt|getFloat|getNonBlocking|put|putBool|putInt|putFloat|putNonBlocking|putBoolNonBlocking|remove|checkKey|getType)\s*\(\s*"([^"]+)"'
)

PREEXISTING_UPSTREAM_CPP_PARAMS_ALLOWLIST = frozenset({
  ("selfdrive/ui/qt/home.cc", "Sidebar"),
})

LFS_POINTER_PREFIX = b"version https://git-lfs.github.com/spec/v1"
REQUIRED_ONNX_MODELS = (
  "selfdrive/modeld/models/driving_supercombo.onnx",
  "selfdrive/modeld/models/dmonitoring_model.onnx",
)


def _is_test_path(path: pathlib.Path) -> bool:
  return path.name.startswith("test_") or "tests" in path.parts


def _load_registered_params_keys() -> set[str]:
  text = PARAMS_KEYS_H.read_text(encoding="utf-8")
  return set(re.findall(r'\{\s*"([^"]+)"\s*,\s*\{', text))


def _is_params_constructor(node: ast.AST) -> bool:
  if not isinstance(node, ast.Call):
    return False
  if isinstance(node.func, ast.Name):
    return node.func.id == "Params"
  if isinstance(node.func, ast.Attribute):
    return node.func.attr == "Params"
  return False


def _collect_params_var_names(tree: ast.AST) -> set[str]:
  names: set[str] = set()
  for node in ast.walk(tree):
    if isinstance(node, ast.Assign) and _is_params_constructor(node.value):
      for target in node.targets:
        if isinstance(target, ast.Name):
          names.add(target.id)
        elif isinstance(target, ast.Attribute):
          names.add(target.attr)
    elif isinstance(node, ast.AnnAssign) and node.value is not None and _is_params_constructor(node.value):
      if isinstance(node.target, ast.Name):
        names.add(node.target.id)
      elif isinstance(node.target, ast.Attribute):
        names.add(node.target.attr)
  return names


def _is_params_receiver(node: ast.AST, assigned_names: set[str]) -> bool:
  if _is_params_constructor(node):
    return True
  if isinstance(node, ast.Name):
    return node.id in assigned_names or bool(PARAM_VAR_RE.match(node.id))
  if isinstance(node, ast.Attribute):
    return node.attr in assigned_names or bool(PARAM_VAR_RE.match(node.attr))
  return False


def _extract_key_arg(call: ast.Call) -> tuple[str | None, bool]:
  arg: ast.AST | None = None
  if call.args:
    arg = call.args[0]
  else:
    for kw in call.keywords:
      if kw.arg == "key":
        arg = kw.value
        break
  if arg is None:
    return None, False
  if isinstance(arg, ast.Constant):
    if isinstance(arg.value, str):
      return arg.value, True
    if isinstance(arg.value, bytes):
      return arg.value.decode("utf-8", errors="replace"), True
  return None, False


def _iter_python_files(roots: tuple[str, ...], *, include_tests: bool = False) -> list[pathlib.Path]:
  out: list[pathlib.Path] = []
  for rel_root in roots:
    base = REPO_ROOT / rel_root
    if not base.exists():
      continue
    for path in sorted(base.rglob("*.py")):
      if not include_tests and _is_test_path(path):
        continue
      out.append(path)
  return out


def _is_fork_literal(node: ast.AST) -> bool:
  return isinstance(node, ast.Constant) and node.value == "fork"


def _is_platform_guarded_darwin_spawn(node: ast.AST) -> bool:
  if not isinstance(node, ast.IfExp):
    return False
  test_src = ast.unparse(node.test)
  if "darwin" not in test_src:
    return False
  if "==" in test_src:
    return isinstance(node.body, ast.Constant) and node.body.value == "spawn"
  if "!=" in test_src:
    return isinstance(node.orelse, ast.Constant) and node.orelse.value == "spawn"
  return False


def _call_contains_unconditional_fork(node: ast.AST) -> bool:
  if isinstance(node, ast.Call):
    func_name = ast.unparse(node.func)
    if func_name.endswith(("get_context", "set_start_method")):
      arg = node.args[0] if node.args else next((kw.value for kw in node.keywords if kw.arg == "method"), None)
      if arg is None:
        return False
      if _is_fork_literal(arg):
        return True
      if isinstance(arg, ast.IfExp) and (_is_fork_literal(arg.body) or _is_fork_literal(arg.orelse)):
        return not _is_platform_guarded_darwin_spawn(arg)
  return False


def _eval_int_expr(node: ast.AST) -> int | None:
  if isinstance(node, ast.Constant) and isinstance(node.value, int) and not isinstance(node.value, bool):
    return node.value
  if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Pow, ast.Sub, ast.Add, ast.Mult, ast.LShift)):
    left = _eval_int_expr(node.left)
    right = _eval_int_expr(node.right)
    if left is None or right is None:
      return None
    if isinstance(node.op, ast.Pow) and right <= 64:
      return int(left ** right)
    if isinstance(node.op, ast.Sub):
      return left - right
    if isinstance(node.op, ast.Add):
      return left + right
    if isinstance(node.op, ast.Mult):
      return left * right
    if isinstance(node.op, ast.LShift) and right <= 64:
      return left << right
  return None


def _is_unlimited_traversal_limit(node: ast.AST) -> bool:
  if isinstance(node, ast.Constant) and node.value in (None, 0):
    return True
  src = ast.unparse(node)
  if src in ("NO_TRAVERSAL_LIMIT", "sys.maxsize", "maxsize"):
    return True
  val = _eval_int_expr(node)
  return val is not None and (val <= 0 or val >= (1 << 30))


def test_python_params_keys_are_registered() -> None:
  registered = _load_registered_params_keys()
  assert len(registered) > 400, f"expected populated params_keys.h, got {len(registered)} keys"

  violations: list[str] = []
  literal_count = 0
  for path in _iter_python_files(PYTHON_SCAN_ROOTS, include_tests=False):
    tree = ast.parse(path.read_text(encoding="utf-8", errors="ignore"), filename=str(path))
    assigned = _collect_params_var_names(tree)
    for node in ast.walk(tree):
      if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)):
        continue
      if node.func.attr not in PYTHON_PARAM_METHODS:
        continue
      if not _is_params_receiver(node.func.value, assigned):
        continue
      key, is_literal = _extract_key_arg(node)
      if not is_literal or key is None:
        continue
      literal_count += 1
      if key not in registered:
        rel = path.relative_to(REPO_ROOT)
        violations.append(f"{rel}:{node.lineno}: unregistered Params key {key!r}")

  assert literal_count > 400, f"expected >400 literal Python Params calls scanned, got {literal_count}"
  assert not violations, "Unregistered Python Params keys (add to common/params_keys.h):\n" + "\n".join(violations)


def test_cpp_params_keys_are_registered() -> None:
  registered = _load_registered_params_keys()
  violations: list[str] = []
  literal_count = 0
  for rel_root in CPP_SCAN_ROOTS:
    base = REPO_ROOT / rel_root
    if not base.exists():
      continue
    for ext in ("*.cc", "*.cpp", "*.h"):
      for path in sorted(base.rglob(ext)):
        if _is_test_path(path):
          continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        rel = str(path.relative_to(REPO_ROOT))
        for match in CPP_PARAM_CALL_RE.finditer(text):
          key = match.group(1)
          literal_count += 1
          if (rel, key) in PREEXISTING_UPSTREAM_CPP_PARAMS_ALLOWLIST:
            continue
          if key not in registered:
            lineno = text[:match.start()].count("\n") + 1
            violations.append(f"{rel}:{lineno}: unregistered C++ Params key {key!r}")

  assert literal_count > 300, f"expected >300 literal C++ Params calls scanned, got {literal_count}"
  assert not violations, "Unregistered C++ Params keys (add to common/params_keys.h):\n" + "\n".join(violations)


def test_custom_analysis_tools_use_explicit_non_fork_multiprocessing() -> None:
  violations: list[str] = []
  for path in _iter_python_files(MULTIPROC_TOOL_ROOTS, include_tests=False):
    text = path.read_text(encoding="utf-8", errors="ignore")
    rel = path.relative_to(REPO_ROOT)
    if "OBJC_DISABLE_INITIALIZE_FORK_SAFETY" in text:
      violations.append(f"{rel}: forbids OBJC_DISABLE_INITIALIZE_FORK_SAFETY")
    tree = ast.parse(text, filename=str(path))
    for node in ast.walk(tree):
      if not isinstance(node, ast.Call):
        continue
      func_name = ast.unparse(node.func)
      if _call_contains_unconditional_fork(node):
        violations.append(f"{rel}:{node.lineno}: unconditional fork context in {func_name}(...)")
      elif func_name.endswith("ProcessPoolExecutor"):
        mp_kw = next((kw.value for kw in node.keywords if kw.arg == "mp_context"), None)
        if mp_kw is None:
          violations.append(f"{rel}:{node.lineno}: ProcessPoolExecutor must pass explicit mp_context=multiprocessing.get_context('spawn')")
        elif _call_contains_unconditional_fork(mp_kw):
          violations.append(f"{rel}:{node.lineno}: ProcessPoolExecutor mp_context must not use unconditional fork")
      elif func_name in ("Pool", "multiprocessing.Pool", "mp.Pool"):
        violations.append(f"{rel}:{node.lineno}: use multiprocessing.get_context('spawn').Pool(...) instead of bare {func_name}(...)")

  assert not violations, "macOS multiprocessing safety violations:\n" + "\n".join(violations)


def test_capnp_input_traversal_limits_not_disabled() -> None:
  violations: list[str] = []
  for path in _iter_python_files(PYTHON_SCAN_ROOTS, include_tests=True):
    tree = ast.parse(path.read_text(encoding="utf-8", errors="ignore"), filename=str(path))
    rel = path.relative_to(REPO_ROOT)
    for node in ast.walk(tree):
      if isinstance(node, ast.Call):
        for kw in node.keywords:
          if kw.arg == "traversal_limit_in_words" and _is_unlimited_traversal_limit(kw.value):
            violations.append(f"{rel}:{node.lineno}: unlimited traversal_limit_in_words={ast.unparse(kw.value)}")

  assert not violations, "Cap'n Proto traversal limit violations:\n" + "\n".join(violations)


def test_tracked_onnx_models_are_real_binaries() -> None:
  for rel in REQUIRED_ONNX_MODELS:
    path = REPO_ROOT / rel
    assert path.is_file(), f"missing required ONNX model: {rel}"
    assert path.stat().st_size > 1024, f"ONNX model unexpectedly small ({path.stat().st_size} B): {rel}"

  onnx_paths: list[pathlib.Path] = []
  for top in ("selfdrive", "frogpilot"):
    base = REPO_ROOT / top
    if base.exists():
      onnx_paths.extend(sorted(base.rglob("*.onnx")))

  assert onnx_paths, "expected at least one .onnx model under selfdrive/ or frogpilot/"
  for path in onnx_paths:
    rel = path.relative_to(REPO_ROOT).as_posix()
    head = path.read_bytes()[:64]
    assert not head.startswith(LFS_POINTER_PREFIX), f"{rel} is an unmaterialized Git LFS pointer in working tree"

    proc = subprocess.run(
      ["git", "-C", str(REPO_ROOT), "show", f"HEAD:{rel}"],
      capture_output=True,
      check=False,
    )
    if proc.returncode == 0:
      assert not proc.stdout[:64].startswith(LFS_POINTER_PREFIX), f"{rel} is committed as a Git LFS pointer in HEAD"


def test_claude_md_symlinks_to_agents_md() -> None:
  claude_md = REPO_ROOT / "CLAUDE.md"
  agents_md = REPO_ROOT / "AGENTS.md"
  assert agents_md.is_file(), "AGENTS.md must exist"
  assert claude_md.is_symlink(), "CLAUDE.md must be a symlink to AGENTS.md"
  assert claude_md.readlink() == pathlib.Path("AGENTS.md"), f"CLAUDE.md points to {claude_md.readlink()}, expected AGENTS.md"


DEAD_BOILERPLATE_FILES = (
  ".claude/commands/rmb.md",
  ".claude/commands/umb.md",
  "memory-bank/activeContext.md",
  "memory-bank/decisionLog.md",
  "memory-bank/productContext.md",
  "memory-bank/progress.md",
  "memory-bank/systemPatterns.md",
)

REPO_PATH_TOKEN_RE = re.compile(
  r"`((?:selfdrive|common|system|frogpilot|tools|docs|skills|scripts|cereal|panda|memory-bank)/[A-Za-z0-9_./-]+)`"
)


def test_no_dead_2024_memory_bank_boilerplate() -> None:
  present = [rel for rel in DEAD_BOILERPLATE_FILES if (REPO_ROOT / rel).exists()]
  assert not present, f"Dead 2024 memory-bank boilerplate reintroduced: {present}"


def test_agent_docs_have_no_dead_repo_paths() -> None:
  doc_paths = [REPO_ROOT / "AGENTS.md", *sorted((REPO_ROOT / "skills").glob("*/SKILL.md"))]
  missing: list[str] = []
  for doc in doc_paths:
    if not doc.is_file():
      continue
    text = doc.read_text(encoding="utf-8")
    rel_doc = doc.relative_to(REPO_ROOT)
    for match in REPO_PATH_TOKEN_RE.finditer(text):
      candidate = match.group(1).rstrip("/")
      if "*" in candidate or "<" in candidate:
        continue
      if not (REPO_ROOT / candidate).exists() and not (doc.parent / candidate).exists():
        missing.append(f"{rel_doc}: referenced path {candidate!r} does not exist")

  assert not missing, "Stale repo paths in agent docs:\n" + "\n".join(missing)


def test_agents_md_has_no_stale_params_cc_or_precommit_refs() -> None:
  text = (REPO_ROOT / "AGENTS.md").read_text(encoding="utf-8")
  assert "common/params.cc" not in text, "AGENTS.md must reference common/params_keys.h, not common/params.cc"
  assert "pre-commit run" not in text, "AGENTS.md must not reference removed pre-commit runner"
