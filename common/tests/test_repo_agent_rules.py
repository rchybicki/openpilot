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
  "get_key_flag",
  "get_stock_value",
  "get_tuning_level",
  "cpp2python",
  "get_param_path",
})

PARAM_VAR_RE = re.compile(r"^params(?:_memory|_cache|_default|_tracking)?$")

CPP_TOKEN_RE = re.compile(r'"(?:\\.|[^"\\])*"|\'(?:\\.|[^\'\\])*\'|//[^\n]*|/\*[\s\S]*?\*/')
CPP_PARAM_DECL_RE = re.compile(
  r"\b(?:std::unique_ptr<\s*Params\s*>|std::shared_ptr<\s*Params\s*>|Params)\s*[&*]?\s*([A-Za-z_][A-Za-z0-9_]*)\b"
)
CPP_METHOD_NAMES = (
  "get|getBool|getInt|getFloat|getNonBlocking|put|putBool|putInt|putFloat"
  + "|putNonBlocking|putBoolNonBlocking|remove|checkKey|getType|getKeyFlag|getDefaultValue"
)
CPP_PARAM_CALL_RE = re.compile(
  r'\b(Params\s*\([^)]*\)|[A-Za-z_][A-Za-z0-9_]*)\s*(?:\.|->)\s*'
  + rf'(?:{CPP_METHOD_NAMES})\s*\(\s*"([^"]+)"'
)
CPP_PARAM_NAME_RE = re.compile(r"^[A-Za-z_]*[Pp]arams(?:_memory|_cache|_default|_tracking|Memory)?$")

PREEXISTING_UPSTREAM_CPP_PARAMS_ALLOWLIST = frozenset({
  ("selfdrive/ui/qt/home.cc", "Sidebar"),
})

MAX_TRAVERSAL_LIMIT_WORDS = 1 << 30
LFS_POINTER_PREFIX = b"version https://git-lfs.github.com/spec/v1"
REQUIRED_ONNX_MODELS = (
  "selfdrive/modeld/models/driving_supercombo.onnx",
  "selfdrive/modeld/models/dmonitoring_model.onnx",
)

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


def _module_imports_params(tree: ast.AST) -> bool:
  for node in ast.walk(tree):
    if isinstance(node, ast.ImportFrom) and node.module:
      if "params" in node.module.split(".") or any(a.name == "Params" for a in node.names):
        return True
    elif isinstance(node, ast.Import):
      if any("params" in a.name.split(".") for a in node.names):
        return True
  return False


def _annotation_mentions_params(ann: ast.AST | None) -> bool:
  if ann is None:
    return False
  return "Params" in ast.unparse(ann)


def _collect_params_var_names(tree: ast.AST) -> set[str]:
  names: set[str] = set()
  for node in ast.walk(tree):
    if isinstance(node, ast.Assign) and _is_params_constructor(node.value):
      for target in node.targets:
        if isinstance(target, ast.Name):
          names.add(target.id)
        elif isinstance(target, ast.Attribute):
          names.add(target.attr)
    elif isinstance(node, ast.AnnAssign):
      if (node.value is not None and _is_params_constructor(node.value)) or _annotation_mentions_params(node.annotation):
        if isinstance(node.target, ast.Name):
          names.add(node.target.id)
        elif isinstance(node.target, ast.Attribute):
          names.add(node.target.attr)
    elif isinstance(node, ast.arg) and _annotation_mentions_params(node.annotation):
      names.add(node.arg)
  return names


def _is_params_receiver(node: ast.AST, assigned_names: set[str], module_has_params: bool) -> bool:
  if _is_params_constructor(node):
    return True
  if isinstance(node, ast.Name):
    return node.id in assigned_names or (module_has_params and bool(PARAM_VAR_RE.match(node.id)))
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


def _scan_python_params_source(source: str, filename: str, registered: set[str]) -> tuple[int, list[str]]:
  tree = ast.parse(source, filename=filename)
  assigned = _collect_params_var_names(tree)
  module_has_params = _module_imports_params(tree)
  literal_count = 0
  violations: list[str] = []
  for node in ast.walk(tree):
    if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)):
      continue
    if node.func.attr not in PYTHON_PARAM_METHODS:
      continue
    if not _is_params_receiver(node.func.value, assigned, module_has_params):
      continue
    key, is_literal = _extract_key_arg(node)
    if not is_literal or key is None:
      continue
    if node.func.attr == "get_param_path" and key == "":
      continue
    literal_count += 1
    if key not in registered:
      violations.append(f"{filename}:{node.lineno}: unregistered Params key {key!r}")
  return literal_count, violations


def _strip_cpp_comments(text: str) -> str:
  def _repl(match: re.Match[str]) -> str:
    tok = match.group(0)
    if tok.startswith(('"', "'")):
      return tok
    return "\n" * tok.count("\n")

  return CPP_TOKEN_RE.sub(_repl, text)


def _scan_cpp_params_source(text: str, rel: str, registered: set[str]) -> tuple[int, list[str]]:
  cleaned = _strip_cpp_comments(text)
  declared_vars = set(CPP_PARAM_DECL_RE.findall(cleaned))
  literal_count = 0
  violations: list[str] = []
  for match in CPP_PARAM_CALL_RE.finditer(cleaned):
    receiver = match.group(1)
    key = match.group(2)
    is_ctor = receiver.startswith("Params")
    if not (is_ctor or receiver in declared_vars or CPP_PARAM_NAME_RE.match(receiver)):
      continue
    literal_count += 1
    if (rel, key) in PREEXISTING_UPSTREAM_CPP_PARAMS_ALLOWLIST:
      continue
    if key not in registered:
      lineno = cleaned[:match.start()].count("\n") + 1
      violations.append(f"{rel}:{lineno}: unregistered C++ Params key {key!r}")
  return literal_count, violations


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


def _is_str_literal(node: ast.AST, value: str) -> bool:
  return isinstance(node, ast.Constant) and node.value == value


def _is_sys_platform(node: ast.AST) -> bool:
  return (
    isinstance(node, ast.Attribute)
    and isinstance(node.value, ast.Name)
    and node.value.id == "sys"
    and node.attr == "platform"
  )


def _is_platform_guarded_darwin_spawn(node: ast.AST) -> bool:
  if not isinstance(node, ast.IfExp) or not isinstance(node.test, ast.Compare):
    return False
  cmp = node.test
  if len(cmp.ops) != 1 or len(cmp.comparators) != 1:
    return False
  op = cmp.ops[0]
  left, right = cmp.left, cmp.comparators[0]
  matches_darwin = (
    (_is_sys_platform(left) and _is_str_literal(right, "darwin"))
    or (_is_sys_platform(right) and _is_str_literal(left, "darwin"))
  )
  if not matches_darwin:
    return False
  if isinstance(op, ast.Eq):
    return _is_str_literal(node.body, "spawn")
  if isinstance(op, ast.NotEq):
    return _is_str_literal(node.orelse, "spawn")
  return False


def _is_valid_context_method_arg(arg: ast.AST | None) -> bool:
  if arg is None:
    return False
  if _is_str_literal(arg, "spawn") or _is_str_literal(arg, "forkserver"):
    return True
  if isinstance(arg, ast.IfExp):
    return _is_platform_guarded_darwin_spawn(arg)
  return False


def _is_valid_get_context_call(node: ast.AST) -> bool:
  if not isinstance(node, ast.Call):
    return False
  func_name = ast.unparse(node.func)
  if not func_name.endswith("get_context"):
    return False
  arg = node.args[0] if node.args else next((kw.value for kw in node.keywords if kw.arg == "method"), None)
  return _is_valid_context_method_arg(arg)


def _iter_scope_nodes(scope: ast.AST) -> list[ast.AST]:
  nodes: list[ast.AST] = []
  stack = list(ast.iter_child_nodes(scope))
  while stack:
    cur = stack.pop()
    nodes.append(cur)
    if not isinstance(cur, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
      stack.extend(ast.iter_child_nodes(cur))
  return nodes


def _collect_scope_valid_ctx_vars(scope: ast.AST) -> set[str]:
  valid_vars: set[str] = set()
  invalid_vars: set[str] = set()
  for node in _iter_scope_nodes(scope):
    if isinstance(node, ast.Assign):
      is_valid = _is_valid_get_context_call(node.value)
      for target in node.targets:
        if isinstance(target, ast.Name):
          (valid_vars if is_valid else invalid_vars).add(target.id)
    elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
      is_valid = node.value is not None and _is_valid_get_context_call(node.value)
      (valid_vars if is_valid else invalid_vars).add(node.target.id)
  return valid_vars - invalid_vars


def _scan_multiprocessing_source(source: str, filename: str) -> list[str]:
  violations: list[str] = []
  if "OBJC_DISABLE_INITIALIZE_FORK_SAFETY" in source:
    violations.append(f"{filename}: forbids OBJC_DISABLE_INITIALIZE_FORK_SAFETY")
  tree = ast.parse(source, filename=filename)

  scopes: list[ast.AST] = [tree]
  for node in ast.walk(tree):
    if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
      scopes.append(node)

  module_valid = _collect_scope_valid_ctx_vars(tree)
  for scope in scopes:
    local_valid = module_valid if scope is tree else (_collect_scope_valid_ctx_vars(scope) | module_valid)
    # Remove any name assigned to a non-context value in the local scope.
    if scope is not tree:
      for node in _iter_scope_nodes(scope):
        if isinstance(node, ast.Assign) and not _is_valid_get_context_call(node.value):
          for target in node.targets:
            if isinstance(target, ast.Name):
              local_valid.discard(target.id)
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
          if not (node.value is not None and _is_valid_get_context_call(node.value)):
            local_valid.discard(node.target.id)

    for node in _iter_scope_nodes(scope):
      if not isinstance(node, ast.Call):
        continue
      func_name = ast.unparse(node.func)
      if func_name.endswith(("get_context", "set_start_method")):
        arg = node.args[0] if node.args else next((kw.value for kw in node.keywords if kw.arg == "method"), None)
        if not _is_valid_context_method_arg(arg):
          violations.append(f"{filename}:{node.lineno}: {func_name}(...) must specify explicit 'spawn' (or sys.platform=='darwin' guard)")
      elif func_name.endswith("ProcessPoolExecutor"):
        mp_kw = next((kw.value for kw in node.keywords if kw.arg == "mp_context"), None)
        if mp_kw is None:
          violations.append(f"{filename}:{node.lineno}: ProcessPoolExecutor must pass explicit mp_context=multiprocessing.get_context('spawn')")
        elif not (_is_valid_get_context_call(mp_kw) or (isinstance(mp_kw, ast.Name) and mp_kw.id in local_valid)):
          violations.append(f"{filename}:{node.lineno}: ProcessPoolExecutor mp_context must be an explicit non-fork get_context(...)")
      elif func_name in ("Pool", "multiprocessing.Pool", "mp.Pool", "Process", "multiprocessing.Process", "mp.Process"):
        kind = func_name.split(".")[-1]
        violations.append(f"{filename}:{node.lineno}: use multiprocessing.get_context('spawn').{kind}(...) instead of bare {func_name}(...)")
  return violations


def _eval_int_expr(node: ast.AST) -> int | None:
  if isinstance(node, ast.Constant) and isinstance(node.value, int) and not isinstance(node.value, bool):
    return node.value
  if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
    val = _eval_int_expr(node.operand)
    return -val if val is not None else None
  if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Pow, ast.Sub, ast.Add, ast.Mult, ast.LShift)):
    left = _eval_int_expr(node.left)
    right = _eval_int_expr(node.right)
    if left is None or right is None:
      return None
    if isinstance(node.op, ast.Pow) and 0 <= right <= 64:
      return int(left ** right)
    if isinstance(node.op, ast.Sub):
      return left - right
    if isinstance(node.op, ast.Add):
      return left + right
    if isinstance(node.op, ast.Mult):
      return left * right
    if isinstance(node.op, ast.LShift) and 0 <= right <= 64:
      return left << right
  return None


def _is_unlimited_traversal_limit(node: ast.AST) -> bool:
  # pycapnp uses None for its default traversal limit and rejects 0 as exceeding the limit;
  # flag negative limits, named unlimited constants, and explicit values >= MAX_TRAVERSAL_LIMIT_WORDS.
  if isinstance(node, ast.Constant) and node.value is None:
    return False
  src = ast.unparse(node)
  if src in ("NO_TRAVERSAL_LIMIT", "sys.maxsize", "maxsize"):
    return True
  val = _eval_int_expr(node)
  return val is not None and (val < 0 or val >= MAX_TRAVERSAL_LIMIT_WORDS)


def test_python_params_keys_are_registered() -> None:
  registered = _load_registered_params_keys()
  assert len(registered) > 400, f"expected populated params_keys.h, got {len(registered)} keys"

  violations: list[str] = []
  literal_count = 0
  for path in _iter_python_files(PYTHON_SCAN_ROOTS, include_tests=False):
    rel = str(path.relative_to(REPO_ROOT))
    cnt, errs = _scan_python_params_source(path.read_text(encoding="utf-8", errors="ignore"), rel, registered)
    literal_count += cnt
    violations.extend(errs)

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
        rel = str(path.relative_to(REPO_ROOT))
        cnt, errs = _scan_cpp_params_source(path.read_text(encoding="utf-8", errors="ignore"), rel, registered)
        literal_count += cnt
        violations.extend(errs)

  assert literal_count > 300, f"expected >300 literal C++ Params calls scanned, got {literal_count}"
  assert not violations, "Unregistered C++ Params keys (add to common/params_keys.h):\n" + "\n".join(violations)


def test_custom_analysis_tools_use_explicit_non_fork_multiprocessing() -> None:
  violations: list[str] = []
  for path in _iter_python_files(MULTIPROC_TOOL_ROOTS, include_tests=False):
    rel = str(path.relative_to(REPO_ROOT))
    violations.extend(_scan_multiprocessing_source(path.read_text(encoding="utf-8", errors="ignore"), rel))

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
            violations.append(f"{rel}:{node.lineno}: excessive traversal_limit_in_words={ast.unparse(kw.value)}")

  assert not violations, "Cap'n Proto traversal limit violations:\n" + "\n".join(violations)


def test_tracked_onnx_models_are_real_binaries() -> None:
  for rel in REQUIRED_ONNX_MODELS:
    path = REPO_ROOT / rel
    assert path.is_file(), f"missing required ONNX model: {rel}"
    assert path.stat().st_size > 1024, f"ONNX model unexpectedly small ({path.stat().st_size} B): {rel}"

  ls_proc = subprocess.run(
    ["git", "-C", str(REPO_ROOT), "ls-files", "-z", "--", "selfdrive", "frogpilot"],
    capture_output=True,
    text=True,
    check=False,
  )
  assert ls_proc.returncode == 0, f"git ls-files failed: {ls_proc.stderr.strip()}"
  tracked_onnx = sorted(p for p in ls_proc.stdout.split("\0") if p and p.endswith(".onnx"))
  assert tracked_onnx, "expected at least one tracked .onnx model under selfdrive/ or frogpilot/"

  for rel in tracked_onnx:
    path = REPO_ROOT / rel
    assert path.is_file(), f"tracked ONNX model missing from working tree: {rel}"
    assert not path.read_bytes()[:64].startswith(LFS_POINTER_PREFIX), f"{rel} is an unmaterialized Git LFS pointer in working tree"

    show_proc = subprocess.run(
      ["git", "-C", str(REPO_ROOT), "show", f"HEAD:{rel}"],
      capture_output=True,
      check=False,
    )
    assert show_proc.returncode == 0, f"git show HEAD:{rel} failed ({show_proc.returncode}): {show_proc.stderr.decode(errors='replace').strip()}"
    assert not show_proc.stdout[:64].startswith(LFS_POINTER_PREFIX), f"{rel} is committed as a Git LFS pointer in HEAD"


def test_claude_md_symlinks_to_agents_md() -> None:
  claude_md = REPO_ROOT / "CLAUDE.md"
  agents_md = REPO_ROOT / "AGENTS.md"
  assert agents_md.is_file(), "AGENTS.md must exist"
  assert claude_md.is_symlink(), "CLAUDE.md must be a symlink to AGENTS.md"
  assert claude_md.readlink() == pathlib.Path("AGENTS.md"), f"CLAUDE.md points to {claude_md.readlink()}, expected AGENTS.md"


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


def test_rule_scanner_edge_cases() -> None:
  registered = {"IsOnroad"}
  # Python Params: catches get_tuning_level and attribute .params without local import; ignores plain dict named params.
  _, errs = _scan_python_params_source("from openpilot.common.params import Params\nParams().get_tuning_level('BadKey')\n", "a.py", registered)
  assert len(errs) == 1
  _, errs = _scan_python_params_source("def g(self):\n  return self.frogpilot_planner.params.get('BadAttrKey')\n", "a2.py", registered)
  assert len(errs) == 1
  _, errs = _scan_python_params_source("def f(params: dict):\n  return params.get('not_a_param')\n", "b.py", registered)
  assert errs == []

  # C++ Params: catches local `Params p; p.putBool(...)`, ignores comments, preserves // inside strings and '"' char literals.
  cpp_sample = 'void f() { Params p; const char q = \'"\'; const char* u = "https://x"; p.putBool("BadKey", true); // p.putBool("Ignored", true);\n }\n'
  _, errs = _scan_cpp_params_source(cpp_sample, "c.cc", registered)
  assert len(errs) == 1 and "BadKey" in errs[0]

  # Multiprocessing: rejects mp_context=None, reassigned ctx=None, bare get_context(), arbitrary darwin guard, bare Process;
  # isolates ctx assignments per function scope.
  assert _scan_multiprocessing_source("ProcessPoolExecutor(mp_context=None)\n", "m1.py")
  assert _scan_multiprocessing_source("ctx = multiprocessing.get_context('spawn')\nctx = None\nProcessPoolExecutor(mp_context=ctx)\n", "m1b.py")
  scoped_ok = "def other():\n  ctx = None\ndef run():\n  ctx = multiprocessing.get_context('spawn')\n  ProcessPoolExecutor(mp_context=ctx)\n"
  assert not _scan_multiprocessing_source(scoped_ok, "m1c.py")
  assert _scan_multiprocessing_source("multiprocessing.get_context()\n", "m2.py")
  assert _scan_multiprocessing_source("multiprocessing.get_context('spawn' if mode == 'darwin' else 'fork')\n", "m3.py")
  assert _scan_multiprocessing_source("multiprocessing.Process(target=fn)\n", "m4.py")
  valid_guard = "ctx = multiprocessing.get_context('spawn' if sys.platform == 'darwin' else 'fork')\nProcessPoolExecutor(mp_context=ctx)\n"
  assert not _scan_multiprocessing_source(valid_guard, "m5.py")

  # Cap'n Proto traversal limit: allows None and 8*1024*1024, flags 2**64-1 and -1.
  assert not _is_unlimited_traversal_limit(ast.parse("None", mode="eval").body)
  assert not _is_unlimited_traversal_limit(ast.parse("8 * 1024 * 1024", mode="eval").body)
  assert _is_unlimited_traversal_limit(ast.parse("2**64 - 1", mode="eval").body)
  assert _is_unlimited_traversal_limit(ast.parse("-1", mode="eval").body)
