---
name: git-commit-cleanup
description: Clean up the active fork branch (!my-fp-new) into one commit per feature (target 10-15) with a pushed backup branch first, using interactive rebase for short stacks (<60 commits) or scripts/regroup_by_feature.py blame-based rebuild for long interleaved stacks.
---

# Git Commit Cleanup

## Non-Obvious Rules
- Preflight: require a clean tree (`git status --porcelain`), run `git fetch origin`, confirm local `HEAD` matches `refs/remotes/origin/!my-fp-new`, and record that verified `<old-tip-sha>` for `--force-with-lease`.
- Always create and push a backup branch (`backup/!my-fp-new_MM-DD_HH-MM_<reason>`) before rewriting; quote branch names containing `!` in zsh.
- Group by **feature**, never by file or time (owner rejected file-level partitioning on 2026-09-06). Split shared files (`longcontrol.py`, `card.py`, `params_keys.h`, `AGENTS.md`) so each feature commit carries only its own lines.
- Keep only the newest model commit overall; map reverts to the same feature as what they revert (net zero).
- **`git merge-base HEAD frogpilot/FrogPilot-Testing` is usually wrong** because FrogPilot rebases its branches. Fetch with forced refspec (`git fetch frogpilot '+refs/heads/*:refs/remotes/frogpilot/*' --prune`) and find `OLD` as the last upstream-authored commit (never a `Compile FrogPilot` commit — use its parent).

## Workflow
1. Short stack (<60 commits): `git rebase -i --rebase-merges "$OLD"`, regroup by feature, verify with `git range-diff <backup>...HEAD`.
2. Long interleaved stack: update `FEATURES`/`RULES`/`PATH_RULES` in `scripts/classify.py` until `python3 skills/git-commit-cleanup/scripts/classify.py "$OLD" "$ORIG"` reports `unmatched: 0`, update `BODIES` in `scripts/regroup_by_feature.py`, rebuild in a temporary worktree, and verify `TREE_IDENTICAL`.
   - Known limit: a line added by feature A and later edited by B is attributed to B, so intermediate commits may not build even though the final tree is bit-identical.
3. Push with `--force-with-lease='refs/heads/!my-fp-new:<old-tip-sha>'`. Nothing auto-deploys to the device.
4. Note: `FrogPilot`, `FrogPilot-Staging`, and `FrogPilot-Vetting` are on the openpilot 0.9.7 lineage with no shared history with Testing — moving there is a full re-port, not a refresh.
