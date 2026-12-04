# AGENTS.md

Fork branch `!my-fp-new` (quote `!` in zsh).

## Local Dev & Policy
- Use managed Python 3.11 venv (`source .venv/bin/activate`); pure-Python tests run with `pytest --noconftest <path>`.
- macOS uses ZMQ without `OPENPILOT_PREFIX` (mark unsupported tests instead of removing prefix).
- Cache reused Cap'n Proto replay messages with `event.as_builder().as_reader()`.
- Never run global auto-formatting or destructive `git clean` commands to clear build artifacts; only edit code you are working on.
- Params policy: use `Params` only for user-facing UI toggles/controls (`common/params_keys.h`); use in-code constants for experiments.

## Device Update & On-Road Safety
- SSH: `comma`, immediate fallback `commawifi`. Deploy with `ssh -tt comma 'cd /data/openpilot && ./fullupdate.sh'` (nothing auto-deploys on push; verify `git rev-parse --short HEAD` after deploy; changes to `fullupdate.sh` apply on second deploy).
- On-road deploys are safe (waits >=180s uptime, stages, reboots only after cruise off + verified stock-SCC takeover). Never raw-reboot (`DoReboot`) with ignition on. Cancel: `touch /data/fullupdate_reboot.cancel`.
- Device read-only GitHub key lives at `/data/ssh/id_ed25519` (never `~/.ssh`, wiped on reboot).
- On-road: inspect copied host logs only; never launch diagnostic `SubMaster`/`sub_sock` readers or import driving modules on-device (15 msgq reader slots).
