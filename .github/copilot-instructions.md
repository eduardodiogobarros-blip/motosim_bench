# CLAUDE.md — AI Coding & Review Guardrails for MotoSim Bench

## Project Overview
Modular closed-loop motorcycle dynamics and control simulation workbench (Python / NumPy).

## Mandatory Safety & Engineering Rules
1. **Physics & Stability Integrity:** Never modify LQR controller gains, tire degradation equations, or slip-ratio bounds without verifying closed-loop stability.
2. **Code Quality & Security Gate:** All changes must pass `.github/workflows/ci-devsecops.yml` (`ruff` critical error checks and `bandit` SAST security scans) before merging.
3. **No Hardcoded Secrets or Unsafe Execution:** Do not introduce `eval()`, `exec()`, `pickle`, or unsafe `subprocess` calls with `shell=True`.
4. **Pull Request Review Checklist:** When reviewing PRs, explicitly verify unit consistency (SI units: m/s, rad/s, N, Nm) and edge-case handling (zero-speed division, extreme lean angles).
