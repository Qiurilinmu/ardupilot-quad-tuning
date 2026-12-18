# Changelog

All notable changes to `ardupilot-quad-tuning` will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Quantitative `METRIC A/B COMPARISON` table in `scripts/diagnose_bin.py --compare` alongside parameter diffs (comparing vibration, EKF4 `SV/SP`, attitude RMS, D-term noise, altitude hold, hover `p90`, and Loiter bounce).
- Multi-flight takeoff/landing segmentation (`detect_airborne_segments` + `--flight N`) and adaptive `MOT_PWM_MIN/MAX` saturation thresholds in `scripts/diagnose_bin.py`.
- Welch 50%-overlap averaged FFT for full-flight wobble spectrum estimation, plus automatic harmonic notch recommendation (`INS_HNTCH_FREQ / BW / REF`) derived from Batch Sampler (`ISBH`/`ISBD`) peaks.
- Automated detection of unused healthy RangeFinder during ground-effect Baro turbulence, hover-throttle (`ThH`) learning drift, disabled battery failsafe actions (`BATT_FS_LOW/CRT_ACT=0`), and disabled voltage thrust compensation (`MOT_BAT_VOLT_MAX=0`) across `diagnose_bin.py` and `audit_param.py`.
- Automated zero-dependency smoke & regression test suite (`tests/test_smoke.py`) using synthetic ArduPilot DataFlash `.bin` logs and `.param` fixtures.
- GitHub Actions CI workflow (`.github/workflows/ci.yml`) testing Python 3.11 and 3.12 on every push and pull request.
- This `CHANGELOG.md` for structured version tracking.

### Fixed
- Prevented false-positive `Outer-loop wobble` warnings in manual attitude modes (`STABILIZE` / `ALT_HOLD`) by scoping outer-loop `DesRoll`/`DesPitch` wobble detection strictly to position-controlled flight modes.
- Added missing inner-loop Roll high-frequency (`>= 2.2 Hz`) oscillation detection to match Pitch axis checks.

## [1.0.0] - 2026-12-17

### Added
- Initial open-source release of `ardupilot-quad-tuning` Agent Skill (`SKILL.md`).
- Zero-dependency DataFlash `.bin` 9-module diagnostic CLI (`scripts/diagnose_bin.py`) supporting single-log analysis and two-log `--compare` A/B diffs.
- Zero-dependency `.param` configuration auditor and diff CLI (`scripts/audit_param.py`) with ArduCopter 4.5/4.6 vs. 4.7+ SI unit detection and RC/servo decoding.
- Battle-tested `references/diagnosis_playbook.md` and `references/param_recipes.md` covering both indoor GPS-denied ExternalNav (LiDAR/VIO) and outdoor GPS quadcopters.
- Bilingual (English / Simplified Chinese) `README.md` and MIT `LICENSE`.
