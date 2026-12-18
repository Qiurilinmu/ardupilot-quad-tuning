# Changelog

All notable changes to `ardupilot-quad-tuning` will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Automated zero-dependency smoke & regression test suite (`tests/test_smoke.py`) using synthetic ArduPilot DataFlash `.bin` logs (including Batch Sampler `ISBH`/`ISBD` FFT, `VISV` delay sweep, `ATT` wobble FFT, and Loiter drag ratio) and `.param` fixtures.
- GitHub Actions CI workflow (`.github/workflows/ci.yml`) testing Python 3.11 and 3.12 on every push and pull request.
- This `CHANGELOG.md` for structured version tracking.

## [1.0.0] - 2026-12-17

### Added
- Initial open-source release of `ardupilot-quad-tuning` Agent Skill (`SKILL.md`).
- Zero-dependency DataFlash `.bin` 9-module diagnostic CLI (`scripts/diagnose_bin.py`) supporting single-log analysis and two-log `--compare` A/B diffs.
- Zero-dependency `.param` configuration auditor and diff CLI (`scripts/audit_param.py`) with ArduCopter 4.5/4.6 vs. 4.7+ SI unit detection and RC/servo decoding.
- Battle-tested `references/diagnosis_playbook.md` and `references/param_recipes.md` covering both indoor GPS-denied ExternalNav (LiDAR/VIO) and outdoor GPS quadcopters.
- Bilingual (English / Simplified Chinese) `README.md` and MIT `LICENSE`.
