# Changelog

All notable changes to `ardupilot-quad-tuning` will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.2.1] - 2026-12-25

### Added
- **CW vs. CCW Yaw Torque Imbalance Detector (`scripts/diagnose_bin.py`)**: Automatically compares clockwise vs. counter-clockwise motor groups on Quad/X and Hexa/X frames and flags systemic yaw torque imbalances (`|CW - CCW| >= 35 us`) caused by twisted motor mounts/arms or mismatched props.
- **Motor Floor Clipping Detection (`scripts/diagnose_bin.py`)**: Tracks per-motor `floor_pct` near `MOT_SPIN_MIN` alongside upper saturation to catch loss of downward control authority on high thrust-to-weight airframes.

## [1.2.0] - 2026-12-22

### Added
- **Pre-Flight Go/No-Go Checklist (`scripts/audit_param.py --preflight`)**: Runs a structured pre-flight safety gate (`[GO] / [CAUTION] / [NO-GO]`, exits with code `2` on `NO-GO`) covering motor-count vs `FRAME_CLASS`, `ARMING_CHECK`, radio/battery failsafes, compass hard-iron offset limits (`±600`), unused external compasses, `COMPASS_ORIENT` heading verification reminder, `PLND_ENABLED` warning, and throttle-based harmonic notch `INS_HNTCH_REF` sanity.
- **GPS Course vs. Tilt-Acceleration Flyaway Detector (`scripts/diagnose_bin.py`)**: Automatically catches severe compass orientation / yaw mismatches (`>= 65°`) that cause Loiter/Land toilet-bowling and flyaways.
- **Compass Offset & External Compass Checks**: Flags active compasses with excessive hard-iron offsets (`|COMPASS_OFS_*| > 600`) and unused external compasses in both `diagnose_bin.py` and `audit_param.py`.
- **Multi-Frame Support (`Quad / Hexa / Octa / OctaQuad / Y6 / Tri / DodecaHexa`)**: Dynamic motor-count validation via `FRAME_CLASS` and frame-aware diagnostic report headers.
- **Magnetometer Innovation (`XKF4 SM >= 1.0`) & High Thrust-to-Weight (`ThH < 0.20`) Checks**: Flags ground magnetic anomalies and advises conservative rate gains on overpowered airframes.

### Fixed
- **Harmonic Notch Fundamental Selection**: `notch_recommendation` now prioritizes `1×` GYRO fundamental peaks over stronger `2×/3×` accelerometer harmonics and automatically recommends `INS_HNTCH_HMNCS` (`3` or `7`).
- **Outdoor High-Altitude RangeFinder Alerts**: Downgrades `RFND Stat=3 (OutOfRangeHigh)` alerts to `INFO` when `EK3_SRC1_POSZ != 2` so outdoor flights no longer trigger false `WARN`s.

## [1.1.0] - 2026-12-18

### Added
- **Quantitative A/B Metric Comparison (`scripts/diagnose_bin.py --compare`)**: Prints a side-by-side `METRIC A/B COMPARISON` table (vibration, EKF4 `SV/SP`, attitude RMS, D-term noise, altitude hold, hover `p90`, Loiter bounce) alongside non-calibration parameter diffs.
- **Welch 50%-Overlap Averaged FFT**: Covers the entire flight window for low-frequency wobble analysis rather than truncating to the initial 1024 samples.
- **Multi-Flight Segmentation (`--flight N`) & Adaptive PWM Saturation**: Splits multi-takeoff logs into separate flights and adapts saturation thresholds to `MOT_PWM_MIN/MAX`.
- **Additional Automated Diagnostics**: Detects unused healthy RangeFinders during Baro ground-effect turbulence, hover-throttle (`ThH`) learning drift, disabled battery failsafes (`BATT_FS_LOW/CRT_ACT=0`), and disabled voltage thrust compensation (`MOT_BAT_VOLT_MAX=0`).
- **Automated Regression Tests & CI**: Added zero-dependency synthetic `.bin`/`.param` test suite (`tests/test_smoke.py`) and GitHub Actions CI workflow (`.github/workflows/ci.yml`).

### Fixed
- **Manual-Mode Wobble False Positives**: Scoped outer-loop `0.45–1.6 Hz` `DesRoll/DesPitch` wobble detection strictly to position-controlled flight modes (`LOITER/GUIDED/POSHOLD/AUTO/RTL/BRAKE/FLOWHOLD`).
- **Inner-Loop Roll Oscillation Check**: Added missing `>= 2.2 Hz` `ErrRoll` oscillation detection to match Pitch.

## [1.0.0] - 2026-12-17

### Added
- Initial open-source release of `ardupilot-quad-tuning` Agent Skill (`SKILL.md`).
- Zero-dependency DataFlash `.bin` 9-module diagnostic CLI (`scripts/diagnose_bin.py`) and `.param` auditor (`scripts/audit_param.py`) with ArduCopter 4.5/4.6 vs. 4.7+ SI unit detection.
- Battle-tested `references/diagnosis_playbook.md` and `references/param_recipes.md` covering indoor GPS-denied ExternalNav (LiDAR/VIO) and outdoor GPS builds.
- Bilingual (English / Simplified Chinese) `README.md` and MIT `LICENSE`.
