# ArduPilot Multirotor Tuning, Pre-Flight & Diagnostics Skill

[![Version](https://img.shields.io/badge/Version-v1.2.1-brightgreen.svg)](CHANGELOG.md)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![ArduCopter](https://img.shields.io/badge/ArduCopter-4.3%20--%204.7%2B-orange.svg)](https://ardupilot.org/copter/)
[![Python](https://img.shields.io/badge/Python-3.8%2B%20(Zero%20Deps)-green.svg)](scripts/diagnose_bin.py)
[![Agent Skills](https://img.shields.io/badge/Agent%20Skills-Compatible-purple.svg)](https://skills.sh/)

**[English](#english) | [简体中文](#简体中文)**

---

<a id="english"></a>
## English

An **evidence-driven, inside-out diagnostic, pre-flight safety check & iterative tuning Agent Skill** (plus standalone zero-dependency CLI tools) for **ArduPilot / ArduCopter (4.3 – 4.7+)** multirotors (**Quad / Hexa / Octa / Y6**) — covering both **indoor GPS-denied ExternalNav (LiDAR / VIO + Rangefinder)** and **outdoor GPS** configurations.

Works seamlessly with **Antigravity, Claude Code, Cursor, Codex**, and any Agent Skills–compatible coding assistant, or as standalone Python scripts with **zero third-party dependencies** (no `pymavlink` required).

### Key Capabilities

- **Zero-Dependency DataFlash `.bin` Analyzer (`scripts/diagnose_bin.py`)**
  - **Multi-Frame & Multi-Flight Auto-Detection**: Automatically detects ArduCopter firmware version, frame class (`Quad / Hexa / Octa / Y6`), motor channels (`SERVO*_FUNCTION = 33..40`), and splits multi-takeoff logs (`--flight N`).
  - **Two-Log Quantitative A/B Diff (`--compare`)**: Lists non-calibration parameter diffs alongside a side-by-side `METRIC A/B COMPARISON` table.
  - **Multi-IMU Vibration & GYRO-Fundamental Batch FFT (`ISBH`/`ISBD`)**: Compares `IMU0 / IMU1 / IMU2` side-by-side, selects the `1×` GYRO fundamental peak (avoiding `2×/3×` accel harmonics), and recommends `INS_HNTCH_FREQ / BW / REF / HMNCS`.
  - **GPS-vs-Tilt Compass Flyaway Detector**: Cross-checks GPS course against tilt-acceleration direction to catch severe compass orientation/yaw mismatches (`>= 65°`) and excessive hard-iron offsets (`> ±600`).
  - **ExternalNav Delay Calibration (`VISV` vs EKF)**: Sweeps `-20 ms .. +120 ms` velocity alignment residuals to measure the exact end-to-end `VISO_DELAY_MS`.
  - **Welch Averaged Inner vs. Outer-Loop Wobble FFT (`ATT`)**: Runs 50%-overlap Welch FFT across the full flight to separate position-mode outer-loop wobble (`0.5–1.5 Hz`) from inner-loop Roll/Pitch oscillation (`>= 2.2 Hz`).
  - **True vs. EKF Hover Accuracy**: Compares EKF-reported hover error against ExternalNav (`VISP`) ground truth + linear regression slope (`EKF/VISP`) to detect vibrated-IMU over-trust (`EK3_ACC_P_NSE`).
  - **Loiter Stick Feel & Bounce-Back Quantification**: Computes `drag_ratio` and measures per-cycle stick-release coast and bounce-back distance (`cm`).
- **Pre-Flight Go/No-Go Checker & `.param` Auditor (`scripts/audit_param.py`)**
  - **`--preflight` Safety Gate**: Outputs `[GO] / [CAUTION] / [NO-GO]` (exit code `2` on blockers) before takeoff — catching motor-count mismatches, `ARMING_CHECK=0`, excessive compass offsets (`> ±600`), unused external compasses, `INS_HNTCH_REF=0`, disabled battery failsafes, and `PLND_ENABLED=1`.
  - Decodes flight modes (`FLTMODE1..6`), auxiliary RC switches (`RC*_OPTION`), motor/servo mappings (`SERVO*_FUNCTION`), and safety failsafes.
  - **ArduCopter 4.5/4.6 vs. 4.7+ SI Unit Guard**: Auto-detects `LOIT_SPEED` (`cm/s`) vs `LOIT_SPEED_MS` (`m/s`) and `PSC_VELXY_*` vs `PSC_NE_VEL_*` to prevent 100× unit mistakes.
- **Battle-Tested Playbook & Recipes (`references/`)**
  - Structured inside-out troubleshooting (`L0 Safety → L1 Vibe/Notch → L2 Sensors/Delay → L3 EKF3 → L4 Attitude → L5 Position/Alt → L6 Loiter Feel`) with safe per-iteration step bounds.

### Quick Install (as an Agent Skill)

```bash
# Install globally for Antigravity, Claude Code, Cursor, Codex, etc.
npx skills add Qiurilinmu/ardupilot-quad-tuning -g -y
```

Or clone manually into your agent's skills directory (e.g. `~/.agents/skills/ardupilot-quad-tuning` or `.agents/skills/ardupilot-quad-tuning`):

```bash
git clone https://github.com/Qiurilinmu/ardupilot-quad-tuning.git ~/.agents/skills/ardupilot-quad-tuning
```

Once installed, simply drop a `.bin` flight log or `.param` file into your agent chat and ask:
- *"Analyze this `.bin` log and tell me why it wobbles during forward flight."*
- *"Compare `flight_after.bin` against `flight_before.bin` and check if hover accuracy improved."*
- *"Audit this `.param` file and list all RC switch functions and safety risks."*

### Standalone CLI Usage (No AI Required)

```bash
# Full diagnostic report on a single DataFlash .bin log
python scripts/diagnose_bin.py flight.bin

# A/B comparison against a previous flight log
python scripts/diagnose_bin.py after.bin --compare before.bin

# Analyze a specific time window (seconds) and export JSON
python scripts/diagnose_bin.py flight.bin --window 120,200 --json report.json

# Pre-flight Go/No-Go safety check (exits 2 if blockers found)
python scripts/audit_param.py quad.param --preflight

# Audit a .param file (or diff against a reference drone)
python scripts/audit_param.py quad.param
python scripts/audit_param.py quad.param --diff reference.param
```

### Release History

- **`v1.2.1` (2026-12-25)**: Added CW vs. CCW motor group yaw-torque imbalance detector (Quad/X & Hexa/X) and motor floor-clipping (`MOT_SPIN_MIN`) tracking in `diagnose_bin.py`.
- **`v1.2.0` (2026-12-22)**: Added `--preflight` Go/No-Go safety checker, GPS-vs-tilt compass flyaway detector, compass hard-iron offset & external compass audit, multi-frame support (`Quad/Hexa/Octa/Y6`), GYRO-fundamental harmonic notch recommendation (`INS_HNTCH_HMNCS`), `XKF4 SM` mag anomaly check, and outdoor high-altitude `RFND` fix.
- **`v1.1.0` (2026-12-18)**: Added quantitative `METRIC A/B COMPARISON` table in `--compare`, Welch 50%-overlap FFT, multi-flight segmentation (`--flight N`), manual-mode wobble false-positive fix, Roll inner-loop oscillation check, synthetic regression tests (`tests/test_smoke.py`), and GitHub Actions CI.
- **`v1.0.0` (2026-12-17)**: Initial open-source release with 9-module zero-dependency `.bin` analyzer, `.param` auditor, and indoor/outdoor tuning playbooks.

See [CHANGELOG.md](CHANGELOG.md) for full details.

### Example Diagnostic Output (Excerpt)

```text
=== 2. VIBRATION / MULTI-IMU / NOTCH ===
  IMU0: X=22.43 (max 36.8) | Y=8.44 (max 21.6) | Z=6.46 (max 11.4) | Clip+=0
  IMU1 [PRIMARY]: X=14.05 (max 24.5) | Y=5.30 (max 12.7) | Z=3.16 (max 4.9) | Clip+=0
  Batch FFT (top peaks Hz / amp):
    ACCEL_IMU0: X:[(256.9, 0.0452), (260.8, 0.0452)] | Y:[(256.9, 0.0165)]

=== 3. SENSORS (EXTNAV / GPS / RFND) ===
  VISP: 20.0 Hz (n=2262, dt p50=49.9ms, p95=57.8ms, max=65.0ms) | VISO_DELAY_MS=60.0
  VISV delay scan (cm/s): -20ms:3.62, +0ms:3.01, +20ms:2.68, +40ms:2.62, +60ms:3.00 ==> best ~40 ms

=== 8. AUTOMATED FINDINGS ===
  [SUGGEST ] (EXTNAV) VISV-EKF velocity alignment peaks at ~40 ms vs current VISO_DELAY_MS=60 ms.
  [WARN    ] (ATTITUDE) Attitude tracking error high (Roll RMS=0.96 deg, Pitch RMS=1.46 deg, target <0.8 deg)
  [WARN    ] (WOBBLE) Outer-loop Pitch wobble at 0.89 Hz (DesPitch amp=0.90 deg)
  [WARN    ] (LOITER) LOIT_ANG_MAX=15.0 deg vs LOIT_SPEED=0.50 m/s gives high drag ratio (5.26 > 3.5)
  [SUGGEST ] (LOITER) LOIT_BRK_DELAY=1.00 s delays braking after stick release -> causes coast + bounce-back
```

### Repository Structure

```text
ardupilot-quad-tuning/
├── SKILL.md                         # Main Agent Skill workflow & report template
├── scripts/
│   ├── diagnose_bin.py              # Zero-dependency DataFlash .bin 9-module analyzer
│   └── audit_param.py               # Zero-dependency .param auditor & diff tool
├── references/
│   ├── diagnosis_playbook.md        # Symptom → Evidence → Root Cause → Prescription handbook
│   └── param_recipes.md             # ArduCopter 4.5/4.6 vs 4.7+ unit map & indoor/outdoor recipes
├── README.md
└── LICENSE
```

---

<a id="简体中文"></a>
## 简体中文

面向 **ArduPilot / ArduCopter（4.3 – 4.7+）多旋翼无人机（四轴 / 六轴 / 八轴 / Y6）**的**全链路定量诊断、起飞前安全预检与迭代调参 Agent Skill**（同时附带零依赖独立 Python 诊断脚本），完整覆盖**室内无 GPS（LiDAR / VIO 外部定位 + 激光定高）**与**室外 GPS** 两类常见构型。

支持 **Antigravity、Claude Code、Cursor、Codex** 等主流 AI Agent 工具一键安装；脚本仅使用 Python 标准库（**无需安装 `pymavlink`**），不借助 AI 也能直接命令行独立运行。

### 核心特性

- **零依赖 DataFlash `.bin` 9 维全自动体检（`scripts/diagnose_bin.py`）**
  - **多旋翼构型 & 多架次自动适配**：自动识别固件版本、机架构型（`Quad / Hexa / Octa / Y6`）、电机通道（`SERVO*_FUNCTION = 33..40`），支持多起降日志自动分段（`--flight N`）。
  - **双日志量化 A/B 回归对比（`--compare`）**：自动列出前后两架次的非标定参数差异，并输出核心指标前后对比表（震动、EKF、姿态 RMS、D 项噪声、定高、悬停、回弹）。
  - **多 IMU 横向对比 + GYRO 基频优先 Batch FFT（`ISBH`/`ISBD`）**：优先锁定 `1×` 陀螺仪基频（避免误选 `2×/3×` 加计谐波），直接推荐 `INS_HNTCH_FREQ / BW / REF / HMNCS`。
  - **防冲机罗盘航向一致性检测**：交叉比对 GPS 真实航迹与机身倾斜加速方向，秒级定位导致 Loiter/Land 画圈或冲机的罗盘偏航（`>= 65°`）与硬铁偏置超限（`> ±600`）。
  - **外部定位延迟自动标定（`VISV` vs EKF）**：自动扫描 `-20 ms ~ +120 ms` 速度对齐残差，直接锁定最优 `VISO_DELAY_MS`。
  - **Welch 分段平均内外环晃动 FFT（`ATT`）**：覆盖全航段区分位置模式外环低频晃动（`0.5–1.5 Hz`）与内环 Roll/Pitch 高频抖动（`>= 2.2 Hz`）。
  - **真/假悬停精度双口径对比 & Loiter 回弹量化**：对比 EKF 与外部定位（`VISP`）真值，量化每次推杆松杆的滑行与回弹距离（`cm`）。
- **起飞前全面预检（Go/No-Go）与 `.param` 审计（`scripts/audit_param.py`）**
  - **`--preflight` 起飞前放行门禁**：一键输出 `[GO] / [CAUTION] / [NO-GO]`（存在致命阻塞项时返回退出码 `2`），起飞前拦截电机数不匹配、`ARMING_CHECK=0`、罗盘偏置超限（`> ±600`）、未启用外置罗盘、油门陷波 `INS_HNTCH_REF=0`、电池保护未开与 `PLND_ENABLED=1` 等炸机隐患。
  - 自动解码飞行模式（`FLTMODE1..6`）、遥控开关（`RC*_OPTION`）、电机映射与 ArduCopter 4.5/4.6 vs 4.7+ SI 单位防呆。
- **实战沉淀的诊断手册与处方库（`references/`）**
  - 严格遵循 `L0 安全 → L1 震动/陷波 → L2 传感器/延迟 → L3 EKF3 融合 → L4 姿态内环 → L5 位置/定高 → L6 Loiter 手感` 的由内向外调参逻辑，给出单轮安全步长与 60–90 秒标准复飞验证科目。

### 一行安装（作为 Agent Skill）

```bash
# 全局安装（兼容 Antigravity / Claude Code / Cursor / Codex）
npx skills add Qiurilinmu/ardupilot-quad-tuning -g -y
```

或手动克隆到你的 Agent 技能目录（如 `~/.agents/skills/ardupilot-quad-tuning`）：

```bash
git clone https://github.com/Qiurilinmu/ardupilot-quad-tuning.git ~/.agents/skills/ardupilot-quad-tuning
```

安装完成后，直接在对话框中上传 `.bin` 飞行日志或 `.param` 参数文件即可触发，例如：
- *“帮我分析一下这个 `.bin` 日志，为什么推杆飞行时有点晃动？”*
- *“对比一下 `log19.bin` 和 `log18.bin`，看看改完参数后悬停和姿态有没有提升。”*
- *“帮我检查一下这份 `.param` 参数表有没有安全隐患，并列出各遥控通道的功能。”*

### 独立命令行用法（不依赖 AI 也能直接跑）

```bash
# 单份 .bin 日志全量诊断
python scripts/diagnose_bin.py flight.bin

# 调参前后双日志 A/B 对比
python scripts/diagnose_bin.py after.bin --compare before.bin

# 指定空中时间段（秒）并导出结构化 JSON
python scripts/diagnose_bin.py flight.bin --window 120,200 --json report.json

# 起飞前全面预检（输出 GO / CAUTION / NO-GO 放行结论）
python scripts/audit_param.py quad.param --preflight

# 单份 .param 参数表体检 / 与基准机对比差异
python scripts/audit_param.py quad.param
python scripts/audit_param.py quad.param --diff reference.param
```

### 版本更新记录

- **`v1.2.1` (2026-12-25)**：新增 Quad/X 与 Hexa/X 的 **CW vs CCW 电机组偏航力矩失衡自动检测**（精准揪出机臂扭转/电机座歪斜或桨叶不匹配）与 **电机触底（`MOT_SPIN_MIN`）下限检测**。
- **`v1.2.0` (2026-12-22)**：新增 `--preflight` 起飞前全面安全预检（Go/No-Go 门禁）、GPS 航迹 vs 倾斜方向防冲机检测、磁罗盘硬铁偏置与外置罗盘检查、多旋翼构型通用支持（四轴/六轴/八轴/Y6）、GYRO 基频优先谐波陷波推荐（自动输出 `INS_HNTCH_HMNCS`）、`XKF4 SM` 磁异常检测与室外高空 `RFND` 假警报修复。
- **`v1.1.0` (2026-12-18)**：补齐 `--compare` 双日志量化 A/B 指标对比表、Welch 50% 重叠平均 FFT、多架次起降分段（`--flight N`）、修复手动模式晃动误报与 Roll 内环振荡漏检、新增合成日志自动化回归测试与 GitHub Actions CI。
- **`v1.0.0` (2026-12-17)**：初始开源发布，内置零依赖 9 维 `.bin` 诊断脚本、`.param` 审计工具及室内/室外调参手册。

完整变更详情见 [CHANGELOG.md](CHANGELOG.md)。

> **Windows PowerShell 提示**：若本机存在残留的用户站点包冲突，可在命令前加 `$env:PYTHONNOUSERSITE='1';`。

### 安全声明

本工具与调参处方基于实机调参工程经验整理，仅用于辅助诊断与参数优化。任何参数修改后请在安全空旷环境低空试飞验证，并在首次测试提升 PID 后落地检查电机温度；若日志出现加速度计削顶（`Clip > 0`）或电机饱和，请务必先排查机械与动力硬件问题。

### License

本项目基于 [MIT License](LICENSE) 开源，欢迎提 Issue、PR 或补充更多机型（六轴 / 涵道 / 光流等）的诊断模板。
