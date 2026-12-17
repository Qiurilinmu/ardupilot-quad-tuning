# ArduPilot Quadcopter Tuning & Diagnostics Skill

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![ArduCopter](https://img.shields.io/badge/ArduCopter-4.3%20--%204.7%2B-orange.svg)](https://ardupilot.org/copter/)
[![Python](https://img.shields.io/badge/Python-3.8%2B%20(Zero%20Deps)-green.svg)](scripts/diagnose_bin.py)
[![Agent Skills](https://img.shields.io/badge/Agent%20Skills-Compatible-purple.svg)](https://skills.sh/)

**[English](#english) | [简体中文](#简体中文)**

---

<a id="english"></a>
## English

An **evidence-driven, inside-out diagnostic & iterative tuning Agent Skill** (plus standalone zero-dependency CLI tools) for **ArduPilot / ArduCopter (4.3 – 4.7+)** quadcopters — covering both **indoor GPS-denied ExternalNav (LiDAR / VIO + Rangefinder)** and **outdoor GPS** configurations.

Works seamlessly with **Antigravity, Claude Code, Cursor, Codex**, and any Agent Skills–compatible coding assistant, or as standalone Python scripts with **zero third-party dependencies** (no `pymavlink` required).

### Key Capabilities

- **Zero-Dependency DataFlash `.bin` Analyzer (`scripts/diagnose_bin.py`)**
  - Automatically detects ArduCopter firmware version, motor channels (`SERVO*_FUNCTION = 33..40`), and airborne flight windows.
  - **Two-Log A/B Diff (`--compare`)**: Lists non-calibration parameter diffs between consecutive flights alongside quantitative before/after metrics.
  - **Multi-IMU Vibration & High-Rate Batch FFT (`ISBH`/`ISBD`)**: Compares `IMU0 / IMU1 / IMU2` vibration & clipping side-by-side and computes high-frequency PSD peaks to dial in `INS_HNTCH_FREQ` & `INS_HNTCH_REF`.
  - **ExternalNav Delay Calibration (`VISV` vs EKF)**: Sweeps `-20 ms .. +120 ms` velocity alignment residuals to measure the exact end-to-end `VISO_DELAY_MS`.
  - **Inner vs. Outer-Loop Wobble FFT (`ATT`)**: Runs low-frequency FFT on `DesPitch/DesRoll` vs `ErrPitch/ErrRoll` to separate outer-loop position/velocity wobble (`0.5–1.5 Hz`) from inner-loop attitude oscillation (`>2 Hz`).
  - **True vs. EKF Hover Accuracy**: Compares EKF-reported hover error against ExternalNav (`VISP`) ground truth + linear regression slope (`EKF/VISP`) to detect vibrated-IMU over-trust (`EK3_ACC_P_NSE`).
  - **Loiter Stick Feel & Bounce-Back Quantification**: Computes `drag_ratio` and measures per-cycle stick-release coast and bounce-back distance (`cm`).
- **Configuration Auditor & Diff (`scripts/audit_param.py`)**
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

# Audit a .param file (or diff against a reference drone)
python scripts/audit_param.py quad.param
python scripts/audit_param.py quad.param --diff reference.param
```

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

面向 **ArduPilot / ArduCopter（4.3 – 4.7+）四旋翼无人机**的**全链路定量诊断与迭代调参 Agent Skill**（同时附带零依赖独立 Python 诊断脚本），完整覆盖**室内无 GPS（LiDAR / VIO 外部定位 + 激光定高）**与**室外 GPS** 两类常见构型。

支持 **Antigravity、Claude Code、Cursor、Codex** 等主流 AI Agent 工具一键安装；脚本仅使用 Python 标准库（**无需安装 `pymavlink`**），不借助 AI 也能直接命令行独立运行。

### 核心特性

- **零依赖 DataFlash `.bin` 9 维全自动体检（`scripts/diagnose_bin.py`）**
  - **自动适配机型**：自动识别固件版本、电机输出通道（`SERVO*_FUNCTION = 33..40`）和空中起降时间段。
  - **双日志 A/B 回归对比（`--compare`）**：自动列出前后两架次的非标定参数差异，用数据验证每一轮改参的真实收益。
  - **多 IMU 横向对比 + 高频 Batch Sampler FFT（`ISBH`/`ISBD`）**：同时评估 `IMU0 / IMU1 / IMU2` 震动与削顶，直接从高频频谱测出桨叶共振基频，精准标定 `INS_HNTCH_FREQ` 与 `INS_HNTCH_REF`。
  - **外部定位延迟自动标定（`VISV` vs EKF）**：自动扫描 `-20 ms ~ +120 ms` 速度对齐残差，直接锁定最优 `VISO_DELAY_MS`（尤其适合 10 Hz / 20 Hz 切频后的重标定）。
  - **内外环晃动 FFT 一眼区分（`ATT`）**：对期望角 `DesPitch/DesRoll` 与跟踪误差 `ErrPitch/ErrRoll` 做低频 FFT，瞬间区分外环位置/速度环激发的 `0.5–1.5 Hz` 周期晃动与内环姿态环 `>2 Hz` 高频抖动。
  - **真/假悬停精度双口径对比**：同时统计 EKF 视角与外部定位（`VISP`）真值的 `p50 / p90 / max`、`<= 3 cm` 达标率及 `EKF/VISP` 线性回归斜率，精准揪出受振加速度计污染导致的 EKF 权重失衡。
  - **Loiter 推杆阻尼与松杆回弹量化**：自动检测每一次 `推杆 → 松杆` 周期，计算滑行距离（`coast`）、回弹距离（`BOUNCE`）与阻尼比 `drag_ratio`，根治“推不动 + 松杆往回退”。
- **`.param` 参数表体检与对比（`scripts/audit_param.py`）**
  - 自动解码飞行模式（`FLTMODE1..6`）、全部遥控辅助开关（`RC*_OPTION`）、电机/舵机映射（`SERVO*_FUNCTION`）以及 Failsafe / 电池 / 围栏安全项。
  - **ArduCopter 4.5/4.6 与 4.7+ 单位防呆**：自动识别 `LOIT_SPEED`（`cm/s`）与 `LOIT_SPEED_MS`（`m/s`）以及 `PSC_VELXY_*` 与 `PSC_NE_VEL_*` 命名差异，杜绝 100 倍单位填错风险。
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

# 单份 .param 参数表体检 / 与基准机对比差异
python scripts/audit_param.py quad.param
python scripts/audit_param.py quad.param --diff reference.param
```

> **Windows PowerShell 提示**：若本机存在残留的用户站点包冲突，可在命令前加 `$env:PYTHONNOUSERSITE='1';`。

### 安全声明

本工具与调参处方基于实机调参工程经验整理，仅用于辅助诊断与参数优化。任何参数修改后请在安全空旷环境低空试飞验证，并在首次测试提升 PID 后落地检查电机温度；若日志出现加速度计削顶（`Clip > 0`）或电机饱和，请务必先排查机械与动力硬件问题。

### License

本项目基于 [MIT License](LICENSE) 开源，欢迎提 Issue、PR 或补充更多机型（六轴 / 涵道 / 光流等）的诊断模板。
