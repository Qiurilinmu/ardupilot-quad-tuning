---
name: ardupilot-quad-tuning
description: >-
  End-to-end quantitative diagnostics and iterative tuning workflow for ArduPilot / ArduCopter
  quadcopters (4.3–4.7+, both indoor LiDAR/VIO ExternalNav and outdoor GPS). Use this skill
  whenever the user asks to analyze a DataFlash `.bin` flight log, audit or diff `.param`/`.parm`
  parameter files, decode RC channels/flight modes, troubleshoot hover sway, stick-flight wobble,
  Loiter bounce-back or sluggish feel, vibration/multi-IMU selection, harmonic notch FFT tuning,
  EKF3 innovation or `VISO_DELAY_MS` calibration, attitude/position PID tuning, altitude hold,
  CG trim, or PreArm/Failsafe errors — even if they only upload a `.bin`/`.param` file and say
  "帮我看一下日志/参数怎么优化" or "飞机晃动怎么调".
---

# ArduPilot 四旋翼全链路调参诊断指南

本技能用于对任意 **ArduPilot / ArduCopter（4.3–4.7+）四旋翼无人机**执行**证据驱动、由内向外**的自动化日志诊断、参数表体检与分步调参闭环，同时覆盖**室内无 GPS（LiDAR / VIO ExternalNav + 测距定高）**与**室外 GPS** 两种构型。

---

## 核心工程原则（为什么必须这样调）

1. **先证据，后给参**：绝不凭感觉或单靠飞手主观描述盲改 PID。任何 `.bin` 日志或 `.param` 文件，必须先跑内置零依赖 Python 诊断脚本拿到全部定量指标再下结论。
2. **严格“由内向外”分层排查**：
   - `L0 安全/异常` → `L1 机械/震动/多 IMU/陷波` → `L2 传感器/外部定位/延迟` → `L3 EKF3 融合权重` → `L4 姿态内环 (ATC)` → `L5 位置与高度外环 (PSC)` → `L6 操控手感 (Loiter)`。
   - **原因**：下层存在硬件削顶、陷波跑偏、传感器延迟失配或内环发软时，强调上层位置环只会把相位滞后放大成 `0.7–1.3 Hz` 低频晃动或电机过热。
3. **单轮可控变更 + A/B 回归**：每轮改参只聚焦 1–2 个相邻层级，PID 增益单步幅度控制在 `±15%–25%`；下一轮必须用 `--compare` 与上一架次日志做定量前后对比，确认每项指标真正改善且未引入 D 项飙升或震动超限。
4. **严防 ArduCopter 4.5/4.6 与 4.7+ 单位混用**：ArduCopter 4.7 起 `LOIT_SPEED_MS` / `LOIT_ACC_MAX_M` / `LOIT_BRK_*_M` 全部改为 **SI 单位（m/s, m/s²）**，与 4.5/4.6 的 `cm/s` 相差 100 倍！给出参数建议前必须先核实目标飞控的固件参数体系。

---

## 第一步：运行内置零依赖诊断脚本

脚本仅使用 Python 标准库（无需安装 `pymavlink`），跨平台直接运行。在 Windows PowerShell 中如遇用户站点包污染，建议加 `$env:PYTHONNOUSERSITE='1'`。

### 1.1 分析 DataFlash `.bin` 日志

- **单日志全维度体检**：
  ```bash
  python scripts/diagnose_bin.py <flight.bin>
  ```
- **调参前后双日志 A/B 对比（自动输出非标定参数 Diff）**：
  ```bash
  python scripts/diagnose_bin.py <after.bin> --compare <before.bin>
  ```
- **指定时间窗口或导出 JSON 供二次深度分析**：
  ```bash
  python scripts/diagnose_bin.py <flight.bin> --window 120,200 --json report.json
  ```

脚本会自动识别电机通道（通过 `SERVO*_FUNCTION=33..40`）、起降空中段，并一次性输出 9 个模块的数据：
1. 固件版本、模式序列、空中 `ERR` / Failsafe 统计；
2. 4 电机 PWM 均衡度与饱和率、悬停油门 `ThH` vs `INS_HNTCH_REF`、电池压降；
3. **全部 IMU 横向震动对比（`IMU0/1/2` 均值/峰值/削顶）** 与 Batch Sampler (`ISBH/ISBD`) 高频 FFT 峰值；
4. 外部定位 `VISP` 帧率/卡顿、**`VISV` vs EKF 速度相位延迟扫描（精确测出 `VISO_DELAY_MS`）**、GPS 与激光测距 `RFND` 有效率；
5. `XKF4` 创新比率（`SV/SP/SH/SM`）与 `XKF2` 加计偏置漂移；
6. `ATT` Roll/Pitch/Yaw 跟踪误差、`PIDR/P/Y` D 项噪声、以及 **`Des` vs `Err` 低频 FFT（一眼区分外环 0.5–1.5 Hz 晃动 vs 内环 >2 Hz 抖动）**；
7. 稳态悬停精度（同时给出 **EKF 视角** 与 **真实 VISP 视角** 的 `p50/p90/max`、`<=3cm` 达标率及 `EKF/VISP` 回归斜率）；
8. 油门回中定高误差（含水平机动耦合）；
9. Loiter 阻尼比 `drag_ratio` 与每次 **推杆 → 松杆的滑行与回弹距离（`BOUNCE`）**。

### 1.2 起飞前全面预检与 `.param` / `.parm` 参数表体检

- **起飞前全面预检（输出 `GO / CAUTION / NO-GO` 放行结论，有致命隐患返回退出码 2）**：
  ```bash
  python scripts/audit_param.py <drone.param> --preflight
  ```
- **单参数表体检（自动解码飞行模式、全部 RC 辅助开关、电机映射与安全项）**：
  ```bash
  python scripts/audit_param.py <drone.param>
  ```
- **对比目标机与基准机参数差异**：
  ```bash
  python scripts/audit_param.py <target.param> --diff <reference.param>
  ```

---

## 第二步：按需加载参考手册定位根因

拿到脚本输出后，结合用户描述的现象查阅对应参考文档（保持上下文精简，按需读取）：

- **[diagnosis_playbook.md](./references/diagnosis_playbook.md)**：当需要查具体症状根因、量化阈值、多 IMU 选型、谐波陷波校准、`VISO_DELAY_MS` 与受振加计 `EK3_ACC_P_NSE` 权衡、内外环晃动 FFT 区分、Loiter 回弹消除或重心静偏处理时阅读。
- **[param_recipes.md](./references/param_recipes.md)**：当需要核对 ArduCopter 4.5/4.6 vs 4.7+ 参数命名与单位换算、单轮安全步长、室内 LIO 3cm 级精调处方、室外 GPS 处方或自定义提取日志消息字段时阅读。

---

## 第三步：深度追查（当标准报告发现异常时）

若 `diagnose_bin.py` 暴露特定局部异常（如某一次特定急停回弹异常、某几秒发生高度突变或 EKF 告警），可在临时目录写极简一次性分析脚本（复用 `diagnose_bin.py` 中的 `parse_bin` 函数）打印该时间窗内逐 0.2s 的 `RCIN / ATT / PSCN / PSCE / VISP / XKF3` 时序轨迹，做到根因 100% 可证伪。

---

## 第四步：输出结构化诊断报告

每次向用户交付诊断结论时，使用清晰、结论先行的结构：

```markdown
## 1. 总体健康结论（一句话定性）
- 是否安全可飞 / 与上一版相比核心指标升降 / 当前主要瓶颈所在层级（L0–L6）。

## 2. 关键量化指标汇总（双日志时用前后对比表）
| 维度 | 上一版（如有） | 本次实测 | 达标基准 | 状态 |
| :--- | :--- | :--- | :--- | :--- |
| 空中报错 / 电机饱和 | ... | ... | 0 / <1% | ... |
| 震动与主 IMU | ... | ... | <15 m/s², Clip=0 | ... |
| 定位频率与延迟 | ... | ... | 无卡顿, 延迟匹配 | ... |
| EKF 创新 (SV/SP) | ... | ... | p90<0.3, max<0.6 | ... |
| 姿态跟踪 (R/P/Y) | ... | ... | R/P<0.7°, Y<2° | ... |
| 稳态悬停 (EKF / 真值) | ... | ... | p90<=3-5cm (室内) | ... |
| 松杆回弹 / 定高 | ... | ... | <=3cm / RMS<=2cm | ... |

## 3. 根因拆解（按优先级从低层到高层）
- 用具体日志数值 + 物理机理说明“为什么会这样”。

## 4. 下一轮推荐改参清单（区分【必改】与【可选微调】）
- 明确标注目标固件参数名（核实 4.5/4.6 vs 4.7 单位）、当前值 → 建议值、修改理由。
- 若所有核心指标已达到优秀基准且无安全隐患，**明确建议停止折腾参数、进入固化备份**，并提示物理瓶颈上限（如单轴震动临近保护阈值）。

## 5. 复飞验证科目与安全提示
- 给出针对本轮改动的 60–90 秒验证飞法（悬停 / 推杆急停 / 偏航 / 落地摸电机温度）。
```

---

## 常见误区速防

- **只看 EKF 悬停误差不看 `VISP` 真值**：受振 IMU 会让 EKF 内部误判误差只有 2cm 而实际机身在 ±6cm 晃动；有外部定位时必须双口径核对。
- **改完 LIO/外部定位频率（如 10 Hz → 20 Hz）忘了复测 `VISO_DELAY_MS`**：采样周期减半后延迟通常下降 30–50 ms，不改延迟会诱发机动晃动。
- **油门陷波开启却忘了同步 `INS_HNTCH_REF`**：换电池/增重后悬停油门 `ThH` 变化超过 0.05，会导致动态陷波中心频率整体打偏。
- **为了“更稳”盲目调大 `PSC_NE_VEL_P/D`**：外环带宽逼近内环时反而诱发 `0.8–1.2 Hz` 推杆晃动；应先提姿态内环刚性，再稳健匹配外环。
- **未关 `BATT_LOW_MAH` 导致半电误保护**：未精校电流计或使用高压电芯时，务必检查 mAh Failsafe 是否会误触。
