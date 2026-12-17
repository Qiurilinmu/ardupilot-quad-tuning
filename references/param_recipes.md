# ArduCopter 四旋翼参数版本对照与调参处方库

> 本文件供快速核对 ArduCopter 4.5/4.6 与 4.7+ 参数命名/单位差异、单次调参安全步长，以及室内 LIO/VIO 与室外 GPS 两类典型场景的参考配方。

## 1. ArduCopter 4.5/4.6 vs 4.7+ 参数命名与单位对照（防填错炸机！）

ArduCopter 4.7 将位置环与 Loiter 参数统一迁移为 **SI 国际单位（米 / 秒）**，切勿把 4.5/4.6 的 `cm/s` 数值直接填进 4.7！

| 功能 | ArduCopter 4.5 / 4.6 参数名（单位） | ArduCopter 4.7+ 参数名（单位） | 换算关系 |
| :--- | :--- | :--- | :--- |
| 水平位置 P | `PSC_POSXY_P` (1/s) | `PSC_NE_POS_P` (1/s) | 数值相同 |
| 水平速度 PID | `PSC_VELXY_P / I / D` | `PSC_NE_VEL_P / I / D` | 数值相同 |
| 高度位置 P | `PSC_POSZ_P` (1/s) | `PSC_D_POS_P` (1/s) | 数值相同 |
| 高度速度 P | `PSC_VELZ_P` (1/s) | `PSC_D_VEL_P` (1/s) | 数值相同 |
| 高度加速度 PID | `PSC_ACCZ_P / I / D` | `PSC_D_ACC_P / I / D` | 数值相同 |
| Loiter 最大速度 | `LOIT_SPEED` (**cm/s**，如 `150`) | `LOIT_SPEED_MS` (**m/s**，如 `1.5`) | `÷ 100` |
| Loiter 最大加速度 | `LOIT_ACC_MAX` (**cm/s²**，如 `150`) | `LOIT_ACC_MAX_M` (**m/s²**，如 `1.5`) | `÷ 100` |
| Loiter 刹车减速度 | `LOIT_BRK_ACCEL` (**cm/s²**，如 `150`) | `LOIT_BRK_ACC_M` (**m/s²**，如 `1.5`) | `÷ 100` |
| Loiter 刹车加加速度 | `LOIT_BRK_JERK` (**cm/s³**，如 `300`) | `LOIT_BRK_JRK_M` (**m/s³**，如 `3.0`) | `÷ 100` |
| Loiter 最大倾角 | `LOIT_ANG_MAX` (deg) | `LOIT_ANG_MAX` (deg) | 数值相同 |
| Loiter 刹车延迟 | `LOIT_BRK_DELAY` (s) | `LOIT_BRK_DELAY` (s) | 数值相同 |
| GPS 类型 | `GPS_TYPE` / `GPS_TYPE2` | `GPS1_TYPE` / `GPS2_TYPE` | 枚举相同 |

---

## 2. 单次迭代安全调参铁律

1. **单轮最多动 1–2 个相邻层级**（例如本轮只调滤波+姿态，下一轮再调位置+Loiter），否则日志无法归因。
2. **增益单步幅度限制**：
   - `ATC_RAT_*_P / I / D`：每次变动 **`±15% ~ ±25%`**，严禁一次翻倍；
   - `ATC_ANG_*_P`：每次变动 **`±0.5 ~ ±1.0`**；
   - `PSC_NE_VEL_P / I / D`：每次变动 **`±15% ~ ±25%`**；
   - `EK3_ACC_P_NSE`：每次变动 **`±0.10 ~ ±0.15`**，上限建议不超过 `0.8`；
   - `VISO_DELAY_MS`：直接按 `diagnose_bin.py` 实测速度对齐曲线最小值设定（步进 `10–20 ms`）。
3. **每次改参后标准试飞科目（60–90 秒即足够诊断）**：
   - **科目 1（稳态悬停）**：离地 `1.0–1.5 m` 松杆静止悬停 `20–30 s`（评估真/假悬停误差、重心静偏、震动与陷波）；
   - **科目 2（推杆-松杆急停）**：前/后/左/右各推杆加速至目标巡航速度再彻底松杆，留足 `2.5 s` 静止观察窗口（评估外环晃动、松杆滑行与回弹、VISV 延迟标定）；
   - **科目 3（偏航与高度联动）**：原地左右旋转 `90°` + 水平机动时保持油门居中（评估 Yaw 跟踪刚性与机动定高耦合）；
   - **科目 4（落地热检查）**：上锁后手摸四个电机，确认无异常烫手。

---

## 3. 典型场景参考处方

### 场景 A：室内高精度 LiDAR / VIO 自主导航四旋翼（5–10 寸，20 Hz ExternalNav + 激光定高）

> 实战验证目标：室内悬停 `VISP p90 < 3 cm`（`>90% <= 3 cm`）、`Pitch/Roll Err_rms < 0.6°`、`Yaw Err_rms < 2.0°`、Loiter 松杆回弹 `< 3 cm`、定高 `RMS < 1.5 cm`。

- **EKF3 融合源（无 GPS）**：
  - `EK3_SRC1_POSXY = 6` (ExternalNav)
  - `EK3_SRC1_VELXY = 6` (ExternalNav)
  - `EK3_SRC1_POSZ = 2` (RangeFinder) 或 `6` (ExternalNav，视测距可靠性定)
  - `EK3_SRC1_YAW = 6` (ExternalNav，彻底规避室内钢筋磁场干扰)
  - `VISO_TYPE = 1` (MAVLink)
  - `VISO_DELAY_MS`：按 `diagnose_bin.py` 实测填入（常见 10 Hz `70–90 ms`，20 Hz `35–45 ms`）
  - `VISO_POS_M_NSE = 0.03 – 0.05`，`VISO_VEL_M_NSE = 0.05 – 0.08`，`EK3_VIS_VERR_MIN = 0.05`
  - `EK3_ACC_P_NSE = 0.35`（低震时机身）；若存在难以消除的 12–16 m/s² 固有机械震动，可调至 `0.55 – 0.65`
- **姿态环参考（以 2–3 kg 级四旋翼为例，不同轴距需按惯量缩放）**：
  - `ATC_ANG_RLL_P = 5.5`，`ATC_ANG_PIT_P = 5.5`，`ATC_ANG_YAW_P = 5.5`
  - `ATC_RAT_RLL_P/I/D` 与 `ATC_RAT_PIT_P/I/D`：由 AutoTune 或日志实测逐步收紧，确保 `Err_rms < 0.7°` 且 `D_rms < 0.012`
  - `ATC_RAT_YAW_P = 0.25 – 0.32`，`ATC_RAT_YAW_I = 0.025 – 0.032`
- **位置环参考（4.7 命名）**：
  - `PSC_NE_POS_P = 1.2 – 1.5`
  - `PSC_NE_VEL_P = 2.5 – 2.8`，`PSC_NE_VEL_I = 1.2 – 1.4`，`PSC_NE_VEL_D = 0.18 – 0.22`
- **室内丝滑 Loiter 手感（4.7 SI 单位）**：
  - `LOIT_SPEED_MS = 1.5`，`LOIT_ANG_MAX = 8.0`
  - `LOIT_ACC_MAX_M = 1.5`，`LOIT_BRK_DELAY = 0.0`
  - `LOIT_BRK_ACC_M = 1.5`，`LOIT_BRK_JRK_M = 3.0`，`LOIT_OPTIONS = 0`

### 场景 B：室外 GPS 常规四旋翼（Loiter / Auto / RTL）

- **EKF3 融合源**：
  - `EK3_SRC1_POSXY = 3` (GPS)，`EK3_SRC1_VELXY = 3` (GPS)，`EK3_SRC1_POSZ = 1` (Baro)，`EK3_SRC1_YAW = 1` (Compass) 或 `3` (双天线 GPS+Compass)
  - 务必先完成罗盘校准（含油门干扰 `CompassMot` 或检查 `XKF4.SM` 是否随油门漂移）
- **滤波与姿态**：
  - 优先开启 `INS_HNTCH_ENABLE = 1`（有电调遥测用 `MODE = 3`，否则用 `MODE = 1` 并对齐 `INS_HNTCH_REF = CTUN.ThH`）
  - 室外空旷场地强烈建议先在稳定滤波下跑一次 **AutoTune**（Roll → Pitch → Yaw），再用 `diagnose_bin.py` 复核 `D_rms` 与电机温度
- **位置环与 Loiter（4.7 SI 单位参考）**：
  - `PSC_NE_POS_P = 1.0`，`PSC_NE_VEL_P = 2.0 – 2.5`，`PSC_NE_VEL_I = 1.0 – 1.2`，`PSC_NE_VEL_D = 0.20 – 0.30`
  - `LOIT_SPEED_MS = 5.0 – 8.0`，`LOIT_ANG_MAX = 20 – 30`（保持 `drag_ratio` 在 `0.6 – 1.5`）
  - `LOIT_BRK_DELAY = 0.15 – 0.25`，`LOIT_BRK_ACC_M = 2.5 – 4.0`，`LOIT_BRK_JRK_M = 5.0`
- **安全必查**：
  - 确认 `FS_THR_ENABLE != 0`、`FS_GCS_ENABLE`、`FENCE_ENABLE`、`RTL_ALT`（高度足够越障）以及 `BATT_LOW_VOLT` / `BATT_CRT_VOLT`。

---

## 4. 关键日志消息类型速查（扩展自定义分析用）

| 消息名 | 内容 | 典型用途 |
| :--- | :--- | :--- |
| `PARM` | 完整参数快照 | 核对参数与对比前后两次日志变更 |
| `MODE` / `ERR` / `EV` / `MSG` | 模式切换、错误子系统、事件、文本告警 | 查 Failsafe、PreArm、固件版本 |
| `RCOU` / `RCIN` / `CTUN` | 电机输出、遥控输入、悬停油门 `ThO/ThH` | 电机均衡/饱和、推杆周期、陷波参考油门 |
| `VIBE` / `ISBH`+`ISBD` / `IMU` | 三轴震动与削顶、高频 Batch 采样 | 多 IMU 选型、FFT 测桨叶基频调陷波 |
| `ATT` / `PIDR` / `PIDP` / `PIDY` | 期望/实际姿态角与角速度环 P/I/D 分量 | 姿态刚性、D 项噪声、内外环震荡 FFT 区分 |
| `PSCN` / `PSCE` / `PSCD` | 位置/速度/加速度期望与实际值（NED） | 稳态悬停、定高、松杆滑行与回弹 |
| `VISP` / `VISV` / `GPS` / `RFND` | 外部位置/速度、GPS、激光测距 | 传感器帧率、卡顿、`VISO_DELAY_MS` 延迟标定、测距健康 |
| `XKF1` / `XKF2` / `XKF3` / `XKF4` | EKF3 状态、加计偏置、原始创新、归一化创新比率 | 判断融合健康、加计漂移与传感器信任权重 |
| `BAT` / `MAG` | 电压/电流/电量、磁罗盘 | 压降评估、油门磁干扰排查 |
