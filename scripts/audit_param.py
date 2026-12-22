#!/usr/bin/env python3
"""
ArduPilot Quadcopter .param / .parm Configuration Auditor & Diff Tool.

Zero-dependency parser that decodes:
- Flight modes (FLTMODE_CH + FLTMODE1..6)
- Auxiliary RC switch mappings (RC*_OPTION)
- Servo / motor channel layout (SERVO*_FUNCTION)
- Failsafe, Battery, Fence, Arming safety checks
- ArduCopter 4.5/4.6 vs 4.7 parameter naming & SI unit consistency
- Filter / Notch / EKF3 / ExternalNav / Attitude / Position / Loiter sanity checks
- Diff against a reference .param file

Usage:
    python audit_param.py quad.param
    python audit_param.py quad.param --preflight
    python audit_param.py quad.param --diff ref.param
"""

import argparse
import math
import re
import sys

if hasattr(sys.stdout, "reconfigure"):
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

COPTER_MODES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED",
    5: "LOITER", 6: "RTL", 7: "CIRCLE", 9: "LAND", 11: "DRIFT",
    13: "SPORT", 14: "FLIP", 15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE",
    18: "THROW", 19: "AVOID_ADSB", 20: "GUIDED_NOGPS", 21: "SMART_RTL",
    22: "FLOWHOLD", 23: "FOLLOW", 24: "ZIGZAG", 25: "SYSTEMID",
    26: "AUTOROTATE", 27: "AUTO_RTL", 28: "TURTLE",
}

RC_OPTIONS = {
    0: "Do Nothing", 2: "Flip", 3: "Simple Mode", 4: "RTL", 5: "Save Trim",
    7: "Save WP", 9: "Camera Trigger", 10: "RangeFinder", 11: "Fence",
    13: "Super Simple", 14: "Acro Trainer", 15: "Sprayer", 16: "Auto",
    17: "AutoTune", 18: "Land", 19: "Gripper", 21: "Parachute Enable",
    22: "Parachute Release", 23: "Parachute 3pos", 24: "Auto Mission Reset",
    25: "AttCon Feed Forward", 26: "AttCon Accel Limits", 27: "Retract Mount",
    28: "Relay1 On/Off", 29: "Landing Gear", 30: "Lost Copter Sound",
    31: "Motor Emergency Stop", 32: "Motor Interlock", 33: "Brake",
    34: "Relay2", 39: "PrecLoiter", 40: "Proximity Avoidance", 41: "ArmDisarm (4.2+)",
    42: "SmartRTL", 46: "RC Override Enable", 52: "Acro", 55: "Guided",
    56: "Loiter", 57: "Follow", 58: "Clear Waypoints", 60: "ZigZag",
    62: "Compass Learn", 65: "GPS Disable", 76: "Standby Mode",
    80: "VisOdom Align", 81: "Disarm", 90: "EKF Pos Source (1/2/3)",
    102: "Object Avoidance", 153: "ArmDisarm (airmode)", 154: "ArmDisarm (multirotor)",
    158: "OptFlow Calibration", 163: "Mount Lock", 166: "Kill IMU1", 167: "Kill IMU2",
}

SERVO_FUNCS = {
    0: "Disabled", 1: "RCPassThru", 33: "Motor1", 34: "Motor2", 35: "Motor3",
    36: "Motor4", 37: "Motor5", 38: "Motor6", 39: "Motor7", 40: "Motor8",
    6: "Mount1 Pan", 7: "Mount1 Tilt", 8: "Mount1 Roll",
    **{50 + i: f"RCIN{i}" for i in range(1, 17)},
}

EK3_POSXY_SRC = {0: "None", 3: "GPS", 4: "Beacon", 6: "ExternalNav"}
EK3_VELXY_SRC = {0: "None", 3: "GPS", 4: "Beacon", 5: "OpticalFlow", 6: "ExternalNav", 7: "WheelEncoder"}
EK3_POSZ_SRC = {0: "None", 1: "Baro", 2: "RangeFinder", 3: "GPS", 4: "Beacon", 6: "ExternalNav"}
EK3_YAW_SRC = {0: "None", 1: "Compass", 2: "GPS", 3: "GPS+CompassFallback", 6: "ExternalNav", 8: "GSF"}


def load_param(path):
    params = {}
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#") or s.startswith("//"):
                continue
            parts = re.split(r"[\s,]+", s)
            if len(parts) >= 2:
                try:
                    params[parts[0]] = float(parts[1])
                except ValueError:
                    pass
    return params


def get_compat(p, pairs):
    for nm, sc in pairs:
        if nm in p:
            return p[nm] * sc, nm
    return None, None


def audit(p, title):
    findings = []

    def flag(sev, mod, msg):
        findings.append((sev, mod, msg))

    print(f"================ ARDUPILOT PARAM AUDIT: {title} ({len(p)} params) ================")

    # Detect firmware generation (4.7+ SI naming vs 4.5/4.6 legacy naming)
    is_47 = ("PSC_NE_VEL_P" in p) or ("LOIT_SPEED_MS" in p)
    print(f"Param Schema : {'ArduCopter 4.7+ (SI: PSC_NE/D, LOIT_*_MS)' if is_47 else 'ArduCopter 4.5/4.6 (PSC_POSXY/VELXY, LOIT_SPEED cm/s)'}")

    # 1. Flight modes & RC channels
    print("\n=== 1. RC CHANNELS & FLIGHT MODES ===")
    fm_ch = int(round(p.get("FLTMODE_CH", 5)))
    print(f"  Mode Switch  : CH{fm_ch}")
    modes_str = []
    for k in range(1, 7):
        v = p.get(f"FLTMODE{k}")
        if v is not None:
            iv = int(round(v))
            modes_str.append(f"Pos{k}={COPTER_MODES.get(iv, iv)}({iv})")
    print("  Flight Modes : " + " | ".join(modes_str))

    rc_mapped = []
    for ch in range(1, 17):
        opt = p.get(f"RC{ch}_OPTION")
        if opt is not None and int(round(opt)) != 0:
            io = int(round(opt))
            rc_mapped.append(f"CH{ch}: {RC_OPTIONS.get(io, f'Option_{io}')} ({io})")
    print("  Aux Switches : " + (", ".join(rc_mapped) if rc_mapped else "(none configured)"))

    # 2. Motor & Servo Outputs
    print("\n=== 2. SERVO / MOTOR OUTPUTS ===")
    motors = []
    others = []
    for ch in range(1, 17):
        fn = p.get(f"SERVO{ch}_FUNCTION")
        if fn is not None and int(round(fn)) != 0:
            ifn = int(round(fn))
            label = SERVO_FUNCS.get(ifn, f"Func_{ifn}")
            if 33 <= ifn <= 40:
                motors.append(f"OUT{ch}={label}")
            else:
                others.append(f"OUT{ch}={label}({ifn})")
    print("  Motors       : " + (", ".join(motors) if motors else "(NONE!)"))
    frame_expected = {1: ("Quad", 4), 2: ("Hexa", 6), 3: ("Octa", 8), 4: ("OctaQuad", 8), 5: ("Y6", 6), 7: ("Tri", 3), 12: ("DodecaHexa", 12)}
    fc = int(round(p.get("FRAME_CLASS", 1)))
    fc_label, exp_m = frame_expected.get(fc, (f"Class_{fc}", 4))
    if len(motors) != exp_m:
        flag("WARN", "MOTORS", f"Detected {len(motors)} motor outputs ({motors}); expected {exp_m} for {fc_label} (FRAME_CLASS={fc}).")
    if others:
        print("  Other Servos : " + ", ".join(others))
    print(f"  Frame / PWM  : CLASS={p.get('FRAME_CLASS')}, TYPE={p.get('FRAME_TYPE')}, MOT_PWM_TYPE={p.get('MOT_PWM_TYPE')}, THST_HOVER={p.get('MOT_THST_HOVER')}, EXPO={p.get('MOT_THST_EXPO')}")

    # 3. Safety / Failsafe / Battery / Fence
    print("\n=== 3. SAFETY / FAILSAFE / BATTERY ===")
    for k in ("ARMING_CHECK", "FS_THR_ENABLE", "FS_GCS_ENABLE", "FS_EKF_ACTION", "FS_EKF_THRESH", "FS_VIBE_ENABLE", "FS_CRASH_CHECK", "FENCE_ENABLE", "FENCE_ACTION"):
        if k in p:
            print(f"  {k:18s} = {p[k]}")
    if p.get("ARMING_CHECK", 1) == 0:
        flag("CRITICAL", "SAFETY", "ARMING_CHECK=0 disables all pre-arm safety checks!")
    if p.get("FS_THR_ENABLE", 0) == 0:
        flag("WARN", "SAFETY", "FS_THR_ENABLE=0: no RC loss failsafe configured.")
    if p.get("BATT_LOW_MAH", 0) > 0 or p.get("BATT_CRT_MAH", 0) > 0:
        flag("SUGGEST", "BATTERY", f"mAh failsafe enabled (LOW={p.get('BATT_LOW_MAH')}, CRT={p.get('BATT_CRT_MAH')}); ensure current sensor is calibrated or set 0 if using voltage-only failsafe.")
    if "BATT_FS_LOW_ACT" in p and "BATT_FS_CRT_ACT" in p and p.get("BATT_FS_LOW_ACT", 0) == 0 and p.get("BATT_FS_CRT_ACT", 0) == 0:
        flag("WARN", "SAFETY", "Battery failsafe actions are both disabled (BATT_FS_LOW_ACT=0, BATT_FS_CRT_ACT=0); configure Land/RTL.")
    if "MOT_BAT_VOLT_MAX" in p and p.get("MOT_BAT_VOLT_MAX", 0) == 0:
        flag("SUGGEST", "POWER", "MOT_BAT_VOLT_MAX=0 disables battery voltage thrust compensation; set pack max/min voltage for stable hover.")
    print(f"  Battery FS   : LOW_V={p.get('BATT_LOW_VOLT')}V (act={p.get('BATT_FS_LOW_ACT')}), CRT_V={p.get('BATT_CRT_VOLT')}V (act={p.get('BATT_FS_CRT_ACT')}), LOW_MAH={p.get('BATT_LOW_MAH')}, CRT_MAH={p.get('BATT_CRT_MAH')}")

    # 4. EKF3 & Sensors
    print("\n=== 4. EKF3 & NAVIGATION SOURCES ===")
    px = int(round(p.get("EK3_SRC1_POSXY", -1)))
    vx = int(round(p.get("EK3_SRC1_VELXY", -1)))
    pz = int(round(p.get("EK3_SRC1_POSZ", -1)))
    yw = int(round(p.get("EK3_SRC1_YAW", -1)))
    print(f"  EK3_SRC1     : POSXY={EK3_POSXY_SRC.get(px, px)}({px}), VELXY={EK3_VELXY_SRC.get(vx, vx)}({vx}), POSZ={EK3_POSZ_SRC.get(pz, pz)}({pz}), YAW={EK3_YAW_SRC.get(yw, yw)}({yw})")
    print(f"  EK3 Core/Nse : PRIMARY={p.get('EK3_PRIMARY')}, IMU_MASK={p.get('EK3_IMU_MASK')}, ACC_P_NSE={p.get('EK3_ACC_P_NSE')}, GYR_P_NSE={p.get('EK3_GYR_P_NSE')}")
    if px == 6 or vx == 6:
        print(f"  ExternalNav  : VISO_TYPE={p.get('VISO_TYPE')}, DELAY_MS={p.get('VISO_DELAY_MS')}, POS_M_NSE={p.get('VISO_POS_M_NSE')}, VEL_M_NSE={p.get('VISO_VEL_M_NSE')}, YAW_M_NSE={p.get('VISO_YAW_M_NSE')}")
        if p.get("VISO_TYPE", 0) == 0:
            flag("CRITICAL", "EXTNAV", "EK3_SRC1 uses ExternalNav (6) but VISO_TYPE=0!")
        if p.get("GPS1_TYPE", p.get("GPS_TYPE", 0)) != 0 and px == 6:
            flag("SUGGEST", "EXTNAV", "ExternalNav active while GPS_TYPE != 0; verify indoor pre-arm / EKF fallback behavior.")
    if p.get("RNGFND1_TYPE", 0) > 0 and pz == 1 and p.get("EK3_RNG_USE_HGT", -1) <= 0:
        flag("SUGGEST", "ALTITUDE", "RangeFinder is configured (RNGFND1_TYPE>0) but unused for altitude (EK3_SRC1_POSZ=1 Baro, EK3_RNG_USE_HGT<=0); consider POSZ=2 (indoor) or EK3_RNG_USE_HGT=70.")
    if yw in (1, 3):
        for idx_c, use_k, ofs_ks in (
            (1, "COMPASS_USE", ("COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z")),
            (2, "COMPASS_USE2", ("COMPASS_OFS2_X", "COMPASS_OFS2_Y", "COMPASS_OFS2_Z")),
            (3, "COMPASS_USE3", ("COMPASS_OFS3_X", "COMPASS_OFS3_Y", "COMPASS_OFS3_Z")),
        ):
            if p.get(use_k, 0) >= 1 and all(k in p for k in ofs_ks):
                vals = [p[k] for k in ofs_ks]
                if max(abs(v) for v in vals) > 600.0:
                    flag("WARN", "COMPASS", f"Compass{idx_c} hard-iron offsets excessive ({vals[0]:.0f}, {vals[1]:.0f}, {vals[2]:.0f}; limit ±600) -> recalibrate outdoors before GPS/Loiter flight!")
        unused_ext = [i for i in (2, 3) if p.get(f"COMPASS_EXTERN{i}", 0) == 1 and p.get(f"COMPASS_USE{i}", 0) == 0]
        if unused_ext and p.get("COMPASS_USE", 0) >= 1 and p.get("COMPASS_EXTERNAL", 0) != 1:
            flag("SUGGEST", "COMPASS", f"External compass {unused_ext} detected but disabled while internal compass is primary -> consider enabling external compass.")

    # 5. Filters & Harmonic Notch
    print("\n=== 5. FILTERS & HARMONIC NOTCH ===")
    for k in ("INS_GYRO_FILTER", "INS_ACCEL_FILTER", "INS_HNTCH_ENABLE", "INS_HNTCH_MODE", "INS_HNTCH_FREQ", "INS_HNTCH_BW", "INS_HNTCH_REF", "INS_HNTCH_HMNCS", "INS_HNTCH_OPTS"):
        if k in p:
            print(f"  {k:18s} = {p[k]}")
    if p.get("INS_HNTCH_ENABLE", 0) == 0:
        flag("SUGGEST", "FILTER", "INS_HNTCH_ENABLE=0: harmonic notch disabled; enabling it greatly reduces gyro noise & D-term motor heat.")
    elif p.get("INS_HNTCH_MODE", 0) == 1 and "MOT_THST_HOVER" in p and "INS_HNTCH_REF" in p:
        if abs(p["MOT_THST_HOVER"] - p["INS_HNTCH_REF"]) > 0.05:
            flag("WARN", "FILTER", f"INS_HNTCH_REF={p['INS_HNTCH_REF']:.3f} differs from MOT_THST_HOVER={p['MOT_THST_HOVER']:.3f} by >0.05.")

    # 6. Attitude, Position, Loiter
    print("\n=== 6. ATTITUDE / POSITION / LOITER ===")
    print(f"  ATC Roll     : ANG_P={p.get('ATC_ANG_RLL_P')}, RAT P={p.get('ATC_RAT_RLL_P')} I={p.get('ATC_RAT_RLL_I')} D={p.get('ATC_RAT_RLL_D')} FLTD={p.get('ATC_RAT_RLL_FLTD')}")
    print(f"  ATC Pitch    : ANG_P={p.get('ATC_ANG_PIT_P')}, RAT P={p.get('ATC_RAT_PIT_P')} I={p.get('ATC_RAT_PIT_I')} D={p.get('ATC_RAT_PIT_D')} FLTD={p.get('ATC_RAT_PIT_FLTD')}")
    print(f"  ATC Yaw      : ANG_P={p.get('ATC_ANG_YAW_P')}, RAT P={p.get('ATC_RAT_YAW_P')} I={p.get('ATC_RAT_YAW_I')} FLTE={p.get('ATC_RAT_YAW_FLTE')}")

    pos_p, pos_nm = get_compat(p, [("PSC_NE_POS_P", 1.0), ("PSC_POSXY_P", 1.0)])
    vel_p, vel_nm = get_compat(p, [("PSC_NE_VEL_P", 1.0), ("PSC_VELXY_P", 1.0)])
    vel_i, _ = get_compat(p, [("PSC_NE_VEL_I", 1.0), ("PSC_VELXY_I", 1.0)])
    vel_d, _ = get_compat(p, [("PSC_NE_VEL_D", 1.0), ("PSC_VELXY_D", 1.0)])
    alt_p, _ = get_compat(p, [("PSC_D_POS_P", 1.0), ("PSC_POSZ_P", 1.0)])
    alt_vp, _ = get_compat(p, [("PSC_D_VEL_P", 1.0), ("PSC_VELZ_P", 1.0)])
    print(f"  PSC Horiz    : POS_P({pos_nm})={pos_p}, VEL P({vel_nm})={vel_p} I={vel_i} D={vel_d}")
    print(f"  PSC Vert     : POS_P={alt_p}, VEL_P={alt_vp}")

    if vel_p is not None and p.get("ATC_ANG_PIT_P") is not None:
        if vel_p > 3.5 and p["ATC_ANG_PIT_P"] <= 5.0:
            flag("WARN", "CASCADE", f"High velocity P ({vel_p}) with soft attitude ANG_P ({p['ATC_ANG_PIT_P']}) risks 0.7-1.2 Hz outer-loop wobble!")

    l_spd, l_spd_nm = get_compat(p, [("LOIT_SPEED_MS", 1.0), ("LOIT_SPEED", 0.01)])
    l_acc, _ = get_compat(p, [("LOIT_ACC_MAX_M", 1.0), ("LOIT_ACC_MAX", 0.01)])
    l_ang = p.get("LOIT_ANG_MAX")
    l_bdel = p.get("LOIT_BRK_DELAY")
    l_bacc, _ = get_compat(p, [("LOIT_BRK_ACC_M", 1.0), ("LOIT_BRK_ACCEL", 0.01)])
    l_bjrk, _ = get_compat(p, [("LOIT_BRK_JRK_M", 1.0), ("LOIT_BRK_JERK", 0.01)])
    print(f"  Loiter (SI)  : speed({l_spd_nm})={l_spd} m/s, ang_max={l_ang} deg, acc={l_acc} m/s2, brk_delay={l_bdel} s, brk_acc={l_bacc} m/s2, brk_jrk={l_bjrk} m/s3, opt={p.get('LOIT_OPTIONS')}")
    if l_spd and l_ang and l_spd > 0:
        dr = (9.81 * math.tan(math.radians(l_ang))) / l_spd
        if dr > 3.5:
            flag("WARN", "LOITER", f"Loiter drag ratio = {dr:.2f} (>3.5: ang_max={l_ang} deg vs speed={l_spd} m/s) -> heavy stick & release bounce-back risk.")
    if l_bdel is not None and l_bdel >= 0.5:
        flag("SUGGEST", "LOITER", f"LOIT_BRK_DELAY={l_bdel}s delays braking on stick release; 0.0-0.15s gives crisper stop.")

    print("\n=== 7. AUDIT FINDINGS ===")
    if not findings:
        print("  [OK] No static configuration anomalies detected.")
    else:
        for sev, mod, msg in findings:
            print(f"  [{sev:8s}] ({mod}) {msg}")


def preflight_check(p, title):
    """Run structured pre-flight Go/No-Go checklist on a .param file. Returns (verdict, blockers, cautions, passes)."""
    blockers = []
    cautions = []
    passes = []

    def check(ok, cat, pass_msg, fail_msg, blocker=False):
        if ok:
            passes.append((cat, pass_msg))
        elif blocker:
            blockers.append((cat, fail_msg))
        else:
            cautions.append((cat, fail_msg))

    # 1. Motor count vs FRAME_CLASS
    frame_expected = {1: ("Quad", 4), 2: ("Hexa", 6), 3: ("Octa", 8), 4: ("OctaQuad", 8), 5: ("Y6", 6), 7: ("Tri", 3), 12: ("DodecaHexa", 12)}
    fc = int(round(p.get("FRAME_CLASS", 1)))
    fc_label, exp_m = frame_expected.get(fc, (f"Class_{fc}", 4))
    motors = [f"OUT{ch}" for ch in range(1, 17) if 33 <= int(round(p.get(f"SERVO{ch}_FUNCTION", 0))) <= 40]
    check(
        len(motors) == exp_m, "MOTORS",
        f"{fc_label} motor layout OK ({len(motors)}/{exp_m}: {', '.join(motors)})",
        f"Motor count mismatch: detected {len(motors)} ({motors}), expected {exp_m} for {fc_label} (FRAME_CLASS={fc})",
        blocker=True,
    )

    # 2. Arming & Radio / Battery Failsafe
    check(
        p.get("ARMING_CHECK", 1) != 0, "SAFETY",
        f"ARMING_CHECK enabled ({int(round(p.get('ARMING_CHECK', 1)))})",
        "ARMING_CHECK=0 disables all pre-arm safety checks!",
        blocker=True,
    )
    check(
        p.get("FS_THR_ENABLE", 1) != 0, "SAFETY",
        f"Radio throttle failsafe enabled (FS_THR_ENABLE={int(round(p.get('FS_THR_ENABLE', 1)))})",
        "FS_THR_ENABLE=0: RC loss failsafe is disabled",
        blocker=False,
    )
    if "BATT_FS_LOW_ACT" in p or "BATT_FS_CRT_ACT" in p:
        has_bfs = (p.get("BATT_FS_LOW_ACT", 0) != 0) or (p.get("BATT_FS_CRT_ACT", 0) != 0)
        check(
            has_bfs, "BATTERY",
            f"Battery failsafe active (LOW_ACT={p.get('BATT_FS_LOW_ACT')}, CRT_ACT={p.get('BATT_FS_CRT_ACT')})",
            "Both BATT_FS_LOW_ACT=0 and BATT_FS_CRT_ACT=0: no low-battery protection!",
            blocker=False,
        )
    if "MOT_BAT_VOLT_MAX" in p:
        check(
            p.get("MOT_BAT_VOLT_MAX", 0) > 0, "POWER",
            f"Battery voltage thrust compensation enabled ({p.get('MOT_BAT_VOLT_MIN')}V..{p.get('MOT_BAT_VOLT_MAX')}V)",
            "MOT_BAT_VOLT_MAX=0: voltage thrust compensation disabled",
            blocker=False,
        )

    # 3. Navigation & Compass Heading Safety (Flyaway Prevention)
    px = int(round(p.get("EK3_SRC1_POSXY", 3)))
    vx = int(round(p.get("EK3_SRC1_VELXY", 3)))
    pz = int(round(p.get("EK3_SRC1_POSZ", 1)))
    yw = int(round(p.get("EK3_SRC1_YAW", 1)))
    if px == 6 or vx == 6:
        check(
            p.get("VISO_TYPE", 0) != 0, "EXTNAV",
            f"ExternalNav configured (VISO_TYPE={p.get('VISO_TYPE')}, DELAY={p.get('VISO_DELAY_MS')}ms)",
            "EK3_SRC1 uses ExternalNav (6) but VISO_TYPE=0!",
            blocker=True,
        )
    if pz == 2:
        check(
            p.get("RNGFND1_TYPE", 0) != 0, "ALTITUDE",
            f"RangeFinder altitude source active (RNGFND1_TYPE={p.get('RNGFND1_TYPE')})",
            "EK3_SRC1_POSZ=2 (RangeFinder) but RNGFND1_TYPE=0!",
            blocker=True,
        )
    elif p.get("RNGFND1_TYPE", 0) > 0 and pz == 1 and p.get("EK3_RNG_USE_HGT", -1) <= 0:
        cautions.append(("ALTITUDE", "RangeFinder installed (RNGFND1_TYPE>0) but unused (POSZ=1 Baro, EK3_RNG_USE_HGT<=0)"))

    if yw in (1, 3):
        bad_ofs = []
        for idx_c, use_k, ofs_ks in (
            (1, "COMPASS_USE", ("COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z")),
            (2, "COMPASS_USE2", ("COMPASS_OFS2_X", "COMPASS_OFS2_Y", "COMPASS_OFS2_Z")),
            (3, "COMPASS_USE3", ("COMPASS_OFS3_X", "COMPASS_OFS3_Y", "COMPASS_OFS3_Z")),
        ):
            if p.get(use_k, 0) >= 1 and all(k in p for k in ofs_ks):
                vals = [p[k] for k in ofs_ks]
                if max(abs(v) for v in vals) > 600.0:
                    bad_ofs.append(f"Compass{idx_c}=({vals[0]:.0f},{vals[1]:.0f},{vals[2]:.0f})")
        check(
            not bad_ofs, "COMPASS",
            "Active compass hard-iron offsets within ±600",
            f"Excessive compass offsets ({', '.join(bad_ofs)}; >±600) -> severe toilet-bowl/flyaway risk in GPS/Loiter! Recalibrate outdoors.",
            blocker=True,
        )
        unused_ext = [i for i in (2, 3) if p.get(f"COMPASS_EXTERN{i}", 0) == 1 and p.get(f"COMPASS_USE{i}", 0) == 0]
        if unused_ext and p.get("COMPASS_USE", 0) >= 1 and p.get("COMPASS_EXTERNAL", 0) != 1:
            cautions.append(("COMPASS", f"External compass {unused_ext} detected but disabled while internal compass is primary"))
        if p.get("COMPASS_ORIENT", 0) != 0 and p.get("COMPASS_USE", 0) >= 1:
            cautions.append(("COMPASS", f"COMPASS_ORIENT={int(round(p['COMPASS_ORIENT']))} (non-zero rotation): verify GCS heading reads 0 deg when nose points true North"))

    if p.get("PLND_ENABLED", 0) >= 1:
        cautions.append(("PRECLAND", "PLND_ENABLED=1: disable unless intentionally testing precision landing (can hijack emergency LAND)"))

    # 4. Harmonic Notch Sanity
    if p.get("INS_HNTCH_ENABLE", 0) >= 1 and p.get("INS_HNTCH_MODE", 0) == 1:
        href = p.get("INS_HNTCH_REF", 0.0)
        thh = p.get("MOT_THST_HOVER")
        check(
            href > 0.0, "NOTCH",
            f"Throttle-based harmonic notch REF={href:.3f} (>0)",
            "INS_HNTCH_MODE=1 (Throttle) but INS_HNTCH_REF=0 -> dynamic notch tracking is disabled!",
            blocker=True,
        )
        if href > 0.0 and thh is not None and abs(href - thh) > 0.05:
            cautions.append(("NOTCH", f"INS_HNTCH_REF={href:.3f} differs from MOT_THST_HOVER={thh:.3f} by >0.05"))

    # 5. Loiter Feel & Cascade Sanity
    l_spd, _ = get_compat(p, [("LOIT_SPEED_MS", 1.0), ("LOIT_SPEED", 0.01)])
    l_ang = p.get("LOIT_ANG_MAX")
    if l_spd and l_ang and l_spd > 0:
        dr = (9.81 * math.tan(math.radians(l_ang))) / l_spd
        if dr > 3.5:
            cautions.append(("LOITER", f"High Loiter drag ratio ({dr:.2f} > 3.5) -> sluggish feel & bounce-back risk"))

    verdict = "NO-GO" if blockers else ("CAUTION" if cautions else "GO")
    print(f"\n================ PRE-FLIGHT CHECKLIST: {title} ================")
    for cat, msg in passes:
        print(f"  [PASS   ] ({cat:8s}) {msg}")
    for cat, msg in cautions:
        print(f"  [CAUTION] ({cat:8s}) {msg}")
    for cat, msg in blockers:
        print(f"  [BLOCKER] ({cat:8s}) {msg}")
    print(f"\n>>> PRE-FLIGHT VERDICT: [{verdict}] (blockers={len(blockers)}, cautions={len(cautions)}, passed={len(passes)}) <<<")
    return verdict, blockers, cautions, passes


def main():
    ap = argparse.ArgumentParser(description="ArduPilot .param Auditor, Pre-Flight Checker & Diff Tool")
    ap.add_argument("param_file", help="Path to .param / .parm file")
    ap.add_argument("--diff", help="Optional reference .param file to compare against")
    ap.add_argument("--preflight", action="store_true", help="Run Go/No-Go pre-flight checklist (exits 2 on NO-GO)")
    args = ap.parse_args()

    p = load_param(args.param_file)
    audit(p, args.param_file)

    if args.diff:
        ref = load_param(args.diff)
        print(f"\n================ DIFF vs REF ({args.diff} -> {args.param_file}) ================")
        n = 0
        for k in sorted(set(ref) | set(p)):
            if ref.get(k) != p.get(k) and not k.startswith(("STAT_", "INS_GYR", "INS_ACC", "COMPASS_OFS", "BARO1_GND", "BARO2_GND")):
                print(f"  {k:26s}: {ref.get(k)} -> {p.get(k)}")
                n += 1
        print(f"  Total non-calibration diffs: {n}")

    if args.preflight:
        verdict, _, _, _ = preflight_check(p, args.param_file)
        if verdict == "NO-GO":
            sys.exit(2)


if __name__ == "__main__":
    main()
