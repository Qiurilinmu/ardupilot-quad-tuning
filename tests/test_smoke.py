#!/usr/bin/env python3
"""
Zero-dependency smoke & regression test suite for ardupilot-quad-tuning.

Generates synthetic ArduPilot DataFlash (.bin) and (.param) fixtures in a
temporary directory (no real private flight logs needed) and verifies:
  1. SKILL.md frontmatter & relative references integrity
  2. Python syntax compilation of all scripts
  3. diagnose_bin.py: motor auto-detection, Batch FFT peak accuracy,
     VISV delay scan accuracy, outer-loop wobble detection, Loiter drag_ratio,
     and two-log --compare parameter diff
  4. audit_param.py: ArduCopter 4.6 (cm/s) vs 4.7+ (m/s) detection, RC/mode
     decoding, safety checks, and --diff output
"""

import math
import os
import py_compile
import re
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS_DIR = os.path.join(ROOT, "scripts")
sys.path.insert(0, SCRIPTS_DIR)

import diagnose_bin  # noqa: E402
import audit_param   # noqa: E402


# ---------- Minimal synthetic ArduPilot DataFlash (.bin) writer ----------

FMT_SIZES = {
    "b": ("b", 1), "B": ("B", 1), "h": ("h", 2), "H": ("H", 2),
    "i": ("i", 4), "I": ("I", 4), "f": ("f", 4), "d": ("d", 8),
    "n": ("4s", 4), "N": ("16s", 16), "Z": ("64s", 64),
    "c": ("h", 2), "C": ("H", 2), "e": ("i", 4), "E": ("I", 4),
    "L": ("i", 4), "M": ("B", 1), "q": ("q", 8), "Q": ("Q", 8),
    "a": ("32h", 64),
}


class BinWriter:
    def __init__(self):
        self.buf = bytearray()
        self.defs = {}
        self.next_id = 129

    def define(self, name, fmt, cols):
        mid = self.next_id
        self.next_id += 1
        sp = ["<"]
        for ch in fmt:
            sp.append(FMT_SIZES[ch][0])
        st = struct.Struct("".join(sp))
        flen = st.size + 3
        self.defs[name] = (mid, fmt, st)
        # FMT message (type 128, fixed 89 bytes)
        self.buf.extend(b"\xA3\x95\x80")
        self.buf.extend(struct.pack("<BB", mid, flen))
        self.buf.extend(name.encode("ascii").ljust(4, b"\x00")[:4])
        self.buf.extend(fmt.encode("ascii").ljust(16, b"\x00")[:16])
        self.buf.extend(cols.encode("ascii").ljust(64, b"\x00")[:64])

    def write(self, name, *vals):
        mid, fmt, st = self.defs[name]
        packed_vals = []
        for ch, v in zip(fmt, vals):
            if ch in ("n", "N", "Z"):
                sz = FMT_SIZES[ch][1]
                packed_vals.append(v.encode("ascii").ljust(sz, b"\x00")[:sz])
            elif ch == "a":
                packed_vals.extend(v)
            else:
                packed_vals.append(v)
        self.buf.extend(b"\xA3\x95")
        self.buf.append(mid)
        self.buf.extend(st.pack(*packed_vals))

    def save(self, path):
        with open(path, "wb") as f:
            f.write(self.buf)


def build_synthetic_bin(path, viso_delay_param=60.0, pitch_wobble_deg=1.1, loit_speed=0.5):
    w = BinWriter()
    w.define("PARM", "QZf", "TimeUS,Name,Value")
    w.define("MSG", "QZ", "TimeUS,Message")
    w.define("MODE", "QBB", "TimeUS,Mode,ModeNum")
    w.define("RCOU", "QHHHHHHHHHHHH", "TimeUS,C1,C2,C3,C4,C5,C6,C7,C8,C9,C10,C11,C12")
    w.define("RCIN", "QHHHH", "TimeUS,C1,C2,C3,C4")
    w.define("CTUN", "Qff", "TimeUS,ThO,ThH")
    w.define("VIBE", "QBfffI", "TimeUS,IMU,VibeX,VibeY,VibeZ,Clip")
    w.define("ATT", "Qcccccc", "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw")
    w.define("PIDR", "Qffffff", "TimeUS,Tar,Act,P,I,D,FF")
    w.define("PIDP", "Qffffff", "TimeUS,Tar,Act,P,I,D,FF")
    w.define("PIDY", "Qffffff", "TimeUS,Tar,Act,P,I,D,FF")
    w.define("PSCN", "Qfffff", "TimeUS,TPN,PN,TVN,VN,TAN")
    w.define("PSCE", "Qfffff", "TimeUS,TPE,PE,TVE,VE,TAE")
    w.define("PSCD", "Qffff", "TimeUS,TPD,PD,TVD,VD")
    w.define("VISP", "Qfff", "TimeUS,PX,PY,PZ")
    w.define("VISV", "Qfff", "TimeUS,VX,VY,VZ")
    w.define("XKF4", "QBffff", "TimeUS,C,SV,SP,SH,SM")
    w.define("RFND", "QfB", "TimeUS,Dist,Stat")
    w.define("ISBH", "QHBBHffQ", "TimeUS,N,type,instance,smp_cnt,smp_rate,mul,sample_us")
    w.define("ISBD", "QHHaaa", "TimeUS,N,seqno,x,y,z")

    w.write("MSG", 1000, "ArduCopter V4.7.0 (synthetic-test)")
    params = {
        "SERVO9_FUNCTION": 36.0, "SERVO10_FUNCTION": 33.0,
        "SERVO11_FUNCTION": 34.0, "SERVO12_FUNCTION": 35.0,
        "EK3_PRIMARY": 1.0, "EK3_ACC_P_NSE": 0.55,
        "EK3_SRC1_POSXY": 6.0, "EK3_SRC1_VELXY": 6.0,
        "EK3_SRC1_POSZ": 2.0, "EK3_SRC1_YAW": 6.0,
        "VISO_TYPE": 1.0, "VISO_DELAY_MS": viso_delay_param,
        "VISO_POS_M_NSE": 0.04, "VISO_VEL_M_NSE": 0.06,
        "INS_HNTCH_ENABLE": 1.0, "INS_HNTCH_MODE": 1.0,
        "INS_HNTCH_FREQ": 256.0, "INS_HNTCH_REF": 0.30,
        "MOT_THST_HOVER": 0.30, "FS_VIBE_ENABLE": 1.0,
        "LOIT_SPEED_MS": loit_speed, "LOIT_ANG_MAX": 15.0,
        "LOIT_ACC_MAX_M": 1.5, "LOIT_BRK_DELAY": 1.0,
        "LOIT_BRK_ACC_M": 2.0, "LOIT_BRK_JRK_M": 4.0,
        "LOIT_OPTIONS": 0.0,
    }
    for k, v in params.items():
        w.write("PARM", 1000, k, v)

    w.write("MODE", 1_000_000, 5, 5)  # LOITER

    # Simulate 20s airborne (t = 10.0s .. 30.0s) at 20 Hz
    true_delay_s = 0.040  # 40 ms true sensor delay
    for step in range(400):
        t = 10.0 + step * 0.05
        tus = int(t * 1e6)
        w.write("RCOU", tus, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1560, 1580, 1600, 1550)
        w.write("RCIN", tus, 1500, 1500, 1500, 1500)
        w.write("CTUN", tus, 0.30, 0.30)
        w.write("VIBE", tus, 0, 22.0, 9.0, 6.0, 0)
        w.write("VIBE", tus, 1, 11.0, 5.0, 3.0, 0)

        des_p = pitch_wobble_deg * math.sin(2 * math.pi * 0.90 * t)
        act_p = -0.3 + 0.85 * pitch_wobble_deg * math.sin(2 * math.pi * 0.90 * t - 0.3)
        w.write("ATT", tus, 0, 0, int(des_p * 100), int(act_p * 100), 0, 100)
        w.write("PIDR", tus, 0.05, 0.04, 0.005, 0.01, 0.004, 0.0)
        w.write("PIDP", tus, 0.08, 0.06, 0.006, 0.01, 0.004, 0.0)
        w.write("PIDY", tus, 0.10, 0.08, 0.02, 0.02, 0.0, 0.0)

        # Sinusoidal horizontal motion so VISV delay scan has strong signal
        vn_now = 0.6 * math.sin(2 * math.pi * 0.35 * t)
        ve_now = 0.5 * math.cos(2 * math.pi * 0.25 * t)
        vn_del = 0.6 * math.sin(2 * math.pi * 0.35 * (t - true_delay_s))
        ve_del = 0.5 * math.cos(2 * math.pi * 0.25 * (t - true_delay_s))
        w.write("PSCN", tus, 0.0, 0.01, vn_now, vn_now, 0.0)
        w.write("PSCE", tus, 0.0, 0.01, ve_now, ve_now, 0.0)
        w.write("PSCD", tus, -1.2, -1.21, 0.0, 0.0)
        w.write("VISP", tus, 0.01, 0.01, -1.2)
        w.write("VISV", tus, vn_del, ve_del, 0.0)
        w.write("XKF4", tus, 1, 0.08, 0.09, 0.02, 0.04)
        w.write("RFND", tus, 1.20, 4)

    # Inject synthetic Batch Sampler (ISBH + ISBD) with 256 Hz pure tone on X @ 1024 Hz
    fs = 1024.0
    mul = 100.0
    w.write("ISBH", 15_000_000, 1, 0, 0, 256, fs, mul, 15_000_000)
    for seq in range(8):
        xs = [int(round(mul * 1.5 * math.sin(2 * math.pi * 256.0 * (seq * 32 + k) / fs))) for k in range(32)]
        zs = [0] * 32
        w.write("ISBD", 15_000_000 + seq * 1000, 1, seq, xs, zs, zs)

    w.save(path)


class TestArduPilotQuadTuningSkill(unittest.TestCase):
    def test_skill_markdown_frontmatter_and_links(self):
        skill_md = os.path.join(ROOT, "SKILL.md")
        self.assertTrue(os.path.isfile(skill_md))
        with open(skill_md, "r", encoding="utf-8") as f:
            text = f.read()
        self.assertTrue(text.startswith("---\n"), "SKILL.md must begin with YAML frontmatter")
        fm = text.split("---", 2)[1]
        self.assertIn("name: ardupilot-quad-tuning", fm)
        self.assertIn("description:", fm)
        # Verify relative links to references/ or scripts/ resolve
        for rel in re.findall(r"\]\(\./([^)]+)\)", text):
            self.assertTrue(os.path.isfile(os.path.join(ROOT, rel)), f"Missing linked file: {rel}")

    def test_scripts_compile_cleanly(self):
        for name in ("diagnose_bin.py", "audit_param.py"):
            py_compile.compile(os.path.join(SCRIPTS_DIR, name), doraise=True)

    def test_diagnose_bin_synthetic_metrics_and_compare(self):
        with tempfile.TemporaryDirectory() as td:
            b1 = os.path.join(td, "before.bin")
            b2 = os.path.join(td, "after.bin")
            build_synthetic_bin(b1, viso_delay_param=60.0, pitch_wobble_deg=1.1, loit_speed=0.5)
            build_synthetic_bin(b2, viso_delay_param=40.0, pitch_wobble_deg=0.2, loit_speed=1.5)

            rep1 = diagnose_bin.diagnose(b1)
            self.assertEqual(rep1["motor_channels"], ["C10", "C11", "C12", "C9"])
            self.assertEqual(rep1["errors"]["airborne"], 0)
            self.assertEqual(rep1["extnav"]["optimal_shift_ms"], 40)
            self.assertAlmostEqual(rep1["extnav"]["hz"], 20.0, delta=0.5)

            # Batch FFT should detect injected 256 Hz peak
            peaks = rep1["batch_fft"]["ACCEL_IMU0"]["X"]["peaks"]
            self.assertTrue(any(abs(fr - 256.0) <= 8.0 for fr, _ in peaks), f"Unexpected peaks: {peaks}")

            # Automated findings should flag EXTNAV delay, WOBBLE, and LOITER drag_ratio
            mods = {f["module"] for f in rep1["findings"]}
            self.assertIn("EXTNAV", mods)
            self.assertIn("WOBBLE", mods)
            self.assertIn("LOITER", mods)

            # CLI --compare smoke test (both PARAM DIFF and METRIC A/B COMPARISON)
            proc = subprocess.run(
                [sys.executable, os.path.join(SCRIPTS_DIR, "diagnose_bin.py"), b2, "--compare", b1],
                capture_output=True, text=True, check=True,
            )
            self.assertIn("VISO_DELAY_MS: 60.0 -> 40.0", proc.stdout)
            self.assertIn("LOIT_SPEED_MS: 0.5 -> 1.5", proc.stdout)
            self.assertIn("METRIC A/B COMPARISON", proc.stdout)
            self.assertIn("Att Pitch Err RMS", proc.stdout)
            self.assertIn("Notch Rec", proc.stdout)

    def test_manual_mode_no_outer_wobble_false_positive_and_inner_roll_detect(self):
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "manual.bin")
            w = BinWriter()
            w.define("PARM", "QZf", "TimeUS,Name,Value")
            w.define("MSG", "QZ", "TimeUS,Message")
            w.define("MODE", "QBB", "TimeUS,Mode,ModeNum")
            w.define("RCOU", "QHHHH", "TimeUS,C1,C2,C3,C4")
            w.define("RCIN", "QHHHH", "TimeUS,C1,C2,C3,C4")
            w.define("CTUN", "Qffff", "TimeUS,ThO,ThH,BAlt,SAlt")
            w.define("BAT", "QBff", "TimeUS,Inst,Volt,Curr")
            w.define("ATT", "Qcccccc", "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw")
            w.define("PSCD", "Qffff", "TimeUS,TPD,PD,TVD,VD")
            w.define("RFND", "QfB", "TimeUS,Dist,Stat")

            w.write("MSG", 1000, "ArduCopter V4.7.0 (manual-test)")
            for k, v in {
                "SERVO1_FUNCTION": 33.0, "SERVO2_FUNCTION": 34.0,
                "SERVO3_FUNCTION": 35.0, "SERVO4_FUNCTION": 36.0,
                "EK3_SRC1_POSZ": 1.0, "EK3_RNG_USE_HGT": -1.0,
                "BATT_FS_LOW_ACT": 0.0, "BATT_FS_CRT_ACT": 0.0,
                "MOT_BAT_VOLT_MAX": 0.0,
            }.items():
                w.write("PARM", 1000, k, v)
            w.write("MODE", 1_000_000, 2, 2)  # ALT_HOLD (manual attitude)

            # Two distinct flights separated by 6s ground pause (flight#1: 5s, flight#2: 15s)
            for t_start, steps in ((5.0, 100), (18.0, 300)):
                for step in range(steps):
                    t = t_start + step * 0.05
                    tus = int(t * 1e6)
                    w.write("RCOU", tus, 1550, 1560, 1545, 1555)
                    w.write("RCIN", tus, 1500, 1500, 1500, 1500)
                    # Baro fluctuates wildly vs stable rangefinder
                    w.write("CTUN", tus, 0.45, 0.45, 0.5 + 0.9 * math.sin(2 * math.pi * 0.2 * t), 0.8)
                    w.write("BAT", tus, 0, 11.4, 8.5)
                    # Pilot 0.7 Hz stick roll + inner-loop 3.5 Hz roll oscillation in Err
                    des_r = 2.0 * math.sin(2 * math.pi * 0.7 * t)
                    act_r = des_r - 0.9 * math.sin(2 * math.pi * 3.5 * t)
                    w.write("ATT", tus, int(des_r * 100), int(act_r * 100), 0, 0, 0, 0)
                    w.write("PSCD", tus, -0.8, -0.8 + 0.09 * math.sin(2 * math.pi * 0.3 * t), 0.0, 0.0)
                    w.write("RFND", tus, 0.8, 4)
            w.save(p)

            rep = diagnose_bin.diagnose(p)
            # Multi-flight segmentation should find 2 flights and pick the longer flight#2
            self.assertEqual(len(rep["flights"]), 2)
            self.assertGreater(rep["airborne"]["dur"], 12.0)
            msgs = [f["message"] for f in rep["findings"]]
            self.assertFalse(any("Outer-loop" in m for m in msgs), f"Unexpected outer-loop wobble in manual mode: {msgs}")
            self.assertTrue(any("Inner-loop Roll oscillation" in m for m in msgs), f"Missing inner-loop Roll detection: {msgs}")
            self.assertTrue(any("Healthy RangeFinder" in m for m in msgs), f"Missing unused RFND finding: {msgs}")
            self.assertTrue(any("Battery failsafe actions are both disabled" in m for m in msgs), f"Missing battery FS finding: {msgs}")

    def test_hexacopter_gyro_fundamental_harmonics_and_high_alt_rfnd_and_mag(self):
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "hexa.bin")
            w = BinWriter()
            w.define("PARM", "QZf", "TimeUS,Name,Value")
            w.define("MSG", "QZ", "TimeUS,Message")
            w.define("MODE", "QBB", "TimeUS,Mode,ModeNum")
            w.define("RCOU", "QHHHHHH", "TimeUS,C1,C2,C3,C4,C5,C6")
            w.define("CTUN", "Qff", "TimeUS,ThO,ThH")
            w.define("XKF4", "QBffff", "TimeUS,C,SV,SP,SH,SM")
            w.define("RFND", "QfB", "TimeUS,Dist,Stat")
            w.define("ISBH", "QHBBHffQ", "TimeUS,N,type,instance,smp_cnt,smp_rate,mul,sample_us")
            w.define("ISBD", "QHHaaa", "TimeUS,N,seqno,x,y,z")

            w.write("MSG", 1000, "ArduCopter V4.7.0 (hexa-test)")
            for k, v in {
                "FRAME_CLASS": 2.0,
                "SERVO1_FUNCTION": 33.0, "SERVO2_FUNCTION": 34.0, "SERVO3_FUNCTION": 35.0,
                "SERVO4_FUNCTION": 36.0, "SERVO5_FUNCTION": 37.0, "SERVO6_FUNCTION": 38.0,
                "EK3_SRC1_POSZ": 3.0, "EK3_PRIMARY": 0.0,
            }.items():
                w.write("PARM", 1000, k, v)
            w.write("MODE", 1_000_000, 5, 5)

            for step in range(200):
                t = 10.0 + step * 0.05
                tus = int(t * 1e6)
                # Inject CW (C1,C3,C6) ~1455 vs CCW (C2,C4,C5) ~1400 (+55 us yaw torque imbalance)
                w.write("RCOU", tus, 1465, 1395, 1450, 1405, 1400, 1450)
                w.write("CTUN", tus, 0.165, 0.165)
                w.write("XKF4", tus, 0, 0.02, 0.01, 0.02, 1.05 if step == 100 else 0.1)
                w.write("RFND", tus, 150.0, 3 if step < 160 else 4)

            # Inject 83 Hz GYRO fundamental and stronger 249 Hz (3x harmonic) on ACCEL Z
            fs = 1024.0
            mul = 100.0
            w.write("ISBH", 15_000_000, 1, 1, 0, 256, fs, mul, 15_000_000)  # N=1, type=1 GYRO, inst=0
            for seq in range(8):
                xs = [int(round(mul * 0.8 * math.sin(2 * math.pi * 83.0 * (seq * 32 + k) / fs))) for k in range(32)]
                zs = [0] * 32
                w.write("ISBD", 15_000_000 + seq * 1000, 1, seq, xs, zs, zs)
            w.write("ISBH", 15_100_000, 2, 0, 0, 256, fs, mul, 15_100_000)  # N=2, type=0 ACCEL, inst=0
            for seq in range(8):
                zs = [int(round(mul * 2.5 * math.sin(2 * math.pi * 249.0 * (seq * 32 + k) / fs))) for k in range(32)]
                zeros = [0] * 32
                w.write("ISBD", 15_100_000 + seq * 1000, 2, seq, zeros, zeros, zs)
            w.save(p)

            rep = diagnose_bin.diagnose(p)
            self.assertEqual(rep["frame"]["name"], "HEXA")
            self.assertEqual(len(rep["motor_channels"]), 6)
            nr = rep["notch_recommendation"]
            # Must pick 83 Hz GYRO fundamental (NOT 249 Hz 3x ACCEL harmonic) and recommend HMNCS=7
            self.assertLess(abs(nr["INS_HNTCH_FREQ"] - 83.0), 6.0, f"Wrong fundamental: {nr}")
            self.assertEqual(nr["INS_HNTCH_HMNCS"], 7)
            # RFND Stat=3 high-altitude must be INFO, not WARN; SM>=1.0 must flag WARN; ThH<0.20 must flag INFO
            rfnd_warns = [f for f in rep["findings"] if f["module"] == "RFND" and f["severity"] == "WARN"]
            self.assertEqual(len(rfnd_warns), 0, f"Unexpected RFND WARN for high-alt Stat=3: {rfnd_warns}")
            self.assertTrue(any("SM(mag)" in f["message"] for f in rep["findings"]))
            self.assertTrue(any("Very low hover throttle" in f["message"] for f in rep["findings"]))
            self.assertGreaterEqual(rep["motors"]["yaw_imbalance_pwm"], 45.0)
            self.assertTrue(any("CW vs CCW yaw torque imbalance" in f["message"] for f in rep["findings"]))

    def test_compass_heading_mismatch_flyaway_and_offset_detection(self):
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "flyaway.bin")
            w = BinWriter()
            w.define("PARM", "QZf", "TimeUS,Name,Value")
            w.define("MSG", "QZ", "TimeUS,Message")
            w.define("MODE", "QBB", "TimeUS,Mode,ModeNum")
            w.define("RCOU", "QHHHH", "TimeUS,C1,C2,C3,C4")
            w.define("ATT", "Qcccccc", "TimeUS,DesRoll,Roll,DesPitch,Pitch,DesYaw,Yaw")
            w.define("GPS", "QBBBHff", "TimeUS,I,Status,NSats,HDop,Spd,GCrs")
            w.define("XKF4", "QBffff", "TimeUS,C,SV,SP,SH,SM")

            w.write("MSG", 1000, "ArduCopter V4.7.0 (flyaway-test)")
            for k, v in {
                "FRAME_CLASS": 1.0,
                "SERVO1_FUNCTION": 33.0, "SERVO2_FUNCTION": 34.0,
                "SERVO3_FUNCTION": 35.0, "SERVO4_FUNCTION": 36.0,
                "EK3_SRC1_POSXY": 3.0, "EK3_SRC1_VELXY": 3.0, "EK3_SRC1_YAW": 1.0,
                "COMPASS_USE": 1.0, "COMPASS_EXTERNAL": 0.0,
                "COMPASS_OFS_X": -870.0, "COMPASS_OFS_Y": -1390.0, "COMPASS_OFS_Z": 760.0,
                "COMPASS_EXTERN3": 1.0, "COMPASS_USE3": 0.0,
            }.items():
                w.write("PARM", 1000, k, v)
            w.write("MODE", 1_000_000, 5, 5)  # LOITER

            # Pitch=-8 deg with Yaw=0 expects North (0 deg), but GPS moves ~150 deg (compass wrong by 150 deg!)
            for step in range(200):
                t = 10.0 + step * 0.05
                tus = int(t * 1e6)
                w.write("RCOU", tus, 1520, 1530, 1525, 1515)
                w.write("ATT", tus, 0, 0, -800, -800, 0, 0)
                w.write("GPS", tus, 0, 6, 25, 60, 1.5, 150.0)
                w.write("XKF4", tus, 0, 0.95, 0.25, 0.02, 0.20)
            w.save(p)

            rep = diagnose_bin.diagnose(p)
            self.assertGreaterEqual(rep["gps"]["heading_mismatch_deg"], 140.0)
            msgs = [f["message"] for f in rep["findings"]]
            self.assertTrue(any("Severe heading/compass mismatch" in m for m in msgs), f"Missing flyaway finding: {msgs}")
            self.assertTrue(any("hard-iron offsets excessive" in m for m in msgs), f"Missing offset finding: {msgs}")
            self.assertTrue(any("External compass [3] detected but disabled" in m for m in msgs), f"Missing ext compass finding: {msgs}")

    def test_audit_param_46_and_47_schemas(self):
        with tempfile.TemporaryDirectory() as td:
            p47 = os.path.join(td, "v47.param")
            p46 = os.path.join(td, "v46.param")
            with open(p47, "w", encoding="utf-8") as f:
                f.write(
                    "# ArduCopter 4.7 synthetic\n"
                    "FLTMODE_CH,7\nFLTMODE1,0\nFLTMODE6,5\nRC6_OPTION,55\n"
                    "SERVO9_FUNCTION,36\nSERVO10_FUNCTION,33\nSERVO11_FUNCTION,34\nSERVO12_FUNCTION,35\n"
                    "EK3_SRC1_POSXY,6\nEK3_SRC1_VELXY,6\nEK3_SRC1_POSZ,2\nEK3_SRC1_YAW,6\n"
                    "VISO_TYPE,1\nPSC_NE_VEL_P,2.8\nLOIT_SPEED_MS,0.5\nLOIT_ANG_MAX,15\nLOIT_BRK_DELAY,1.0\n"
                )
            with open(p46, "w", encoding="utf-8") as f:
                f.write(
                    "FLTMODE_CH 5\nFLTMODE1 0\nFLTMODE6 5\n"
                    "SERVO1_FUNCTION 33\nSERVO2_FUNCTION 34\nSERVO3_FUNCTION 35\nSERVO4_FUNCTION 36\n"
                    "PSC_VELXY_P 2.2\nLOIT_SPEED 150\nLOIT_ANG_MAX 8\nLOIT_BRK_DELAY 0.0\n"
                )

            proc = subprocess.run(
                [sys.executable, os.path.join(SCRIPTS_DIR, "audit_param.py"), p47, "--diff", p46],
                capture_output=True, text=True, check=True,
            )
            self.assertIn("ArduCopter 4.7+", proc.stdout)
            self.assertIn("CH6: Guided (55)", proc.stdout)
            self.assertIn("Loiter drag ratio", proc.stdout)
            self.assertIn("DIFF vs REF", proc.stdout)

            parsed46 = audit_param.load_param(p46)
            spd, nm = audit_param.get_compat(parsed46, [("LOIT_SPEED_MS", 1.0), ("LOIT_SPEED", 0.01)])
            self.assertEqual(nm, "LOIT_SPEED")
            self.assertAlmostEqual(spd, 1.5, places=3)

    def test_preflight_check_nogo_and_go(self):
        with tempfile.TemporaryDirectory() as td:
            bad_p = os.path.join(td, "bad.param")
            good_p = os.path.join(td, "good.param")
            with open(bad_p, "w", encoding="utf-8") as f:
                f.write(
                    "FRAME_CLASS,2\n"
                    "SERVO1_FUNCTION,33\nSERVO2_FUNCTION,34\nSERVO3_FUNCTION,35\nSERVO4_FUNCTION,36\n"
                    "ARMING_CHECK,0\nEK3_SRC1_YAW,1\nCOMPASS_USE,1\n"
                    "COMPASS_OFS_X,-871\nCOMPASS_OFS_Y,-1390\nCOMPASS_OFS_Z,767\n"
                    "INS_HNTCH_ENABLE,1\nINS_HNTCH_MODE,1\nINS_HNTCH_REF,0\n"
                )
            with open(good_p, "w", encoding="utf-8") as f:
                f.write(
                    "FRAME_CLASS,2\n"
                    "SERVO1_FUNCTION,33\nSERVO2_FUNCTION,34\nSERVO3_FUNCTION,35\n"
                    "SERVO4_FUNCTION,36\nSERVO5_FUNCTION,37\nSERVO6_FUNCTION,38\n"
                    "ARMING_CHECK,1\nFS_THR_ENABLE,1\nBATT_FS_LOW_ACT,2\nMOT_BAT_VOLT_MAX,50.4\nMOT_BAT_VOLT_MIN,39.6\n"
                    "EK3_SRC1_YAW,1\nCOMPASS_USE,1\nCOMPASS_OFS_X,120\nCOMPASS_OFS_Y,-80\nCOMPASS_OFS_Z,50\n"
                    "INS_HNTCH_ENABLE,1\nINS_HNTCH_MODE,1\nINS_HNTCH_REF,0.165\nMOT_THST_HOVER,0.165\n"
                )

            p_bad = subprocess.run(
                [sys.executable, os.path.join(SCRIPTS_DIR, "audit_param.py"), bad_p, "--preflight"],
                capture_output=True, text=True,
            )
            self.assertEqual(p_bad.returncode, 2)
            self.assertIn("PRE-FLIGHT VERDICT: [NO-GO]", p_bad.stdout)
            self.assertIn("Excessive compass offsets", p_bad.stdout)
            self.assertIn("INS_HNTCH_REF=0", p_bad.stdout)

            p_good = subprocess.run(
                [sys.executable, os.path.join(SCRIPTS_DIR, "audit_param.py"), good_p, "--preflight"],
                capture_output=True, text=True, check=True,
            )
            self.assertIn("PRE-FLIGHT VERDICT: [GO]", p_good.stdout)


if __name__ == "__main__":
    unittest.main()
