#!/usr/bin/env python3
"""
ArduPilot Quadcopter DataFlash (.bin) Zero-Dependency Full Diagnostic Tool.

Supports ArduCopter 4.3 - 4.7+ (auto-handles 4.5/4.6 vs 4.7 parameter names,
arbitrary SERVO motor channel mapping, GPS or ExternalNav VISP/VISV indoor LIO,
multi-IMU comparison, Batch-Sampler ISBH/ISBD high-rate FFT, attitude/position
low-freq FFT, push-release Loiter bounce-back, and two-log A/B comparison).

Usage:
    python diagnose_bin.py flight.bin
    python diagnose_bin.py after.bin --compare before.bin
    python diagnose_bin.py flight.bin --window 120,180 --json report.json
"""

import argparse
import collections
import json
import math
import os
import struct
import sys

if hasattr(sys.stdout, "reconfigure"):
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

# ArduPilot DataFlash format characters
FMT_MAP = {
    "b": ("b", 1), "B": ("B", 1), "h": ("h", 2), "H": ("H", 2),
    "i": ("i", 4), "I": ("I", 4), "f": ("f", 4), "d": ("d", 8),
    "n": ("4s", 4), "N": ("16s", 16), "Z": ("64s", 64),
    "c": ("h", 2), "C": ("H", 2), "e": ("i", 4), "E": ("I", 4),
    "L": ("i", 4), "M": ("B", 1), "q": ("q", 8), "Q": ("Q", 8),
    "a": ("32h", 64),  # 32 x int16 array (used by ISBD)
}
SCALES = {"c": 0.01, "C": 0.01, "e": 0.01, "E": 0.01, "L": 1e-7}

COPTER_MODES = {
    0: "STABILIZE", 1: "ACRO", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED",
    5: "LOITER", 6: "RTL", 7: "CIRCLE", 9: "LAND", 11: "DRIFT",
    13: "SPORT", 14: "FLIP", 15: "AUTOTUNE", 16: "POSHOLD", 17: "BRAKE",
    18: "THROW", 19: "AVOID_ADSB", 20: "GUIDED_NOGPS", 21: "SMART_RTL",
    22: "FLOWHOLD", 23: "FOLLOW", 24: "ZIGZAG", 25: "SYSTEMID",
    26: "AUTOROTATE", 27: "AUTO_RTL", 28: "TURTLE",
}

FRAME_CLASSES = {
    1: ("QUAD", 4), 2: ("HEXA", 6), 3: ("OCTA", 8),
    4: ("OCTAQUAD", 8), 5: ("Y6", 6), 7: ("TRI", 3), 12: ("DODECAHEXA", 12),
}

ERR_SUBSYS = {
    1: "MAIN", 2: "RADIO", 3: "COMPASS", 4: "OPTFLOW", 5: "FAILSAFE_RADIO",
    6: "FAILSAFE_BATT", 7: "FAILSAFE_GPS", 8: "FAILSAFE_GCS", 9: "FAILSAFE_FENCE",
    10: "FLIGHT_MODE", 11: "GPS", 12: "CRASH_CHECK", 13: "FLIP", 14: "AUTOTUNE",
    15: "PARACHUTES", 16: "EKFCHECK", 17: "FAILSAFE_EKFINAV", 18: "BARO",
    19: "CPU", 20: "FAILSAFE_ADSB", 21: "TERRAIN", 22: "NAVIGATION",
    23: "FAILSAFE_TERRAIN", 24: "EKF_PRIMARY", 25: "THRUST_LOSS_CHECK",
    26: "SENSORS", 27: "FAILSAFE_LEAK", 28: "PILOT_INPUT", 29: "MAG_CAL",
    30: "INTERNAL_ERROR", 31: "FAILSAFE_VIBE",
}

WANT_DEFAULT = {
    "MODE", "ERR", "EV", "MSG", "PSCN", "PSCE", "PSCD", "ATT",
    "PIDR", "PIDP", "PIDY", "RCOU", "RCIN", "VIBE", "CTUN", "BAT",
    "VISP", "VISV", "GPS", "RFND", "XKF1", "XKF2", "XKF3", "XKF4",
    "ISBH", "ISBD", "IMU", "GYR",
}


def parse_bin(path, want_types):
    with open(path, "rb") as f:
        data = f.read()
    n = len(data)
    i = 0
    fmts = {}
    out = collections.defaultdict(list)
    params = {}
    while i < n - 3:
        if data[i] != 0xA3 or data[i + 1] != 0x95:
            i += 1
            continue
        mt = data[i + 2]
        if mt == 128:
            if i + 89 > n:
                break
            ft, fl = struct.unpack_from("<BB", data, i + 3)
            nm = data[i + 5:i + 9].split(b"\x00", 1)[0].decode("ascii", "ignore")
            fmt = data[i + 9:i + 25].split(b"\x00", 1)[0].decode("ascii", "ignore")
            cols = data[i + 25:i + 89].split(b"\x00", 1)[0].decode("ascii", "ignore").split(",")
            sp = ["<"]
            col_slices = []
            valid = True
            idx = 0
            for ch in fmt:
                if ch not in FMT_MAP:
                    valid = False
                    break
                code, _ = FMT_MAP[ch]
                sp.append(code)
                if ch == "a":
                    col_slices.append((idx, idx + 32, ch, None))
                    idx += 32
                else:
                    col_slices.append((idx, idx + 1, ch, SCALES.get(ch)))
                    idx += 1
            if valid:
                st = struct.Struct("".join(sp))
                if st.size + 3 == fl:
                    fmts[ft] = (nm, fl, st, cols, col_slices)
            i += 89
        else:
            info = fmts.get(mt)
            if not info:
                i += 1
                continue
            nm, fl, st, cols, col_slices = info
            if i + fl > n:
                break
            if nm == "PARM" or nm in want_types:
                vals = st.unpack_from(data, i + 3)
                d = {}
                for k, (a, b, ch, sc) in zip(cols, col_slices):
                    if ch == "a":
                        d[k] = vals[a:b]
                    elif ch in ("n", "N", "Z"):
                        d[k] = vals[a].split(b"\x00", 1)[0].decode("ascii", "ignore")
                    elif sc is not None:
                        d[k] = vals[a] * sc
                    else:
                        d[k] = vals[a]
                if nm == "PARM":
                    params[d["Name"]] = d["Value"]
                else:
                    out[nm].append(d)
            i += fl
    return params, out


# ---------- Math helpers ----------

def mean(a):
    return sum(a) / len(a) if a else 0.0


def std(a):
    if not a:
        return 0.0
    m = mean(a)
    return math.sqrt(sum((x - m) ** 2 for x in a) / len(a))


def rms(a):
    return math.sqrt(sum(x * x for x in a) / len(a)) if a else 0.0


def pct(a, p):
    if not a:
        return 0.0
    s = sorted(a)
    return s[min(len(s) - 1, max(0, int(round(p / 100.0 * (len(s) - 1)))))]


def zm(a):
    m = mean(a)
    return [x - m for x in a]


def fft_radix2(x):
    n = len(x)
    if n <= 1:
        return x
    ev = fft_radix2(x[0::2])
    od = fft_radix2(x[1::2])
    T = [complex(math.cos(-2 * math.pi * k / n), math.sin(-2 * math.pi * k / n)) * od[k] for k in range(n // 2)]
    return [ev[k] + T[k] for k in range(n // 2)] + [ev[k] - T[k] for k in range(n // 2)]


def top_freqs_uniform(vals, fs, fmin=0.2, fmax=None, topk=5, min_sep=0.2):
    """Welch 50%-overlap averaged FFT for uniform-sampled series."""
    n_raw = len(vals)
    if n_raw < 32 or fs <= 0:
        return []
    N = 1
    while N * 2 <= n_raw and N * 2 <= 1024:
        N *= 2
    if N < 32:
        return []
    win = [0.5 * (1.0 - math.cos(2 * math.pi * k / (N - 1))) for k in range(N)]
    sw = sum(win)
    step = max(1, N // 2)
    starts = list(range(0, n_raw - N + 1, step))
    if not starts:
        starts = [0]
    acc_mag = [0.0] * (N // 2)
    for s0 in starts:
        seg = vals[s0:s0 + N]
        m = mean(seg)
        F = fft_radix2([complex((seg[k] - m) * win[k], 0.0) for k in range(N)])
        for k in range(1, N // 2):
            acc_mag[k] += 2.0 * abs(F[k]) / sw
    n_seg = len(starts)
    fhi = fmax if fmax is not None else fs * 0.49
    mags = []
    for k in range(1, N // 2):
        fr = k * fs / N
        if fmin <= fr <= fhi:
            mags.append((acc_mag[k] / n_seg, fr))
    mags.sort(reverse=True)
    peaks = []
    for amp, fr in mags:
        if all(abs(fr - f0) > max(min_sep, 0.12 * f0) for _, f0 in peaks):
            peaks.append((amp, fr))
        if len(peaks) >= topk:
            break
    return peaks


def top_freqs_resample(ts, vals, fmin=0.25, fmax=None, topk=4):
    if len(ts) < 32:
        return []
    dts = sorted(ts[k + 1] - ts[k] for k in range(len(ts) - 1) if ts[k + 1] > ts[k])
    if not dts:
        return []
    dt_med = dts[len(dts) // 2]
    fs = 1.0 / dt_med
    t0, t1 = ts[0], ts[-1]
    if t1 <= t0:
        return []
    n_total = max(32, min(8192, int((t1 - t0) * fs)))
    dt = (t1 - t0) / n_total
    fs_u = 1.0 / dt
    res = []
    j = 0
    for k in range(n_total):
        tk = t0 + k * dt
        while j < len(ts) - 2 and ts[j + 1] < tk:
            j += 1
        denom = ts[j + 1] - ts[j]
        al = (tk - ts[j]) / denom if denom > 0 else 0.0
        res.append(vals[j] + al * (vals[j + 1] - vals[j]))
    return top_freqs_uniform(res, fs_u, fmin=fmin, fmax=fmax, topk=topk, min_sep=0.15)


def interp_series(rows, key, tq):
    out = []
    j = 0
    n = len(rows)
    if n < 2:
        return [0.0] * len(tq)
    for t in tq:
        while j < n - 2 and rows[j + 1]["TimeUS"] * 1e-6 < t:
            j += 1
        t0_ = rows[j]["TimeUS"] * 1e-6
        t1_ = rows[j + 1]["TimeUS"] * 1e-6
        al = (t - t0_) / (t1_ - t0_) if t1_ > t0_ else 0.0
        out.append(rows[j][key] + al * (rows[j + 1][key] - rows[j][key]))
    return out


# ---------- Parameter compatibility helpers ----------

def get_param_compat(params, names, scale=1.0, default=None):
    for nm, sc in names:
        if nm in params:
            return params[nm] * sc * scale, nm
    return default, None


def detect_motor_channels(params, rcou):
    # SERVO*_FUNCTION in 33..40 => Motor1..8
    m_chs = []
    for ch in range(1, 17):
        fn = params.get(f"SERVO{ch}_FUNCTION")
        if fn is not None and 33 <= int(round(fn)) <= 40:
            m_chs.append((int(round(fn)) - 32, f"C{ch}"))
    m_chs.sort()
    if m_chs:
        return [c for _, c in m_chs]
    # Fallback: find channels in RCOU with max > 1200 and variation > 100
    if not rcou:
        return []
    keys = [k for k in rcou[0].keys() if k.startswith("C") and k[1:].isdigit()]
    keys.sort(key=lambda s: int(s[1:]))
    active = []
    for k in keys:
        vals = [r[k] for r in rcou]
        if max(vals) > 1250 and (max(vals) - min(vals)) > 120:
            active.append(k)
    return active[:8]


def detect_airborne_segments(d, motor_chs, params=None, gap_s=3.0, min_dur_s=3.0):
    """Split airborne timestamps into distinct flight segments (handles multi-takeoff logs)."""
    pwm_min = params.get("MOT_PWM_MIN", 1000.0) if params else 1000.0
    pwm_max = params.get("MOT_PWM_MAX", 2000.0) if params else 2000.0
    if pwm_max <= pwm_min or pwm_min <= 0:
        pwm_min, pwm_max = 1000.0, 2000.0
    span = pwm_max - pwm_min
    thr_all = pwm_min + 0.18 * span
    thr_avg = pwm_min + 0.23 * span

    air = []
    if motor_chs and d["RCOU"]:
        air = [
            r["TimeUS"] * 1e-6
            for r in d["RCOU"]
            if all(r.get(c, 0) > thr_all for c in motor_chs)
            and mean([r.get(c, 0) for c in motor_chs]) > thr_avg
        ]
    if len(air) < 10 and d["CTUN"]:
        air = [r["TimeUS"] * 1e-6 for r in d["CTUN"] if r.get("ThO", 0) > 0.14]
    if len(air) < 10:
        return []

    segs = []
    s0 = air[0]
    prev = air[0]
    for t in air[1:]:
        if t - prev >= gap_s:
            if prev - s0 >= min_dur_s:
                segs.append((round(s0, 2), round(prev, 2), round(prev - s0, 2)))
            s0 = t
        prev = t
    if prev - s0 >= min_dur_s:
        segs.append((round(s0, 2), round(prev, 2), round(prev - s0, 2)))
    return segs


def detect_airborne(d, motor_chs, manual_win=None, params=None, flight_idx=None):
    if manual_win is not None:
        return manual_win[0], manual_win[1], [(round(manual_win[0], 2), round(manual_win[1], 2), round(manual_win[1] - manual_win[0], 2))]
    segs = detect_airborne_segments(d, motor_chs, params=params)
    if not segs:
        return None, None, []
    if flight_idx is not None and 1 <= flight_idx <= len(segs):
        chosen = segs[flight_idx - 1]
    else:
        chosen = max(segs, key=lambda x: x[2])
    return chosen[0], chosen[1], segs


def analyze_batch_fft(d, t0, t1):
    """Compute Gyro/Accel high-frequency PSD peaks from ISBH + ISBD (Batch Sampler)."""
    if not d["ISBH"] or not d["ISBD"]:
        return {}
    headers = {}
    for h in d["ISBH"]:
        t = h["TimeUS"] * 1e-6
        if t0 <= t <= t1:
            headers[h["N"]] = h
    batches = collections.defaultdict(list)
    for b in d["ISBD"]:
        if b["N"] in headers:
            batches[b["N"]].append(b)
    # Accumulate average spectrum per (type, instance, axis)
    # type: 0 = accel, 1 = gyro
    acc_psd = collections.defaultdict(lambda: [0.0, None, 0])  # [fs, sum_mag, count]
    for bid, h in headers.items():
        b_list = sorted(batches.get(bid, []), key=lambda r: r["seqno"])
        if not b_list:
            continue
        mul = h.get("mul", 1.0) or 1.0
        fs = h.get("smp_rate", 0.0)
        if fs <= 0:
            continue
        xs, ys, zs = [], [], []
        for b in b_list:
            xs.extend(v / mul for v in b["x"])
            ys.extend(v / mul for v in b["y"])
            zs.extend(v / mul for v in b["z"])
        N = 1
        while N * 2 <= len(xs) and N * 2 <= 1024:
            N *= 2
        if N < 64:
            continue
        win = [0.5 * (1.0 - math.cos(2 * math.pi * k / (N - 1))) for k in range(N)]
        sw = sum(win)
        for ax_name, arr in (("X", xs), ("Y", ys), ("Z", zs)):
            key = (h.get("type", -1), h.get("instance", 0), ax_name)
            m = mean(arr[:N])
            F = fft_radix2([complex((arr[k] - m) * win[k], 0.0) for k in range(N)])
            mags = [2.0 * abs(F[k]) / sw for k in range(N // 2)]
            slot = acc_psd[key]
            if slot[1] is None or len(slot[1]) != len(mags):
                slot[0] = fs
                slot[1] = mags
                slot[2] = 1
            else:
                for k in range(len(mags)):
                    slot[1][k] += mags[k]
                slot[2] += 1
    out = {}
    for (stype, inst, ax), (fs, sum_m, cnt) in acc_psd.items():
        if cnt <= 0 or not sum_m:
            continue
        N2 = len(sum_m)
        avg_m = [v / cnt for v in sum_m]
        cands = []
        for k in range(1, N2):
            fr = k * fs / (2 * N2)
            if 20.0 <= fr <= fs * 0.48:
                cands.append((avg_m[k], fr))
        cands.sort(reverse=True)
        peaks = []
        for amp, fr in cands:
            if all(abs(fr - f0) > max(12.0, 0.08 * f0) for _, f0 in peaks):
                peaks.append((round(fr, 1), round(amp, 4)))
            if len(peaks) >= 4:
                break
        sname = "GYRO" if stype == 1 else ("ACCEL" if stype == 0 else f"T{stype}")
        out.setdefault(f"{sname}_IMU{inst}", {})[ax] = {"fs": round(fs, 1), "batches": cnt, "peaks": peaks}
    return out


# ---------- Main diagnostic routine ----------

def diagnose(path, manual_win=None, flight_idx=None):
    params, d = parse_bin(path, WANT_DEFAULT)
    rep = {
        "file": os.path.basename(path),
        "params": params,
        "findings": [],  # list of (severity, module, text)
    }

    def add_finding(sev, mod, msg):
        rep["findings"].append({"severity": sev, "module": mod, "message": msg})

    # 0. Firmware & Modes & Errors
    fw_msgs = [m["Message"] for m in d["MSG"] if "ArduCopter" in m.get("Message", "") or "Copter" in m.get("Message", "")]
    rep["firmware"] = fw_msgs[0] if fw_msgs else "Unknown"
    fc_id = int(round(params.get("FRAME_CLASS", 0)))
    fc_name, fc_exp = FRAME_CLASSES.get(fc_id, ("MULTIROTOR", None))
    motor_chs = detect_motor_channels(params, d["RCOU"])
    rep["frame"] = {"class_id": fc_id, "name": fc_name, "expected_motors": fc_exp, "detected_motors": len(motor_chs)}
    rep["motor_channels"] = motor_chs
    t0, t1, flights = detect_airborne(d, motor_chs, manual_win, params=params, flight_idx=flight_idx)
    rep["flights"] = [{"flight": idx + 1, "t0": s[0], "t1": s[1], "dur": s[2]} for idx, s in enumerate(flights)]
    rep["airborne"] = {"t0": round(t0, 2), "t1": round(t1, 2), "dur": round(t1 - t0, 2)} if t0 is not None else None

    modes = []
    for m in d["MODE"]:
        mnum = m.get("Mode", m.get("ModeNum", -1))
        modes.append((round(m["TimeUS"] * 1e-6, 1), mnum, COPTER_MODES.get(mnum, f"M{mnum}")))
    rep["modes"] = modes

    def mode_at(t):
        cur = -1
        for mt, mnum, _ in modes:
            if mt <= t:
                cur = mnum
            else:
                break
        return cur

    errs_all = [(round(e["TimeUS"] * 1e-6, 1), ERR_SUBSYS.get(e.get("Subsys"), str(e.get("Subsys"))), e.get("ECode")) for e in d["ERR"]]
    errs_air = [e for e in errs_all if t0 is not None and t0 <= e[0] <= t1]
    rep["errors"] = {"total": len(errs_all), "airborne": len(errs_air), "list": errs_all[:20]}
    if errs_air:
        add_finding("CRITICAL", "SAFETY", f"Airborne ERR count = {len(errs_air)}: {errs_air[:5]}")
    elif errs_all:
        add_finding("INFO", "SAFETY", f"Ground ERR count = {len(errs_all)} (0 airborne): {errs_all[:3]}")

    if t0 is None or (t1 - t0) < 3.0:
        add_finding("WARN", "FLIGHT", "No airborne segment (>=3s) detected; log may be bench/ground test only.")
        return rep

    t_in0 = t0 + min(2.0, (t1 - t0) * 0.1)
    t_in1 = t1 - min(2.0, (t1 - t0) * 0.1)

    # 1. Motors, Throttle, Battery, CG Trim
    rcou_a = [r for r in d["RCOU"] if t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
    pwm_min = params.get("MOT_PWM_MIN", 1000.0)
    pwm_max = params.get("MOT_PWM_MAX", 2000.0)
    if pwm_max <= pwm_min or pwm_min <= 0:
        pwm_min, pwm_max = 1000.0, 2000.0
    sat_thr = pwm_min + 0.90 * (pwm_max - pwm_min)
    floor_thr = pwm_min + max(0.15, params.get("MOT_SPIN_MIN", 0.15)) * (pwm_max - pwm_min) + 10.0
    mot_stats = {}
    if motor_chs and rcou_a:
        avgs = []
        for c in motor_chs:
            vals = [r[c] for r in rcou_a]
            sat_pct = 100.0 * sum(1 for v in vals if v >= sat_thr) / len(vals)
            floor_pct = 100.0 * sum(1 for v in vals if v <= floor_thr) / len(vals)
            m_avg = mean(vals)
            avgs.append(m_avg)
            mot_stats[c] = {
                "min": min(vals), "avg": round(m_avg, 1), "max": max(vals),
                "sat_pct": round(sat_pct, 2), "floor_pct": round(floor_pct, 2),
            }
        spread = max(avgs) - min(avgs)
        rep["motors"] = {
            "channels": mot_stats, "avg_spread_pwm": round(spread, 1),
            "sat_thresh_pwm": round(sat_thr, 1), "floor_thresh_pwm": round(floor_thr, 1),
        }
        if spread > 120:
            add_finding("WARN", "MOTORS", f"Large motor PWM spread ({spread:.0f} us across {motor_chs}) -> check CG offset, bent arm, motor/ESC/prop symmetry.")
        max_sat = max(s["sat_pct"] for s in mot_stats.values())
        if max_sat > 1.0:
            add_finding("CRITICAL", "MOTORS", f"Motor saturation detected (up to {max_sat:.1f}% >= {sat_thr:.0f} us) -> underpowered or excessive PID/vibe.")
        max_floor = max(s["floor_pct"] for s in mot_stats.values())
        if max_floor > 2.0:
            add_finding("WARN", "MOTORS", f"Motor floor clipping detected (up to {max_floor:.1f}% <= {floor_thr:.0f} us) -> motor hitting MOT_SPIN_MIN under high T/W or yaw torque imbalance.")

        # CW vs CCW motor group yaw torque imbalance check (standard ArduCopter Quad/X & Hexa/X motor numbering)
        cw_ccw_groups = {
            (1, 4): ([2, 3], [0, 1]),          # Quad X: M3,M4 (CW) vs M1,M2 (CCW)
            (2, 6): ([0, 2, 5], [1, 3, 4]),    # Hexa X: M1,M3,M6 (CW) vs M2,M4,M5 (CCW)
        }
        grp = cw_ccw_groups.get((fc_id, len(avgs)))
        if grp:
            cw_avg = mean([avgs[i] for i in grp[0]])
            ccw_avg = mean([avgs[i] for i in grp[1]])
            yaw_imb = round(cw_avg - ccw_avg, 1)
            rep["motors"]["cw_avg_pwm"] = round(cw_avg, 1)
            rep["motors"]["ccw_avg_pwm"] = round(ccw_avg, 1)
            rep["motors"]["yaw_imbalance_pwm"] = yaw_imb
            if abs(yaw_imb) >= 35.0:
                add_finding(
                    "WARN", "MOTORS",
                    f"CW vs CCW yaw torque imbalance detected (CW={cw_avg:.1f} vs CCW={ccw_avg:.1f}, diff={yaw_imb:+.1f} us) -> check twisted motor mounts/arms or mismatched CW/CCW props."
                )

    ct_a = [r for r in d["CTUN"] if t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
    if ct_a:
        tho_avg = mean([r["ThO"] for r in ct_a])
        thh_avg = mean([r["ThH"] for r in ct_a])
        h_ref = params.get("INS_HNTCH_REF")
        rep["throttle"] = {
            "ThO_avg": round(tho_avg, 3),
            "ThH_avg": round(thh_avg, 3),
            "ThH_start": round(ct_a[0]["ThH"], 3),
            "ThH_end": round(ct_a[-1]["ThH"], 3),
            "MOT_THST_HOVER": params.get("MOT_THST_HOVER"),
            "INS_HNTCH_REF": h_ref,
        }
        if h_ref is not None and params.get("INS_HNTCH_ENABLE", 0) >= 1 and params.get("INS_HNTCH_MODE", 0) == 1:
            if abs(thh_avg - h_ref) > 0.045:
                add_finding("WARN", "FILTER", f"Throttle-based notch INS_HNTCH_REF={h_ref:.3f} deviates from actual hover ThH={thh_avg:.3f} -> dynamic notch center frequency is shifted.")
        if abs(tho_avg - ct_a[0]["ThH"]) > 0.06 and abs(ct_a[-1]["ThH"] - ct_a[0]["ThH"]) > 0.03:
            add_finding("SUGGEST", "THROTTLE", f"Hover throttle ThH drifted during flight ({ct_a[0]['ThH']:.3f} -> {ct_a[-1]['ThH']:.3f}, actual ThO_avg={tho_avg:.3f}) -> set MOT_THST_HOVER={tho_avg:.2f}.")
        if thh_avg > 0.65:
            add_finding("WARN", "MOTORS", f"High hover throttle ThH={thh_avg:.2f} (>0.65) -> low thrust headroom for gust/recovery.")
        elif 0.0 < thh_avg < 0.20:
            add_finding("INFO", "MOTORS", f"Very low hover throttle ThH={thh_avg:.3f} (<0.20, high thrust-to-weight ratio) -> keep ATC rate gains conservative and set INS_HNTCH_REF accurately.")

    bat_a = [r for r in d["BAT"] if r.get("Inst", 0) == 0 and t0 <= r["TimeUS"] * 1e-6 <= t1]
    if bat_a:
        vs = [r["Volt"] for r in bat_a]
        cs = [r.get("Curr", 0.0) for r in bat_a]
        rep["battery"] = {
            "volt_start": round(vs[0], 2),
            "volt_min": round(min(vs), 2),
            "volt_end": round(vs[-1], 2),
            "curr_avg": round(mean(cs), 2),
            "curr_max": round(max(cs), 2),
            "BATT_LOW_VOLT": params.get("BATT_LOW_VOLT"),
            "BATT_CRT_VOLT": params.get("BATT_CRT_VOLT"),
            "BATT_LOW_MAH": params.get("BATT_LOW_MAH"),
            "BATT_FS_LOW_ACT": params.get("BATT_FS_LOW_ACT"),
            "BATT_FS_CRT_ACT": params.get("BATT_FS_CRT_ACT"),
            "MOT_BAT_VOLT_MAX": params.get("MOT_BAT_VOLT_MAX"),
        }
        if params.get("BATT_FS_LOW_ACT", 0) == 0 and params.get("BATT_FS_CRT_ACT", 0) == 0:
            add_finding("WARN", "SAFETY", "Battery failsafe actions are both disabled (BATT_FS_LOW_ACT=0, BATT_FS_CRT_ACT=0) -> configure Land/RTL failsafe.")
        if params.get("MOT_BAT_VOLT_MAX", 0) == 0 and vs[0] > 6.0:
            add_finding("SUGGEST", "POWER", "Battery voltage thrust compensation disabled (MOT_BAT_VOLT_MAX=0) -> set MOT_BAT_VOLT_MAX/MIN for consistent hover throttle as battery drains.")

    # 2. Vibration & Multi-IMU & Notch FFT
    vibe_by_imu = collections.defaultdict(list)
    for r in d["VIBE"]:
        t = r["TimeUS"] * 1e-6
        if t_in0 <= t <= t_in1:
            vibe_by_imu[r.get("IMU", 0)].append(r)
    vibe_summary = {}
    ek3_prim = int(round(params.get("EK3_PRIMARY", 0)))
    for imu_id in sorted(vibe_by_imu):
        rows = vibe_by_imu[imu_id]
        vx = [r["VibeX"] for r in rows]
        vy = [r["VibeY"] for r in rows]
        vz = [r["VibeZ"] for r in rows]
        clip_delta = rows[-1].get("Clip", 0) - rows[0].get("Clip", 0)
        vibe_summary[f"IMU{imu_id}"] = {
            "X_avg": round(mean(vx), 2), "X_max": round(max(vx), 1),
            "Y_avg": round(mean(vy), 2), "Y_max": round(max(vy), 1),
            "Z_avg": round(mean(vz), 2), "Z_max": round(max(vz), 1),
            "clip_inc": clip_delta,
            "is_primary": (imu_id == ek3_prim),
        }
        if clip_delta > 0:
            add_finding("CRITICAL", "VIBE", f"IMU{imu_id} accelerometer CLIPPING increased by {clip_delta} during flight -> soft-mount FC & balance props immediately.")
        worst_avg = max(mean(vx), mean(vy), mean(vz))
        worst_max = max(max(vx), max(vy), max(vz))
        if imu_id == ek3_prim:
            if worst_max >= 28.0:
                sev = "CRITICAL" if params.get("FS_VIBE_ENABLE", 0) else "WARN"
                add_finding(sev, "VIBE", f"Primary IMU{imu_id} peak vibration={worst_max:.1f} m/s^2 (near/above 30 m/s^2; FS_VIBE_ENABLE={params.get('FS_VIBE_ENABLE',0)}).")
            elif worst_avg >= 15.0:
                add_finding("WARN", "VIBE", f"Primary IMU{imu_id} avg vibration={worst_avg:.1f} m/s^2 (>15 m/s^2) -> inspect props/arms/damping or raise EK3_ACC_P_NSE if mechanical fix exhausted.")
    rep["vibration"] = vibe_summary

    # Compare primary IMU vs cleaner alternative IMU
    if len(vibe_summary) >= 2 and f"IMU{ek3_prim}" in vibe_summary:
        p_score = max(vibe_summary[f"IMU{ek3_prim}"]["X_avg"], vibe_summary[f"IMU{ek3_prim}"]["Y_avg"], vibe_summary[f"IMU{ek3_prim}"]["Z_avg"])
        best_imu, best_score = min(
            ((k, max(v["X_avg"], v["Y_avg"], v["Z_avg"])) for k, v in vibe_summary.items()),
            key=lambda kv: kv[1],
        )
        if best_imu != f"IMU{ek3_prim}" and p_score - best_score > 4.0 and best_score < p_score * 0.7:
            add_finding("SUGGEST", "VIBE", f"{best_imu} is significantly quieter ({best_score:.1f} vs primary IMU{ek3_prim} {p_score:.1f} m/s^2) -> consider switching EK3_PRIMARY.")

    rep["notch_params"] = {
        k: params.get(k) for k in (
            "INS_HNTCH_ENABLE", "INS_HNTCH_MODE", "INS_HNTCH_FREQ", "INS_HNTCH_BW",
            "INS_HNTCH_REF", "INS_HNTCH_HMNCS", "INS_HNTCH_OPTS", "INS_GYRO_FILTER", "INS_ACCEL_FILTER",
        ) if k in params
    }
    batch_fft = analyze_batch_fft(d, t_in0, t_in1)
    if batch_fft:
        rep["batch_fft"] = batch_fft
        # Derive recommended throttle-based harmonic notch fundamental (prefer GYRO fundamental over ACCEL harmonics)
        gyro_pks = []
        accel_pks = []
        all_freqs = []
        for sk, axes in batch_fft.items():
            for ax, info in axes.items():
                for fr, amp in info["peaks"]:
                    all_freqs.append(fr)
                if info["peaks"]:
                    fr0, amp0 = info["peaks"][0]
                    rec = (fr0, amp0, f"{sk}.{ax}")
                    if sk.startswith("GYRO"):
                        gyro_pks.append(rec)
                    else:
                        accel_pks.append(rec)
        pool = gyro_pks if gyro_pks else accel_pks
        if pool and "throttle" in rep:
            # Prefer a strong fundamental whose 2x or 3x harmonic also appears in the spectrum
            best_pk = max(pool, key=lambda x: x[1])
            for cand in sorted(pool, key=lambda x: x[0]):
                if cand[1] >= best_pk[1] * 0.25 and any(
                    (1.85 <= f / cand[0] <= 2.15) or (2.85 <= f / cand[0] <= 3.15)
                    for f in all_freqs if f > cand[0] * 1.5
                ):
                    best_pk = cand
                    break
            fr_rec = round(best_pk[0], 1)
            has_2x = any(1.85 <= f / fr_rec <= 2.15 for f in all_freqs)
            has_3x = any(2.85 <= f / fr_rec <= 3.15 for f in all_freqs)
            hmncs = 7 if has_3x else (3 if has_2x else 1)
            bw_rec = round(max(15.0, min(fr_rec / 3.0 if fr_rec <= 120.0 else fr_rec * 0.35, 60.0)), 1)
            rep["notch_recommendation"] = {
                "source": best_pk[2],
                "peak_hz": fr_rec,
                "INS_HNTCH_FREQ": fr_rec,
                "INS_HNTCH_BW": bw_rec,
                "INS_HNTCH_REF": rep["throttle"]["ThH_avg"],
                "INS_HNTCH_HMNCS": hmncs,
            }

    # 3. External Navigation (VISP/VISV) & GPS & Rangefinder
    vp_a = [v for v in d["VISP"] if t0 <= v["TimeUS"] * 1e-6 <= t1]
    vv_a = [v for v in d["VISV"] if t0 <= v["TimeUS"] * 1e-6 <= t1]
    pscn_a = [r for r in d["PSCN"] if t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
    psce_a = [r for r in d["PSCE"] if t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
    pscd_a = [r for r in d["PSCD"] if t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]

    if len(vp_a) >= 10:
        dts = [(vp_a[k + 1]["TimeUS"] - vp_a[k]["TimeUS"]) * 1e-6 for k in range(len(vp_a) - 1)]
        hz = 1.0 / mean(dts)
        v_info = {
            "count": len(vp_a),
            "hz": round(hz, 2),
            "dt_p50_ms": round(pct(dts, 50) * 1000, 1),
            "dt_p95_ms": round(pct(dts, 95) * 1000, 1),
            "dt_max_ms": round(max(dts) * 1000, 1),
            "VISO_DELAY_MS": params.get("VISO_DELAY_MS"),
            "VISO_POS_M_NSE": params.get("VISO_POS_M_NSE"),
            "VISO_VEL_M_NSE": params.get("VISO_VEL_M_NSE"),
        }
        if max(dts) * 1000 > max(200.0, 3.0 * pct(dts, 50) * 1000):
            add_finding("WARN", "EXTNAV", f"VISP max frame gap = {max(dts)*1000:.0f} ms (median {pct(dts,50)*1000:.1f} ms) -> check companion CPU/link jitter.")
        # VISV vs EKF delay scan
        vv_in = [v for v in vv_a if t_in0 + 0.5 <= v["TimeUS"] * 1e-6 <= t_in1 - 0.5]
        if len(vv_in) >= 20 and len(pscn_a) >= 20 and len(psce_a) >= 20:
            ts_v = [r["TimeUS"] * 1e-6 for r in vv_in]
            vvx = [r["VX"] for r in vv_in]
            vvy = [r["VY"] for r in vv_in]
            scan = []
            for sh in (-20, 0, 20, 40, 60, 80, 100, 120):
                tq = [t - sh * 1e-3 for t in ts_v]
                en = interp_series(pscn_a, "VN", tq)
                ee = interp_series(psce_a, "VE", tq)
                rn = rms([a - b for a, b in zip(vvx, en)]) * 100
                re = rms([a - b for a, b in zip(vvy, ee)]) * 100
                scan.append({"shift_ms": sh, "err_cm_s": round(math.hypot(rn, re), 2)})
            best = min(scan, key=lambda x: x["err_cm_s"])
            v_info["visv_delay_scan"] = scan
            v_info["optimal_shift_ms"] = best["shift_ms"]
            cur_delay = params.get("VISO_DELAY_MS")
            if cur_delay is not None and abs(best["shift_ms"] - cur_delay) >= 20:
                add_finding("SUGGEST", "EXTNAV", f"VISV-EKF velocity alignment peaks at ~{best['shift_ms']} ms vs current VISO_DELAY_MS={cur_delay:.0f} ms.")
        rep["extnav"] = v_info

    gps_a = [g for g in d["GPS"] if g.get("I", 0) == 0 and t_in0 <= g["TimeUS"] * 1e-6 <= t_in1]
    if gps_a:
        rep["gps"] = {
            "nsats_min": min(g.get("NSats", 0) for g in gps_a),
            "nsats_avg": round(mean([g.get("NSats", 0) for g in gps_a]), 1),
            "hdop_max": round(max(g.get("HDop", 0) for g in gps_a), 2),
            "status_min": min(g.get("Status", 0) for g in gps_a),
        }

    # Compass hard-iron offset & external compass audit (when compass yaw is active)
    if int(round(params.get("EK3_SRC1_YAW", 1))) in (1, 3):
        ofs_specs = [
            (1, "COMPASS_USE", ("COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z")),
            (2, "COMPASS_USE2", ("COMPASS_OFS2_X", "COMPASS_OFS2_Y", "COMPASS_OFS2_Z")),
            (3, "COMPASS_USE3", ("COMPASS_OFS3_X", "COMPASS_OFS3_Y", "COMPASS_OFS3_Z")),
        ]
        for idx_c, use_k, ofs_ks in ofs_specs:
            if params.get(use_k, 0) >= 1 and all(k in params for k in ofs_ks):
                vals = [params[k] for k in ofs_ks]
                if max(abs(v) for v in vals) > 600.0:
                    add_finding(
                        "WARN", "COMPASS",
                        f"Compass{idx_c} hard-iron offsets excessive ({vals[0]:.0f}, {vals[1]:.0f}, {vals[2]:.0f}; limit ±600) -> high magnetic distortion; recalibrate outdoors or switch to external compass."
                    )
        unused_ext = [
            i for i in (2, 3)
            if params.get(f"COMPASS_EXTERN{i}", 0) == 1 and params.get(f"COMPASS_USE{i}", 0) == 0
        ]
        if unused_ext and params.get("COMPASS_USE", 0) >= 1 and params.get("COMPASS_EXTERNAL", 0) != 1:
            add_finding("SUGGEST", "COMPASS", f"External compass {unused_ext} detected but disabled (COMPASS_USE*=0) while internal compass is primary -> consider enabling & calibrating external compass.")

    rf_a = [r for r in d["RFND"] if t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
    if rf_a:
        stats_c = collections.Counter(r.get("Stat", -1) for r in rf_a)
        valid_pct = 100.0 * stats_c.get(4, 0) / len(rf_a)
        rep["rangefinder"] = {
            "count": len(rf_a),
            "dist_min_m": round(min(r["Dist"] for r in rf_a), 2),
            "dist_max_m": round(max(r["Dist"] for r in rf_a), 2),
            "valid_stat4_pct": round(valid_pct, 1),
            "stat_counts": dict(stats_c),
        }
        if valid_pct < 95.0:
            non_valid = len(rf_a) - stats_c.get(4, 0)
            high_ratio = (stats_c.get(3, 0) / non_valid) if non_valid > 0 else 0.0
            posz_src = int(round(params.get("EK3_SRC1_POSZ", 1)))
            if posz_src != 2 and high_ratio >= 0.70:
                add_finding("INFO", "RFND", f"Rangefinder Stat=4 is {valid_pct:.1f}% mostly due to Stat=3 OutOfRangeHigh (high-altitude flight, EK3_SRC1_POSZ={posz_src}); normal for outdoor flights.")
            else:
                add_finding("WARN", "RFND", f"Rangefinder Stat=4 healthy ratio is {valid_pct:.1f}% (<95%) -> check mounting/max-range/surface reflection.")

    # 4. EKF3 Innovation & Bias Health
    ek4_a = [r for r in d["XKF4"] if r.get("C", 0) == ek3_prim and t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
    if not ek4_a and d["XKF4"]:
        ek4_a = [r for r in d["XKF4"] if t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
    if ek4_a:
        sv = [r["SV"] for r in ek4_a]
        sp = [r["SP"] for r in ek4_a]
        sh = [r["SH"] for r in ek4_a]
        sm = [r["SM"] for r in ek4_a]
        rep["ekf4"] = {
            "core": ek3_prim,
            "SV_p90": round(pct(sv, 90), 3), "SV_max": round(max(sv), 3),
            "SP_p90": round(pct(sp, 90), 3), "SP_max": round(max(sp), 3),
            "SH_p90": round(pct(sh, 90), 3), "SH_max": round(max(sh), 3),
            "SM_p90": round(pct(sm, 90), 3), "SM_max": round(max(sm), 3),
            "EK3_ACC_P_NSE": params.get("EK3_ACC_P_NSE"),
            "EK3_SRC1_POSXY": params.get("EK3_SRC1_POSXY"),
            "EK3_SRC1_VELXY": params.get("EK3_SRC1_VELXY"),
            "EK3_SRC1_POSZ": params.get("EK3_SRC1_POSZ"),
            "EK3_SRC1_YAW": params.get("EK3_SRC1_YAW"),
        }
        for nm, arr in (("SV(vel)", sv), ("SP(pos)", sp), ("SH(alt)", sh)):
            if max(arr) >= 1.0:
                add_finding("CRITICAL", "EKF3", f"XKF4 {nm} exceeded 1.0 (max={max(arr):.2f}, p90={pct(arr,90):.2f}) -> EKF innovation rejection occurred!")
            elif pct(arr, 90) >= 0.5:
                add_finding("WARN", "EKF3", f"XKF4 {nm} elevated (p90={pct(arr,90):.2f}, max={max(arr):.2f}) -> check sensor delay, noise params, or vibration.")
        if max(sm) >= 1.0:
            add_finding("WARN", "EKF3", f"XKF4 SM(mag) hit {max(sm):.2f} (p90={pct(sm,90):.2f}) -> magnetic interference / ground mag anomaly; recalibrate compass outdoors or disable compass yaw indoors.")
        elif pct(sm, 90) >= 0.6:
            add_finding("WARN", "EKF3", f"XKF4 SM(mag) elevated (p90={pct(sm,90):.2f}, max={max(sm):.2f}) -> check compass offsets and magnetic interference.")

    ek2_a = [r for r in d["XKF2"] if r.get("C", 0) == ek3_prim and t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
    if ek2_a:
        rep["ekf2_accel_bias"] = {
            c: {"mean": round(mean([r[c] for r in ek2_a]), 3), "std": round(std([r[c] for r in ek2_a]), 3)}
            for c in ("AX", "AY", "AZ") if c in ek2_a[0]
        }

    # 5. Attitude Inner Loop & Low-Freq Wobble FFT
    att_a = [r for r in d["ATT"] if t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
    if att_a:
        ts_a = [r["TimeUS"] * 1e-6 for r in att_a]
        dr = [r["DesRoll"] for r in att_a]
        r_ = [r["Roll"] for r in att_a]
        er = [a - b for a, b in zip(dr, r_)]
        dp = [r["DesPitch"] for r in att_a]
        p_ = [r["Pitch"] for r in att_a]
        ep = [a - b for a, b in zip(dp, p_)]
        yerr = [((r["DesYaw"] - r["Yaw"] + 180.0) % 360.0) - 180.0 for r in att_a]
        att_rep = {
            "Roll": {"mean": round(mean(r_), 2), "std": round(std(r_), 2), "err_rms": round(rms(er), 2), "err_max": round(max(abs(x) for x in er), 2)},
            "Pitch": {"mean": round(mean(p_), 2), "std": round(std(p_), 2), "err_rms": round(rms(ep), 2), "err_max": round(max(abs(x) for x in ep), 2)},
            "Yaw": {"err_rms": round(rms(yerr), 2), "err_p90": round(pct([abs(x) for x in yerr], 90), 2), "err_max": round(max(abs(x) for x in yerr), 2)},
            "fft_DesPitch": [(round(f, 2), round(a, 2)) for a, f in top_freqs_resample(ts_a, dp, 0.25, 6.0, 3)],
            "fft_ErrPitch": [(round(f, 2), round(a, 2)) for a, f in top_freqs_resample(ts_a, ep, 0.25, 6.0, 3)],
            "fft_DesRoll": [(round(f, 2), round(a, 2)) for a, f in top_freqs_resample(ts_a, dr, 0.25, 6.0, 3)],
            "fft_ErrRoll": [(round(f, 2), round(a, 2)) for a, f in top_freqs_resample(ts_a, er, 0.25, 6.0, 3)],
        }
        rep["attitude"] = att_rep

        if rms(er) > 1.2 or rms(ep) > 1.2:
            add_finding("WARN", "ATTITUDE", f"Attitude tracking error high (Roll RMS={rms(er):.2f} deg, Pitch RMS={rms(ep):.2f} deg, target <0.8 deg) -> stiffen ATC_RAT_RLL/PIT or check motor authority.")
        if rms(yerr) > 3.0:
            add_finding("WARN", "ATTITUDE", f"Yaw tracking soft (Err RMS={rms(yerr):.2f} deg, max={max(abs(x) for x in yerr):.1f} deg) -> raise ATC_RAT_YAW_P/I and ATC_ANG_YAW_P.")
        if abs(mean(p_)) > 1.5 or abs(mean(r_)) > 1.5:
            add_finding("SUGGEST", "TRIM", f"Static hover lean detected (Pitch mean={mean(p_):+.2f} deg, Roll mean={mean(r_):+.2f} deg) -> adjust battery CG or AHRS_TRIM_X/Y.")

        # Distinguish outer-loop wobble (ONLY in position-controlled modes) vs inner-loop oscillation (>2 Hz in Err)
        pos_modes = {3, 4, 5, 6, 16, 17, 22}  # AUTO/GUIDED/LOITER/RTL/POSHOLD/BRAKE/FLOWHOLD
        att_pos = [r for r in att_a if mode_at(r["TimeUS"] * 1e-6) in pos_modes]
        if len(att_pos) >= 32:
            ts_p = [r["TimeUS"] * 1e-6 for r in att_pos]
            fft_dp_pos = [(round(f, 2), round(a, 2)) for a, f in top_freqs_resample(ts_p, [r["DesPitch"] for r in att_pos], 0.25, 6.0, 3)]
            fft_dr_pos = [(round(f, 2), round(a, 2)) for a, f in top_freqs_resample(ts_p, [r["DesRoll"] for r in att_pos], 0.25, 6.0, 3)]
            if fft_dp_pos and 0.45 <= fft_dp_pos[0][0] <= 1.6 and fft_dp_pos[0][1] >= 0.75:
                f0, a0 = fft_dp_pos[0]
                add_finding("WARN", "WOBBLE", f"Outer-loop Pitch wobble at {f0:.2f} Hz (DesPitch amp={a0:.2f} deg) -> PSC_NE_VEL_P/D too aggressive for attitude bandwidth or VISO/GPS delay mismatch.")
            if fft_dr_pos and 0.45 <= fft_dr_pos[0][0] <= 1.6 and fft_dr_pos[0][1] >= 0.75:
                f0, a0 = fft_dr_pos[0]
                add_finding("WARN", "WOBBLE", f"Outer-loop Roll wobble at {f0:.2f} Hz (DesRoll amp={a0:.2f} deg) -> PSC_NE_VEL_P/D too aggressive for attitude bandwidth or VISO/GPS delay mismatch.")
        if att_rep["fft_ErrPitch"] and att_rep["fft_ErrPitch"][0][0] >= 2.2 and att_rep["fft_ErrPitch"][0][1] >= 0.5:
            f0, a0 = att_rep["fft_ErrPitch"][0]
            add_finding("WARN", "WOBBLE", f"Inner-loop Pitch oscillation at {f0:.2f} Hz (Err amp={a0:.2f} deg) -> reduce ATC_RAT_PIT_P/D or tune harmonic notch.")
        if att_rep["fft_ErrRoll"] and att_rep["fft_ErrRoll"][0][0] >= 2.2 and att_rep["fft_ErrRoll"][0][1] >= 0.5:
            f0, a0 = att_rep["fft_ErrRoll"][0]
            add_finding("WARN", "WOBBLE", f"Inner-loop Roll oscillation at {f0:.2f} Hz (Err amp={a0:.2f} deg) -> reduce ATC_RAT_RLL_P/D or tune harmonic notch.")

        # GPS course vs tilt-acceleration heading consistency check (detects compass orientation/yaw flyaway)
        if gps_a and len(att_a) >= 10:
            crs_diffs = []
            j_att = 0
            for g in gps_a:
                if g.get("Status", 0) < 3 or g.get("Spd", 0.0) < 0.45:
                    continue
                tg = g["TimeUS"] * 1e-6
                while j_att < len(att_a) - 1 and att_a[j_att + 1]["TimeUS"] * 1e-6 < tg:
                    j_att += 1
                a = att_a[j_att]
                if math.hypot(a["Roll"], a["Pitch"]) < 3.0:
                    continue
                ax_b = -math.sin(math.radians(a["Pitch"]))
                ay_b = math.sin(math.radians(a["Roll"]))
                yr = math.radians(a["Yaw"])
                an = ax_b * math.cos(yr) - ay_b * math.sin(yr)
                ae = ax_b * math.sin(yr) + ay_b * math.cos(yr)
                exp_crs = (math.degrees(math.atan2(ae, an)) + 360.0) % 360.0
                diff = abs(((g["GCrs"] - exp_crs + 180.0) % 360.0) - 180.0)
                crs_diffs.append(diff)
            if len(crs_diffs) >= 5:
                med_diff = pct(crs_diffs, 50)
                rep["gps"]["heading_mismatch_deg"] = round(med_diff, 1)
                sv_max = rep.get("ekf4", {}).get("SV_max", 0.0)
                if med_diff >= 65.0 and (sv_max >= 0.45 or len(att_pos) >= 10):
                    add_finding(
                        "CRITICAL", "COMPASS",
                        f"Severe heading/compass mismatch: GPS course deviates ~{med_diff:.0f} deg from tilt-acceleration direction (n={len(crs_diffs)}) -> Toilet-bowl / flyaway risk! Check COMPASS_ORIENT, recalibrate outdoors, or switch to external compass / GPS yaw."
                    )

    pid_rep = {}
    for k in ("PIDR", "PIDP", "PIDY"):
        rs = [r for r in d[k] if t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
        if rs:
            d_rms = rms([r["D"] for r in rs])
            pid_rep[k] = {
                "Tar_rms": round(rms([r["Tar"] for r in rs]), 3),
                "Err_rms": round(rms([r["Tar"] - r["Act"] for r in rs]), 3),
                "P_rms": round(rms([r["P"] for r in rs]), 4),
                "I_rms": round(rms([r["I"] for r in rs]), 4),
                "D_rms": round(d_rms, 4),
                "D_max": round(max(abs(r["D"]) for r in rs), 4),
            }
            if k in ("PIDR", "PIDP") and d_rms > 0.025:
                add_finding("WARN", "PID", f"{k} D-term noisy (D_rms={d_rms:.4f} > 0.025) -> motor heat risk; tighten notch/FLTD or lower D gain.")
    rep["pid"] = pid_rep

    # 6. Altitude Hold (when throttle stick centered)
    rcin_a = [r for r in d["RCIN"] if t_in0 <= r["TimeUS"] * 1e-6 <= t_in1]
    if pscd_a and rcin_a:
        ed_hold = []
        j = 0
        for r in pscd_a:
            t = r["TimeUS"] * 1e-6
            while j < len(rcin_a) - 1 and rcin_a[j + 1]["TimeUS"] * 1e-6 <= t:
                j += 1
            if abs(rcin_a[j].get("C3", 1500) - 1500) < 40:
                ed_hold.append((r["TPD"] - r["PD"]) * 100.0)
        if ed_hold:
            rep["altitude_hold"] = {
                "n": len(ed_hold),
                "err_mean_cm": round(mean(ed_hold), 2),
                "err_rms_cm": round(rms(ed_hold), 2),
                "err_p90_cm": round(pct([abs(x) for x in ed_hold], 90), 2),
                "err_max_cm": round(max(abs(x) for x in ed_hold), 2),
            }
            if rms(ed_hold) > 5.0:
                add_finding("WARN", "ALTITUDE", f"Altitude hold error elevated (RMS={rms(ed_hold):.1f} cm, max={max(abs(x) for x in ed_hold):.1f} cm) -> check RFND/BARO/PSC_D gains.")
            # Detect unused healthy rangefinder while barometer suffers ground-effect turbulence
            if "rangefinder" in rep and rep["rangefinder"]["valid_stat4_pct"] >= 95.0:
                posz = int(round(params.get("EK3_SRC1_POSZ", 1)))
                rng_use = params.get("EK3_RNG_USE_HGT", -1.0)
                if posz == 1 and rng_use <= 0:
                    balt_span = (max(r["BAlt"] for r in ct_a) - min(r["BAlt"] for r in ct_a)) if (ct_a and "BAlt" in ct_a[0]) else 0.0
                    if rms(ed_hold) > 4.0 or balt_span > 1.2:
                        add_finding(
                            "WARN", "ALTITUDE",
                            f"Healthy RangeFinder ({rep['rangefinder']['valid_stat4_pct']}%) is unused (EK3_SRC1_POSZ=1 Baro, EK3_RNG_USE_HGT={rng_use:.0f}; BAlt span={balt_span:.2f}m) -> set EK3_SRC1_POSZ=2 (indoor) or EK3_RNG_USE_HGT=70."
                        )

    # 7. Steady Hover Accuracy (EKF vs VISP truth)
    hover_segs = []
    n_psc = min(len(pscn_a), len(psce_a), len(pscd_a))
    if n_psc >= 30:
        cur = []
        for k in range(1, n_psc):
            t = pscn_a[k]["TimeUS"] * 1e-6
            m = mode_at(t)
            if m not in (4, 5, 16, 17, 22):  # GUIDED/LOITER/POSHOLD/BRAKE/FLOWHOLD
                if len(cur) >= 25:
                    hover_segs.append(cur)
                cur = []
                continue
            if (
                abs(pscn_a[k]["TPN"] - pscn_a[k - 1]["TPN"]) < 0.003
                and abs(psce_a[k]["TPE"] - psce_a[k - 1]["TPE"]) < 0.003
                and abs(pscd_a[k]["TPD"] - pscd_a[k - 1]["TPD"]) < 0.006
                and -pscd_a[k]["PD"] > 0.30
            ):
                cur.append((
                    t, -pscd_a[k]["PD"],
                    (pscn_a[k]["TPN"] - pscn_a[k]["PN"]) * 100.0,
                    (psce_a[k]["TPE"] - psce_a[k]["PE"]) * 100.0,
                    (pscd_a[k]["TPD"] - pscd_a[k]["PD"]) * 100.0,
                    pscn_a[k]["PN"] * 100.0,
                    psce_a[k]["PE"] * 100.0,
                ))
            else:
                if len(cur) >= 25:
                    hover_segs.append(cur)
                cur = []
        if len(cur) >= 25:
            hover_segs.append(cur)

    hover_rep = []
    for seg in hover_segs:
        st = [p for p in seg if p[0] >= seg[0][0] + 1.0]
        if len(st) < 15:
            st = seg
        a, b = st[0][0], st[-1][0]
        ers = [math.hypot(p[2], p[3]) for p in st]
        eds = [p[4] for p in st]
        att_h = [r for r in att_a if a <= r["TimeUS"] * 1e-6 <= b]
        entry = {
            "t0": round(a, 1), "t1": round(b, 1), "dur": round(b - a, 1),
            "alt_m": round(mean([p[1] for p in st]), 2),
            "pitch_mean": round(mean([r["Pitch"] for r in att_h]), 2) if att_h else None,
            "roll_mean": round(mean([r["Roll"] for r in att_h]), 2) if att_h else None,
            "ekf_p50_cm": round(pct(ers, 50), 2),
            "ekf_p90_cm": round(pct(ers, 90), 2),
            "ekf_max_cm": round(max(ers), 2),
            "ekf_le3cm_pct": round(100.0 * sum(1 for x in ers if x <= 3.0) / len(ers), 1),
            "alt_rms_cm": round(rms(eds), 2),
        }
        vp_h = [v for v in vp_a if a <= v["TimeUS"] * 1e-6 <= b]
        if len(vp_h) >= 15:
            vx0 = zm([v["PX"] * 100.0 for v in vp_h])
            vy0 = zm([v["PY"] * 100.0 for v in vp_h])
            vr = [math.hypot(x, y) for x, y in zip(vx0, vy0)]
            entry["visp_p50_cm"] = round(pct(vr, 50), 2)
            entry["visp_p90_cm"] = round(pct(vr, 90), 2)
            entry["visp_max_cm"] = round(max(vr), 2)
            entry["visp_le3cm_pct"] = round(100.0 * sum(1 for x in vr if x <= 3.0) / len(vr), 1)
            # Check EKF vs VISP trust ratio (regression slope)
            ts_h = [p[0] for p in st]
            pn0 = zm([p[5] for p in st])
            pe0 = zm([p[6] for p in st])
            vx_al = zm([x * 100.0 for x in interp_series(vp_h, "PX", ts_h)])
            vy_al = zm([x * 100.0 for x in interp_series(vp_h, "PY", ts_h)])
            den_n = sum(x * x for x in vx_al)
            den_e = sum(x * x for x in vy_al)
            if den_n > 1.0 and den_e > 1.0:
                sl_n = sum(x * y for x, y in zip(vx_al, pn0)) / den_n
                sl_e = sum(x * y for x, y in zip(vy_al, pe0)) / den_e
                entry["ekf_over_visp_slope"] = {"N": round(sl_n, 2), "E": round(sl_e, 2)}
                if entry["visp_p90_cm"] > entry["ekf_p90_cm"] * 1.45 and entry["visp_p90_cm"] > 4.0:
                    add_finding("WARN", "EKF_TRUST", f"Hover [{a:.0f}-{b:.0f}s]: real VISP sway p90={entry['visp_p90_cm']:.1f}cm >> EKF reported p90={entry['ekf_p90_cm']:.1f}cm -> EKF over-trusts vibrated IMU vs VISP; raise EK3_ACC_P_NSE and lower VISO_POS/VEL_M_NSE.")
        hover_rep.append(entry)
    rep["hover_segments"] = hover_rep

    # 8. Push -> Release Loiter Braking & Bounce-Back
    loit_spd, _ = get_param_compat(params, [("LOIT_SPEED_MS", 1.0), ("LOIT_SPEED", 0.01)])
    loit_acc, _ = get_param_compat(params, [("LOIT_ACC_MAX_M", 1.0), ("LOIT_ACC_MAX", 0.01)])
    loit_ang = params.get("LOIT_ANG_MAX")
    loit_brk_delay = params.get("LOIT_BRK_DELAY")
    loit_brk_acc, _ = get_param_compat(params, [("LOIT_BRK_ACC_M", 1.0), ("LOIT_BRK_ACCEL", 0.01)])
    loit_brk_jrk, _ = get_param_compat(params, [("LOIT_BRK_JRK_M", 1.0), ("LOIT_BRK_JERK", 0.01)])
    rep["loiter_params_si"] = {
        "speed_m_s": loit_spd, "acc_max_m_s2": loit_acc, "ang_max_deg": loit_ang,
        "brk_delay_s": loit_brk_delay, "brk_acc_m_s2": loit_brk_acc, "brk_jrk_m_s3": loit_brk_jrk,
        "loit_options": params.get("LOIT_OPTIONS"),
    }
    if loit_spd and loit_ang and loit_spd > 0:
        # ArduPilot loiter drag ratio ~ g*tan(ang_max)/loit_speed_ms; if > 3.5 feel becomes sluggish/rubbery
        drag_ratio = (9.81 * math.tan(math.radians(loit_ang))) / loit_spd
        rep["loiter_params_si"]["drag_ratio"] = round(drag_ratio, 2)
        if drag_ratio > 3.5:
            add_finding("WARN", "LOITER", f"LOIT_ANG_MAX={loit_ang:.1f} deg vs LOIT_SPEED={loit_spd:.2f} m/s gives high drag ratio ({drag_ratio:.2f} > 3.5) -> stick feels 'heavy/unpushable' & release overshoots.")
    if loit_brk_delay is not None and loit_brk_delay >= 0.5:
        add_finding("SUGGEST", "LOITER", f"LOIT_BRK_DELAY={loit_brk_delay:.2f} s delays braking after stick release -> causes coast + bounce-back; set 0.0-0.15 s for crisp stop.")

    cycles = []
    if rcin_a and n_psc >= 20:
        pushed = False
        t_push = 0.0
        events = []
        for r in rcin_a:
            t = r["TimeUS"] * 1e-6
            dev = max(abs(r.get("C1", 1500) - 1500), abs(r.get("C2", 1500) - 1500))
            if not pushed and dev > 50:
                pushed = True
                t_push = t
            elif pushed and dev < 25:
                pushed = False
                if t - t_push >= 0.4:
                    events.append((t_push, t))
        for idx, (tp, tr) in enumerate(events):
            t_next = events[idx + 1][0] if idx + 1 < len(events) else tr + 3.0
            t_win_end = min(tr + 2.5, t_next)
            seg = [
                (pscn_a[k]["TimeUS"] * 1e-6, pscn_a[k]["PN"], psce_a[k]["PE"], pscn_a[k]["VN"], psce_a[k]["VE"])
                for k in range(n_psc) if tp <= pscn_a[k]["TimeUS"] * 1e-6 <= t_win_end
            ]
            if len(seg) < 8:
                continue
            i_rel = min(range(len(seg)), key=lambda u: abs(seg[u][0] - tr))
            dn = seg[i_rel][1] - seg[0][1]
            de = seg[i_rel][2] - seg[0][2]
            axis = "N" if abs(dn) >= abs(de) else "E"
            ax_i = 1 if axis == "N" else 2
            vel_i = 3 if axis == "N" else 4
            sgn = 1.0 if (dn if axis == "N" else de) >= 0 else -1.0
            max_spd = max(sgn * p[vel_i] for p in seg[:i_rel + 3])
            after = seg[i_rel:]
            if len(after) < 3 or max_spd < 0.15:
                continue
            pos_rel = seg[i_rel][ax_i]
            peak_p = max(after, key=lambda p: sgn * p[ax_i])
            i_pk = after.index(peak_p)
            min_after = min(after[i_pk:], key=lambda p: sgn * p[ax_i])
            coast = sgn * (peak_p[ax_i] - pos_rel) * 100.0
            bounce = sgn * (peak_p[ax_i] - min_after[ax_i]) * 100.0
            v_bounce = None
            if vp_a:
                vp_seg = [v for v in vp_a if tr <= v["TimeUS"] * 1e-6 <= t_win_end]
                if len(vp_seg) >= 3:
                    vk = "PX" if axis == "N" else "PY"
                    v_pk = max(vp_seg, key=lambda v: sgn * v[vk])
                    vi = vp_seg.index(v_pk)
                    v_min = min(vp_seg[vi:], key=lambda v: sgn * v[vk])
                    v_bounce = round(sgn * (v_pk[vk] - v_min[vk]) * 100.0, 1)
            cycles.append({
                "t_push": round(tp, 1), "t_rel": round(tr, 1), "free_s": round(t_win_end - tr, 1),
                "axis": f"{axis}{'+' if sgn > 0 else '-'}",
                "max_spd_m_s": round(max_spd, 2),
                "coast_cm": round(coast, 1),
                "bounce_ekf_cm": round(bounce, 1),
                "bounce_visp_cm": v_bounce,
            })
        rep["push_release_cycles"] = cycles
        big_bounces = [c for c in cycles if c["bounce_ekf_cm"] >= 8.0]
        if big_bounces:
            add_finding("WARN", "LOITER", f"{len(big_bounces)}/{len(cycles)} stick-release stops bounced back >=8 cm (max {max(c['bounce_ekf_cm'] for c in cycles):.1f} cm) -> check LOIT_BRK_DELAY/ACC/JRK & PSC_NE_VEL_I.")

    return rep


def _extract_key_metrics(rep):
    """Extract scalar metrics for quantitative A/B comparison."""
    m = {}
    m["airborne_err"] = rep.get("errors", {}).get("airborne")
    if "motors" in rep:
        m["motor_spread_us"] = rep["motors"].get("avg_spread_pwm")
    if "vibration" in rep:
        prim = next((v for v in rep["vibration"].values() if v.get("is_primary")), None)
        if prim:
            m["vibe_prim_avg"] = round(max(prim["X_avg"], prim["Y_avg"], prim["Z_avg"]), 2)
            m["vibe_prim_max"] = round(max(prim["X_max"], prim["Y_max"], prim["Z_max"]), 1)
    if "ekf4" in rep:
        m["ekf_SV_p90"] = rep["ekf4"].get("SV_p90")
        m["ekf_SP_p90"] = rep["ekf4"].get("SP_p90")
    if "attitude" in rep:
        m["att_roll_rms"] = rep["attitude"]["Roll"]["err_rms"]
        m["att_pitch_rms"] = rep["attitude"]["Pitch"]["err_rms"]
        m["att_yaw_rms"] = rep["attitude"]["Yaw"]["err_rms"]
    if "pid" in rep:
        if "PIDR" in rep["pid"]:
            m["pid_roll_D_rms"] = rep["pid"]["PIDR"]["D_rms"]
        if "PIDP" in rep["pid"]:
            m["pid_pitch_D_rms"] = rep["pid"]["PIDP"]["D_rms"]
    if "altitude_hold" in rep:
        m["alt_hold_rms_cm"] = rep["altitude_hold"]["err_rms_cm"]
    if rep.get("hover_segments"):
        m["hover_ekf_p90_cm"] = round(mean([h["ekf_p90_cm"] for h in rep["hover_segments"]]), 2)
        visp_vals = [h["visp_p90_cm"] for h in rep["hover_segments"] if "visp_p90_cm" in h]
        if visp_vals:
            m["hover_visp_p90_cm"] = round(mean(visp_vals), 2)
    if rep.get("push_release_cycles"):
        m["loiter_bounce_max_cm"] = round(max(c["bounce_ekf_cm"] for c in rep["push_release_cycles"]), 1)
    return m


def print_report(rep, cmp_rep=None):
    fr_name = rep.get("frame", {}).get("name", "MULTIROTOR")
    print(f"================ ARDUPILOT {fr_name} DIAGNOSTIC: {rep['file']} ================")
    print(f"Firmware      : {rep['firmware']}")
    print(f"Frame / Motors: {fr_name} ({len(rep['motor_channels'])} motors: {rep['motor_channels']})")
    if rep["airborne"]:
        ab = rep["airborne"]
        extra = f" [selected from {len(rep.get('flights', []))} flights]" if len(rep.get("flights", [])) > 1 else ""
        print(f"Airborne      : {ab['t0']:.1f}s -> {ab['t1']:.1f}s (dur {ab['dur']:.1f}s){extra}")
    print(f"Modes         : {[(t, nm) for t, _, nm in rep['modes']]}")
    print(f"Errors        : total={rep['errors']['total']}, airborne={rep['errors']['airborne']} {rep['errors']['list'][:5] if rep['errors']['list'] else ''}")

    if cmp_rep is not None:
        print(f"\n=== PARAM DIFF ({cmp_rep['file']} -> {rep['file']}) ===")
        p1, p2 = cmp_rep["params"], rep["params"]
        diffs = 0
        for k in sorted(set(p1) | set(p2)):
            if p1.get(k) != p2.get(k) and not k.startswith(("STAT_", "INS_GYR", "BARO1_GND", "BARO2_GND", "BARO3_GND", "SIM_")):
                print(f"  {k}: {p1.get(k)} -> {p2.get(k)}")
                diffs += 1
        if diffs == 0:
            print("  (no tuning parameter changes detected)")

        m1 = _extract_key_metrics(cmp_rep)
        m2 = _extract_key_metrics(rep)
        labels = [
            ("airborne_err", "Airborne ERR", ""),
            ("motor_spread_us", "Motor PWM spread", "us"),
            ("vibe_prim_avg", "Primary IMU Vibe avg", "m/s^2"),
            ("vibe_prim_max", "Primary IMU Vibe max", "m/s^2"),
            ("ekf_SV_p90", "EKF4 SV p90", ""),
            ("ekf_SP_p90", "EKF4 SP p90", ""),
            ("att_roll_rms", "Att Roll Err RMS", "deg"),
            ("att_pitch_rms", "Att Pitch Err RMS", "deg"),
            ("att_yaw_rms", "Att Yaw Err RMS", "deg"),
            ("pid_roll_D_rms", "PIDR D_rms", ""),
            ("pid_pitch_D_rms", "PIDP D_rms", ""),
            ("alt_hold_rms_cm", "Alt Hold RMS", "cm"),
            ("hover_ekf_p90_cm", "Hover EKF p90", "cm"),
            ("hover_visp_p90_cm", "Hover VISP p90", "cm"),
            ("loiter_bounce_max_cm", "Loiter Bounce max", "cm"),
        ]
        rows = []
        for k, lbl, unit in labels:
            v1, v2 = m1.get(k), m2.get(k)
            if v1 is not None and v2 is not None:
                delta = v2 - v1
                u = f" {unit}" if unit else ""
                rows.append(f"  {lbl:22s}: {v1} -> {v2}{u} ({delta:+.3g})")
        if rows:
            print(f"\n=== METRIC A/B COMPARISON ({cmp_rep['file']} -> {rep['file']}) ===")
            for line in rows:
                print(line)

    if not rep["airborne"]:
        print("\n[No airborne segment detected]")
        return

    print("\n=== 1. POWER / MOTORS / THROTTLE ===")
    if "motors" in rep:
        m = rep["motors"]
        extra_yaw = f" | CW/CCW diff: {m['yaw_imbalance_pwm']:+.1f} us (CW={m['cw_avg_pwm']}, CCW={m['ccw_avg_pwm']})" if "yaw_imbalance_pwm" in m else ""
        print(f"  Spread across motors: {m['avg_spread_pwm']:.1f} us{extra_yaw}")
        for c, s in m["channels"].items():
            fl_s = f", floor: {s['floor_pct']}%" if s.get("floor_pct", 0) > 0 else ""
            print(f"  {c}: min={s['min']} avg={s['avg']} max={s['max']} (sat>=1900: {s['sat_pct']}%{fl_s})")
    if "throttle" in rep:
        t = rep["throttle"]
        print(f"  Throttle: ThO_avg={t['ThO_avg']}, ThH_avg={t['ThH_avg']} | MOT_THST_HOVER={t['MOT_THST_HOVER']} | INS_HNTCH_REF={t['INS_HNTCH_REF']}")
    if "battery" in rep:
        b = rep["battery"]
        print(f"  Battery : {b['volt_start']}V -> min {b['volt_min']}V -> end {b['volt_end']}V | Curr avg={b['curr_avg']}A max={b['curr_max']}A")

    print("\n=== 2. VIBRATION / MULTI-IMU / NOTCH ===")
    for imu, v in rep.get("vibration", {}).items():
        tag = " [PRIMARY]" if v["is_primary"] else ""
        print(f"  {imu}{tag}: X={v['X_avg']:.2f} (max {v['X_max']}) | Y={v['Y_avg']:.2f} (max {v['Y_max']}) | Z={v['Z_avg']:.2f} (max {v['Z_max']}) | Clip+={v['clip_inc']}")
    if rep.get("notch_params"):
        print("  Notch   :", ", ".join(f"{k}={v}" for k, v in rep["notch_params"].items()))
    if rep.get("batch_fft"):
        print("  Batch FFT (top peaks Hz / amp):")
        for k, axes in rep["batch_fft"].items():
            parts = [f"{ax}:{d_['peaks'][:2]}" for ax, d_ in axes.items()]
            print(f"    {k}: " + " | ".join(parts))
        if rep.get("notch_recommendation"):
            nr = rep["notch_recommendation"]
            print(f"  Notch Rec ({nr['source']}): INS_HNTCH_FREQ={nr['INS_HNTCH_FREQ']}, BW={nr['INS_HNTCH_BW']}, REF={nr['INS_HNTCH_REF']}, HMNCS={nr.get('INS_HNTCH_HMNCS', 3)}")

    print("\n=== 3. SENSORS (EXTNAV / GPS / RFND) ===")
    if "extnav" in rep:
        e = rep["extnav"]
        print(f"  VISP: {e['hz']} Hz (n={e['count']}, dt p50={e['dt_p50_ms']}ms, p95={e['dt_p95_ms']}ms, max={e['dt_max_ms']}ms) | VISO_DELAY_MS={e['VISO_DELAY_MS']}")
        if "visv_delay_scan" in e:
            sc = ", ".join(f"{x['shift_ms']:+d}ms:{x['err_cm_s']:.2f}" for x in e["visv_delay_scan"])
            print(f"  VISV delay scan (cm/s): {sc}  ==> best ~{e['optimal_shift_ms']} ms")
    if "gps" in rep:
        g = rep["gps"]
        print(f"  GPS : NSats avg={g['nsats_avg']} (min {g['nsats_min']}), HDop max={g['hdop_max']}, Status min={g['status_min']}")
    if "rangefinder" in rep:
        r = rep["rangefinder"]
        print(f"  RFND: n={r['count']}, dist=[{r['dist_min_m']}..{r['dist_max_m']}]m, Stat=4 healthy={r['valid_stat4_pct']}% ({r['stat_counts']})")

    print("\n=== 4. EKF3 HEALTH ===")
    if "ekf4" in rep:
        e = rep["ekf4"]
        print(f"  Core {e['core']} XKF4: SV p90={e['SV_p90']} (max {e['SV_max']}) | SP p90={e['SP_p90']} (max {e['SP_max']}) | SH p90={e['SH_p90']} (max {e['SH_max']}) | SM p90={e['SM_p90']} (max {e['SM_max']})")
        print(f"  SRC1: POSXY={e['EK3_SRC1_POSXY']} VELXY={e['EK3_SRC1_VELXY']} POSZ={e['EK3_SRC1_POSZ']} YAW={e['EK3_SRC1_YAW']} | EK3_ACC_P_NSE={e['EK3_ACC_P_NSE']}")
    if "ekf2_accel_bias" in rep:
        b = rep["ekf2_accel_bias"]
        print("  XKF2 AccBias:", ", ".join(f"{k}={v['mean']:+.3f}(std {v['std']:.3f})" for k, v in b.items()))

    print("\n=== 5. ATTITUDE INNER LOOP & PID ===")
    if "attitude" in rep:
        a = rep["attitude"]
        print(f"  Roll : mean={a['Roll']['mean']:+.2f} deg, Err_rms={a['Roll']['err_rms']:.2f} deg (max {a['Roll']['err_max']:.2f})")
        print(f"  Pitch: mean={a['Pitch']['mean']:+.2f} deg, Err_rms={a['Pitch']['err_rms']:.2f} deg (max {a['Pitch']['err_max']:.2f})")
        print(f"  Yaw  : Err_rms={a['Yaw']['err_rms']:.2f} deg, p90={a['Yaw']['err_p90']:.2f} deg (max {a['Yaw']['err_max']:.2f})")
        print(f"  FFT DesPitch={a['fft_DesPitch']} | ErrPitch={a['fft_ErrPitch']}")
        print(f"  FFT DesRoll ={a['fft_DesRoll']} | ErrRoll ={a['fft_ErrRoll']}")
    for k, v in rep.get("pid", {}).items():
        print(f"  {k}: Tar_rms={v['Tar_rms']} Err_rms={v['Err_rms']} | P={v['P_rms']} I={v['I_rms']} D={v['D_rms']} (D_max={v['D_max']})")

    print("\n=== 6. ALTITUDE & STEADY HOVER ===")
    if "altitude_hold" in rep:
        ah = rep["altitude_hold"]
        print(f"  Alt Hold (RC3 centered, n={ah['n']}): mean={ah['err_mean_cm']:+.2f}cm, rms={ah['err_rms_cm']:.2f}cm, p90={ah['err_p90_cm']:.2f}cm, max={ah['err_max_cm']:.2f}cm")
    if rep.get("hover_segments"):
        for idx, h in enumerate(rep["hover_segments"], 1):
            print(f"  Hover#{idx} [{h['t0']}-{h['t1']}s, dur={h['dur']}s, alt={h['alt_m']}m, Pitch={h['pitch_mean']}deg, Roll={h['roll_mean']}deg]:")
            print(f"    EKF : p50={h['ekf_p50_cm']}cm p90={h['ekf_p90_cm']}cm max={h['ekf_max_cm']}cm (<=3cm: {h['ekf_le3cm_pct']}%) | Alt_rms={h['alt_rms_cm']}cm")
            if "visp_p90_cm" in h:
                sl = h.get("ekf_over_visp_slope")
                sl_s = f" | EKF/VISP slope N={sl['N']} E={sl['E']}" if sl else ""
                print(f"    VISP: p50={h['visp_p50_cm']}cm p90={h['visp_p90_cm']}cm max={h['visp_max_cm']}cm (<=3cm: {h['visp_le3cm_pct']}%){sl_s}")
    else:
        print("  (No >=3s stationary hover segment in position-controlled mode)")

    print("\n=== 7. LOITER STICK PUSH -> RELEASE ===")
    lp = rep.get("loiter_params_si", {})
    print(f"  Loiter SI: speed={lp.get('speed_m_s')}m/s, ang_max={lp.get('ang_max_deg')}deg, acc={lp.get('acc_max_m_s2')}m/s2, brk_delay={lp.get('brk_delay_s')}s, brk_acc={lp.get('brk_acc_m_s2')}, brk_jrk={lp.get('brk_jrk_m_s3')}, drag_ratio={lp.get('drag_ratio')}")
    if rep.get("push_release_cycles"):
        for idx, c in enumerate(rep["push_release_cycles"], 1):
            vb = f" VISP={c['bounce_visp_cm']}cm" if c["bounce_visp_cm"] is not None else ""
            print(f"  Cycle#{idx} [{c['t_push']}->{c['t_rel']}s, free={c['free_s']}s] {c['axis']} vmax={c['max_spd_m_s']}m/s | coast={c['coast_cm']:+.1f}cm | BOUNCE EKF={c['bounce_ekf_cm']}cm{vb}")
    else:
        print("  (No push-release maneuver cycles detected)")

    print("\n=== 8. AUTOMATED FINDINGS ===")
    if not rep["findings"]:
        print("  [OK] No anomalies flagged by automated thresholds.")
    else:
        for f in rep["findings"]:
            print(f"  [{f['severity']:8s}] ({f['module']}) {f['message']}")


def main():
    ap = argparse.ArgumentParser(description="ArduPilot Quadcopter .bin Full Diagnostic")
    ap.add_argument("bin_path", help="Path to primary DataFlash .bin log")
    ap.add_argument("--compare", help="Optional baseline .bin log for parameter & metric A/B diff")
    ap.add_argument("--window", help="Optional manual time window t0,t1 in seconds")
    ap.add_argument("--flight", type=int, default=None, help="Optional 1-based flight index for multi-takeoff logs")
    ap.add_argument("--json", dest="json_out", help="Optional path to save structured JSON report")
    args = ap.parse_args()

    win = None
    if args.window:
        parts = [float(x) for x in args.window.split(",")]
        win = (parts[0], parts[1])

    rep = diagnose(args.bin_path, manual_win=win, flight_idx=args.flight)
    cmp_rep = None
    if args.compare:
        cmp_rep = diagnose(args.compare)

    print_report(rep, cmp_rep)
    if args.json_out:
        out_obj = {k: v for k, v in rep.items() if k != "params"}
        with open(args.json_out, "w", encoding="utf-8") as f:
            json.dump(out_obj, f, ensure_ascii=False, indent=2)
        print(f"\nJSON report saved to: {args.json_out}")


if __name__ == "__main__":
    main()
