#!/usr/bin/env python3
"""TASK-033 8.1: parse three v14 mode4 20/30/40deg logs and generate a local full-run HTML replay.
Usage:
  python3 tools/walk_replay.py [--run-dir DIR] [--out HTML] [--fit JSON] [--validate-only] [--json-out JSON]
Default run-dir: <mc02>/coordination/runs/20261227-MC02板1麦轮行走优化
Default out:     <run-dir>/codex_fit/full_run.html
Default fit:     <run-dir>/codex_fit/fit.json
"""
import argparse, bisect, json, math, statistics, sys
from pathlib import Path

ANGLES = [20, 30, 40]
LOG_NAMES = {d: f"logs/mode4_{d}deg_straight_walk_8s_v14_heading.log" for d in ANGLES}
EXPECTED = {
    20: {"frames": 323, "span_s": 21.656, "motion_frames": 121, "yaw_deg": 0.19, "rpm4s": 275.3, "off": "HR"},
    30: {"frames": 375, "span_s": 25.156, "motion_frames": 121, "yaw_deg": -0.06, "rpm4s": 274.1, "off": "WD"},
    40: {"frames": 420, "span_s": 28.180, "motion_frames": 121, "yaw_deg": -0.01, "rpm4s": 265.0, "off": "HR"},
}
STAGES = ["PREP", "EXTEND", "HOLD", "STRAIGHT", "FULL", "LOWER", "RECOVER", "DONE"]
RAW_TO_STAGE = {"A_PREP": "PREP", "B_CONTACT": "EXTEND", "C_PULL_LEG": "HOLD", "D_FRONT_ON": "STRAIGHT",
                "E_TRANSFER": "FULL", "F_PULL_REAR": "LOWER", "DONE": "RECOVER"}
LP_STATE_NAMES = ["IDLE", "PRECHECK", "ENABLE", "PRELOAD", "HOME", "EXTEND", "HOLD", "LOWER",
                  "UNLOAD", "DISABLING", "DONE", "FAULT"]
WHEEL_NAMES = ["RF", "LF", "LR", "RR"]
DEG = 180.0 / math.pi


def _f(x):
    return float(x)


def parse_hr_fields(f):
    return {
        "t": int(f[1]), "mode": f[2], "raw_stage": f[3], "fault": f[4], "run": f[5],
        "armed": int(f[6]), "wm": int(f[7]),
        "leg_ref0": _f(f[16]), "leg_ref1": _f(f[17]),
        "leg0": _f(f[18]), "leg1": _f(f[19]),
        "tqcmd0": _f(f[20]), "tqcmd1": _f(f[21]), "tq0": _f(f[22]), "tq1": _f(f[23]),
        "lvel0": _f(f[24]), "lvel1": _f(f[25]),
        "out": [int(f[28]), int(f[29]), int(f[30]), int(f[31])],
        "wt": [int(f[32]), int(f[33]), int(f[34]), int(f[35])],
        "wf": [_f(f[36]), _f(f[37]), _f(f[38]), _f(f[39])],
        "theta": [_f(f[40]), _f(f[41]), _f(f[42]), _f(f[43])],
        "pitch": _f(f[57]), "roll": _f(f[58]), "pitch_rate": _f(f[59]), "roll_rate": _f(f[60]),
        "yaw_rate": _f(f[61]), "imu": int(f[63]), "imu_ready": int(f[64]),
        "pitch_rel": _f(f[65]), "roll_rel": _f(f[66]), "yaw_rel": _f(f[67]), "zero": int(f[68]),
        "outer": int(f[69]), "corr": _f(f[70]),
    }


def parse_wl_fields(f, line):
    return {
        "line": line, "lp_state": int(f[1]), "x_ref": _f(f[2]),
        "lp_x0": _f(f[3]), "lp_x1": _f(f[4]), "lp_cmd0": _f(f[5]), "lp_cmd1": _f(f[6]),
        "lp_fb0": _f(f[7]), "lp_fb1": _f(f[8]), "cm_x0": _f(f[9]), "cm_x1": _f(f[10]),
        "cm_fb0": _f(f[11]), "cm_fb1": _f(f[12]), "pitch": _f(f[13]), "roll": _f(f[14]),
        "yaw": _f(f[15]), "est": _f(f[16]), "demand": _f(f[17]), "limited": _f(f[18]),
        "imu_ok": int(f[19]), "pitch_rate": _f(f[20]), "roll_rate": _f(f[21]),
        "cm_vel0": _f(f[22]), "cm_vel1": _f(f[23]), "tmos0": int(f[24]), "tmos1": int(f[25]),
        "lp_vel0": _f(f[26]), "lp_vel1": _f(f[27]), "target0": _f(f[28]), "hold_us": int(f[29]),
    }


def parse_wd_fields(f, line):
    return {
        "line": line, "mode": f[1], "stage": f[2], "gate": f[3], "lp_state": int(f[4]),
        "hold_req": int(f[5]), "hold_exp": int(f[6]), "hold_ready": int(f[7]),
        "wcmd": [_f(f[8]), _f(f[9]), _f(f[10]), _f(f[11])],
        "wfilt": [_f(f[12]), _f(f[13]), _f(f[14]), _f(f[15])],
        "raw": [int(f[16]), int(f[17]), int(f[18]), int(f[19])],
        "temp": [int(f[20]), int(f[21]), int(f[22]), int(f[23])],
        "scale": _f(f[24]), "ps": _f(f[25]), "curlim": _f(f[26]), "sat_us": int(f[27]),
    }


def parse_log(path):
    raw = path.read_bytes().decode("ascii", errors="ignore").replace("\r\n", "\n").replace("\r", "\n")
    lines = raw.split("\n")
    out = {
        "path": str(path), "lines": lines,
        "hr": [], "wl": [], "wd": [], "pw": [],
        "hr_raw": 0, "hr_invalid": 0, "wl_raw": 0, "wl_invalid": 0,
        "wd_raw": 0, "wd_invalid": 0, "pw_raw": 0,
        "partial_hr": [], "partial_wd": [], "partial_wl": [],
        "events_raw": [],
    }
    for li, line in enumerate(lines):
        if not line:
            continue
        if line.startswith("HR,"):
            out["hr_raw"] += 1
            f = line.split(",")
            if len(f) == 75:
                try:
                    rec = parse_hr_fields(f)
                    rec["line"] = li
                    out["hr"].append(rec)
                except Exception:
                    out["hr_invalid"] += 1
                    out["partial_hr"].append({"line": li, "fields": f})
            else:
                out["hr_invalid"] += 1
                out["partial_hr"].append({"line": li, "fields": f})
        elif line.startswith("WL,"):
            out["wl_raw"] += 1
            f = line.split(",")
            if len(f) == 30:
                try:
                    out["wl"].append(parse_wl_fields(f, li))
                except Exception:
                    out["wl_invalid"] += 1
                    out["partial_wl"].append({"line": li, "fields": f})
            else:
                out["wl_invalid"] += 1
                out["partial_wl"].append({"line": li, "fields": f})
        elif line.startswith("WD,"):
            out["wd_raw"] += 1
            f = line.split(",")
            if len(f) == 28:
                try:
                    out["wd"].append(parse_wd_fields(f, li))
                except Exception:
                    out["wd_invalid"] += 1
                    out["partial_wd"].append({"line": li, "fields": f})
            else:
                out["wd_invalid"] += 1
                out["partial_wd"].append({"line": li, "fields": f})
        elif line.startswith("PW,"):
            out["pw_raw"] += 1
            f = line.split(",")
            if len(f) == 23:
                try:
                    out["pw"].append({"line": li, "virtual": int(f[22]), "demand": _f(f[7]),
                                      "limited": _f(f[8]), "scale": _f(f[5])})
                except Exception:
                    pass
        elif line.startswith("#"):
            out["events_raw"].append({"line": li, "text": line.strip()})
    return out


def poly(coef, x_deg):
    u = x_deg / 40.0
    return coef[0] + coef[1] * u + coef[2] * u * u + coef[3] * u * u * u


def stage_events(parsed):
    evs = []
    for ev in parsed["events_raw"]:
        text = ev["text"]
        if text.startswith("# WALK STAGE "):
            parts = text.split()
            if len(parts) >= 4:
                name = parts[3]
                if name in STAGES:
                    evs.append({"line": ev["line"], "stage": name, "text": text})
    evs.sort(key=lambda x: x["line"])
    return evs


def stage_from_events(evs, line_no):
    # last stage event at or before line_no
    lo, hi = 0, len(evs)
    while lo < hi:
        mid = (lo + hi) // 2
        if evs[mid]["line"] <= line_no:
            lo = mid + 1
        else:
            hi = mid
    return evs[lo - 1]["stage"] if lo > 0 else None


def interpolate_hr(hr_sorted, times, t):
    if t <= times[0]:
        return (hr_sorted[0]["leg0"], hr_sorted[0]["leg1"], hr_sorted[0]["pitch_rel"])
    if t >= times[-1]:
        r = hr_sorted[-1]
        return (r["leg0"], r["leg1"], r["pitch_rel"])
    i = bisect.bisect_right(times, t) - 1
    a, b = hr_sorted[i], hr_sorted[i + 1]
    w = (t - a["t"]) / (b["t"] - a["t"]) if b["t"] > a["t"] else 0.0
    return (a["leg0"] + (b["leg0"] - a["leg0"]) * w,
            a["leg1"] + (b["leg1"] - a["leg1"]) * w,
            a["pitch_rel"] + (b["pitch_rel"] - a["pitch_rel"]) * w)


def estimate_lost(times, nominal_us):
    if len(times) < 3:
        return 0, 0.0
    diffs = sorted(b - a for a, b in zip(times, times[1:]) if b > a)
    if not diffs:
        return 0, 0.0
    med = statistics.median(diffs)
    missing = 0
    max_gap = 0
    for d in (b - a for a, b in zip(times, times[1:])):
        if d > 0:
            max_gap = max(max_gap, d)
        if d > 1.5 * med:
            missing += max(0, int(round(d / med)) - 1)
    return missing, max_gap


def build_angle_data(deg, run_dir, fit):
    parsed = parse_log(run_dir / LOG_NAMES[deg])
    evs_stage = stage_events(parsed)
    hr = parsed["hr"]
    # --- locate core contiguous WALK PREP..last valid stage (incl raw DONE/RECOVER) ---
    start_i = next((i for i, r in enumerate(hr) if r["mode"] == "WALK" and r["raw_stage"] == "A_PREP"), None)
    if start_i is None:
        raise RuntimeError(f"{deg}: no WALK A_PREP HR")
    end_i = start_i
    for i in range(start_i, len(hr)):
        r = hr[i]
        if r["mode"] == "WALK" and r["raw_stage"] in RAW_TO_STAGE:
            end_i = i
        else:
            break
    core = hr[start_i:end_i + 1]
    post = [r for r in hr[end_i + 1:] if r["line"] > hr[end_i]["line"]]
    # stage from # WALK STAGE events by line order (authoritative); fallback raw map
    for r in hr:
        s = stage_from_events(evs_stage, r["line"])
        if s is None:
            s = RAW_TO_STAGE.get(r["raw_stage"])
        r["stage"] = s
    # --- validation metrics on core ---
    t0 = core[0]["t"]
    t_end = core[-1]["t"]
    span_s = (t_end - t0) / 1e6
    motion = [r for r in core if any(abs(x) > 1 for x in r["wt"])]
    m_t0, m_t1 = motion[0]["t"], motion[-1]["t"]
    motion_s = (m_t1 - m_t0) / 1e6
    yaw_delta = (motion[-1]["yaw_rel"] - motion[0]["yaw_rel"]) * DEG
    last4 = [r for r in motion if r["t"] >= m_t0 + 4_000_000]
    avg_rpm4 = sum(sum(r["wf"]) / 4.0 for r in last4) / max(1, len(last4))
    # --- WL alignment ---
    wl = parsed["wl"]
    reset_i = next((i for i in range(1, len(wl)) if wl[i - 1]["hold_us"] > 5_000_000 and wl[i]["hold_us"] < 5_000_000), None)
    # stage transition bracket (PREP last -> first EXTEND complete HR)
    ext_i = next((i for i, r in enumerate(core) if r["stage"] == "EXTEND"), None)
    if ext_i is not None and ext_i > 0:
        t_pre, t_ext = core[ext_i - 1]["t"], core[ext_i]["t"]
    else:
        t_pre = t_ext = t0
    # HR interpolation list: all complete WALK HR from start through post (sorted by time)
    hr_sorted = sorted([r for r in hr if r["mode"] == "WALK" and r["line"] >= core[0]["line"]], key=lambda r: r["t"])
    times = [r["t"] for r in hr_sorted]
    # line-order bounds for first post-reset WL
    align = {"t_start_us": int((t_pre + t_ext) // 2), "bracket": [int(t_pre), int(t_ext)]}
    if reset_i is not None:
        wfirst = wl[reset_i]
        prev_hr = next((r for r in reversed(hr) if r["line"] < wfirst["line"] and r["t"] >= 0), None)
        next_hr = next((r for r in hr if r["line"] > wfirst["line"]), None)
        lo, hi = t_pre, t_ext
        if prev_hr is not None and next_hr is not None:
            lo2 = max(lo, prev_hr["t"] - wfirst["hold_us"])
            hi2 = min(hi, next_hr["t"] - wfirst["hold_us"])
            if lo2 <= hi2:
                lo, hi = lo2, hi2
        # optimize offset against HR leg x interpolation
        best = None
        step = max(100, (hi - lo) // 5000)
        for off in range(int(lo), int(hi) + 1, step):
            err = 0.0; n = 0; maxe = 0.0
            for j in range(reset_i, len(wl)):
                w = wl[j]
                t = off + w["hold_us"]
                if t < times[0] or t > times[-1]:
                    continue
                x0, x1, _ = interpolate_hr(hr_sorted, times, t)
                e0, e1 = abs(x0 - w["cm_x0"]), abs(x1 - w["cm_x1"])
                err += e0 * e0 + e1 * e1; n += 1
                maxe = max(maxe, e0, e1)
            if n >= 10 and (best is None or err < best[0]):
                best = (err, off, n, maxe)
        if best is not None:
            align = {"t_start_us": int(best[1]), "bracket": [int(lo), int(hi)],
                     "bracket_width_ms": round((hi - lo) / 1000.0, 3),
                     "rmse_rad": round(math.sqrt(best[0] / (2.0 * best[2])), 6),
                     "max_abs_rad": round(best[3], 5), "aligned_wl": int(best[2]),
                     "pre_reset_wl": int(reset_i)}
        # assign absolute times to WL from reset onward
        for j in range(reset_i, len(wl)):
            w = wl[j]
            w["t"] = align["t_start_us"] + w["hold_us"]
            w["rel"] = (w["t"] - t0) / 1e6
            w["aligned"] = True
        for j in range(0, reset_i):
            wl[j]["aligned"] = False
    # --- WD pairing with WL by line order ---
    wl_by_line = sorted(wl, key=lambda w: w["line"])
    wl_lines = [w["line"] for w in wl_by_line]
    wd_paired = 0; wd_timed = 0
    for wd in parsed["wd"]:
        pos = bisect.bisect_left(wl_lines, wd["line"])
        chosen = None
        if pos < len(wl_by_line):
            c = wl_by_line[pos]
            if c["line"] - wd["line"] <= 4:
                chosen = c
        if chosen is None and pos > 0:
            c = wl_by_line[pos - 1]
            if wd["line"] - c["line"] <= 4:
                chosen = c
        if chosen is not None:
            wd_paired += 1
            if chosen.get("aligned") and "t" in chosen:
                wd["t"] = chosen["t"]; wd["rel"] = chosen["rel"]; wd_timed += 1
    # --- STAGE / WD / WL cross checks ---
    stage_match = 0; stage_mismatch = 0; stage_mismatch_list = []
    for r in core + post:
        s_ev = stage_from_events(evs_stage, r["line"])
        s_raw = RAW_TO_STAGE.get(r["raw_stage"])
        if s_raw is not None and s_ev is not None:
            if s_raw == s_ev: stage_match += 1
            else:
                stage_mismatch += 1
                if len(stage_mismatch_list) < 5:
                    stage_mismatch_list.append([r["line"], r["raw_stage"], s_ev])
    wd_match = 0; wd_mismatch = 0
    for wd in parsed["wd"]:
        if wd["mode"] == "WALK" and wd["stage"] in STAGES:
            s_ev = stage_from_events(evs_stage, wd["line"])
            if s_ev is not None:
                if s_ev == wd["stage"]: wd_match += 1
                else: wd_mismatch += 1
    lp_ok = 0; lp_total = 0
    allowed = {"PREP": {0, 1, 2, 3, 4, 5, 6, 10}, "EXTEND": {0, 1, 2, 3, 4, 5, 6, 10},
               "HOLD": {5, 6}, "STRAIGHT": {6}, "FULL": {6}, "LOWER": {6, 7, 8, 9, 10},
               "RECOVER": {7, 8, 9, 10}, "DONE": {10}}
    for w in wl:
        s_ev = stage_from_events(evs_stage, w["line"])
        if s_ev in allowed:
            lp_total += 1
            if w["lp_state"] in allowed[s_ev]:
                lp_ok += 1
    # --- core derived data: baseline, fit ---
    base_x0, base_x1 = core[0]["leg0"], core[0]["leg1"]
    base_pitch_deg = core[0]["pitch_rel"] * DEG
    pitch_coef = fit["curves"]["pitch_extend_delta_deg"]["coef_ascending"] if "pitch_extend_delta_deg" in fit["curves"] else fit["curves"]["extend_pitch_delta_deg"]["coef_ascending"]
    pitch_low_coef = fit["curves"]["lower_pitch_delta_deg"]["coef_ascending"]
    tq_ext_L = fit["curves"]["extend_left_Nm"]["coef_ascending"]
    tq_ext_R = fit["curves"]["extend_right_Nm"]["coef_ascending"]
    tq_low_L = fit["curves"]["lower_left_Nm"]["coef_ascending"]
    tq_low_R = fit["curves"]["lower_right_Nm"]["coef_ascending"]

    def fill_frame(r, is_post):
        t_abs = r["t"]
        x0 = r["leg0"] - base_x0
        x1 = r["leg1"] - base_x1
        extL, extR = x0 * DEG, x1 * DEG
        ext = 0.5 * (extL + extR)
        st = r["stage"]
        branch = None
        if st in ("EXTEND", "HOLD", "STRAIGHT", "FULL"):
            branch = "extend"
        elif st in ("LOWER", "RECOVER", "DONE"):
            branch = "lower"
        elif st == "PREP":
            branch = "extend"  # near 0; fit valid 0..40
        if branch == "extend":
            pc = pitch_coef; tqLc, tqRc = tq_ext_L, tq_ext_R
        elif branch == "lower":
            pc = pitch_low_coef; tqLc, tqRc = tq_low_L, tq_low_R
        else:
            pc = None; tqLc = tqRc = None
        fit_delta = None; fit_abs = None
        if pc is not None and 0.0 <= ext <= 40.0:
            fit_delta = poly(pc, ext)
            fit_abs = base_pitch_deg + fit_delta
        tfitL = tfitR = None
        if branch is not None and 5.0 <= ext <= 38.0 and 0.5 * (abs(r["lvel0"]) + abs(r["lvel1"])) > 0.04:
            tfitL = poly(tqLc, ext)
            tfitR = poly(tqRc, ext)
        return {
            "t": t_abs, "rel": round((t_abs - t0) / 1e6, 5), "stage": st, "raw_stage": r["raw_stage"],
            "mode": r["mode"], "wm": r["wm"], "fault": r["fault"], "run": r["run"], "armed": r["armed"],
            "leg0": round(r["leg0"], 5), "leg1": round(r["leg1"], 5),
            "extL": round(extL, 3), "extR": round(extR, 3), "ext": round(ext, 3),
            "tq0": round(r["tq0"], 3), "tq1": round(r["tq1"], 3),
            "lvel0": round(r["lvel0"], 4), "lvel1": round(r["lvel1"], 4),
            "wt": r["wt"], "wf": [round(x, 1) for x in r["wf"]], "out": r["out"],
            "theta": [round(x, 4) for x in r["theta"]],
            "pitch": round(r["pitch_rel"], 5), "pitch_delta": round((r["pitch_rel"] - core[0]["pitch_rel"]) * DEG, 3),
            "pitch_fit_delta": None if fit_delta is None else round(fit_delta, 3),
            "pitch_fit_abs": None if fit_abs is None else round(fit_abs, 3),
            "roll": round(r["roll_rel"], 5), "yaw": round(r["yaw_rel"], 5),
            "yaw_delta": round((r["yaw_rel"] - core[0]["yaw_rel"]) * DEG, 3),
            "outer": r["outer"], "corr": round(r["corr"], 5), "imu": r["imu"], "zero": r["zero"],
            "tfitL": None if tfitL is None else round(tfitL, 3),
            "tfitR": None if tfitR is None else round(tfitR, 3),
            "post": bool(is_post), "line": r["line"],
        }

    frames = [fill_frame(r, False) for r in core] + [fill_frame(r, True) for r in post]
    frames.sort(key=lambda x: x["rel"])
    # "保持时保留上一阶段的预测值"：HOLD/STRAIGHT/FULL(或越界时)沿用同分支最近一次有效俯仰拟合，
    # 避免40°实测伸展略超40.0°时保持段拟合线消失；力矩拟合仍严格仅在5-38°运动段给出。
    last_fit = {"extend": None, "lower": None}
    for fr in frames:
        st = fr["stage"]
        branch = "extend" if st in ("PREP", "EXTEND", "HOLD", "STRAIGHT", "FULL") else ("lower" if st in ("LOWER", "RECOVER", "DONE") else None)
        if branch is None:
            continue
        if fr["pitch_fit_delta"] is not None:
            last_fit[branch] = fr["pitch_fit_delta"]
        elif last_fit[branch] is not None:
            fr["pitch_fit_delta"] = last_fit[branch]
            fr["pitch_fit_abs"] = round(base_pitch_deg + last_fit[branch], 3)
    # aligned WL payload
    wl_out = []
    for w in wl:
        if w.get("aligned") and "rel" in w:
            wl_out.append({
                "rel": round(w["rel"], 5), "lp_state": w["lp_state"],
                "lp_state_name": LP_STATE_NAMES[w["lp_state"]] if 0 <= w["lp_state"] < len(LP_STATE_NAMES) else "?",
                "x_ref": round(w["x_ref"], 4), "x_ref_deg": round(w["x_ref"] * DEG, 2),
                "target_deg": round(w["x_ref"] * DEG, 2),
                "cmd0": round(w["lp_cmd0"], 3), "cmd1": round(w["lp_cmd1"], 3),
                "fb0": round(w["lp_fb0"], 3), "fb1": round(w["lp_fb1"], 3),
                "cm_x0": round(w["cm_x0"], 4), "cm_x1": round(w["cm_x1"], 4),
                "pitch": round(w["pitch"], 5), "yaw": round(w["yaw"], 5),
                "est": round(w["est"], 3), "demand": round(w["demand"], 3), "limited": round(w["limited"], 3),
                "imu_ok": w["imu_ok"], "tmos0": w["tmos0"], "tmos1": w["tmos1"],
                "lp_vel0": round(w["lp_vel0"], 4), "lp_vel1": round(w["lp_vel1"], 4),
            })
    wl_out.sort(key=lambda x: x["rel"])
    # --- partial OFF records (only after core end; ignore boot/preamble corrupt lines) ---
    off = None
    core_last_line = core[-1]["line"]
    post_last_line = post[-1]["line"] if post else core_last_line
    for p in parsed["partial_hr"]:
        f = p["fields"]
        if p["line"] > post_last_line and len(f) >= 3 and f[2] == "OFF":
            ts = None
            try: ts = int(f[1])
            except Exception: pass
            off = {"kind": "HR truncated", "timestamp_us": ts,
                   "time_unknown": ts is None, "mode": f[2], "stage": f[3] if len(f) > 3 else "?",
                   "fields_present": len(f), "fields_total": 75, "line": p["line"],
                   "prefix": ",".join(f[:min(12, len(f))])}
    if off is None:
        for p in parsed["partial_wd"]:
            f = p["fields"]
            if p["line"] > post_last_line and len(f) >= 2 and f[1] == "OFF":
                off = {"kind": "WD truncated", "timestamp_us": None,
                       "time_unknown": True, "mode": f[1], "stage": f[2] if len(f) > 2 else "?",
                       "fields_present": len(f), "fields_total": 28, "line": p["line"],
                       "prefix": ",".join(f[:min(12, len(f))])}
    if off is None:
        for p in parsed["partial_wd"]:
            f = p["fields"]
            if len(f) >= 2 and f[1] == "OFF" and p["line"] >= core_last_line:
                off = {"kind": "WD truncated", "timestamp_us": None,
                       "time_unknown": True, "mode": f[1], "stage": f[2] if len(f) > 2 else "?",
                       "fields_present": len(f), "fields_total": 28, "line": p["line"],
                       "prefix": ",".join(f[:min(12, len(f))])}
    if off is None:
        # fallback: no partial; check full HR OFF
        for r in hr:
            if r["mode"] == "OFF" and r["line"] > hr[end_i]["line"]:
                off = {"kind": "HR complete", "timestamp_us": r["t"], "time_unknown": False,
                       "mode": r["mode"], "stage": r["raw_stage"], "fields_present": 75,
                       "fields_total": 75, "line": r["line"], "prefix": "HR,...OFF"}
                break
    last_frame_rel = frames[-1]["rel"] if frames else 0.0
    if off is not None and not off.get("time_unknown") and off.get("timestamp_us"):
        off["rel"] = round((off["timestamp_us"] - t0) / 1e6, 5)
    elif off is not None:
        off["rel"] = round(last_frame_rel, 5)
    duration = max(last_frame_rel, (off.get("rel", 0.0) if off else 0.0) if off else 0.0)
    # --- events ---
    timed_by_line = []
    for r in hr:
        if r["line"] >= core[0]["line"]:
            timed_by_line.append((r["line"], r["t"], "HR"))
    for w in wl_out:
        # recover absolute from rel
        pass
    for w in wl:
        if w.get("aligned") and "t" in w:
            timed_by_line.append((w["line"], w["t"], "WL"))
    for wd in parsed["wd"]:
        if "t" in wd:
            timed_by_line.append((wd["line"], wd["t"], "WD"))
    # keep one per line and sort
    seen = set(); tl = []
    for item in sorted(timed_by_line):
        if item[0] not in seen:
            seen.add(item[0]); tl.append(item)
    tlines = [x[0] for x in tl]
    events = []

    def event_bounds(line):
        pos = bisect.bisect_left(tlines, line)
        prev = tl[pos - 1] if pos > 0 else None
        nxt = tl[pos] if pos < len(tl) else None
        return prev, nxt

    event_start_line = core[0]["line"] - 30
    for ev in parsed["events_raw"]:
        line = ev["line"]; text = ev["text"]
        if line < event_start_line:
            continue
        if not (text.startswith("# WALK") or text.startswith("# OUTER") or text.startswith("# RESET") or text.startswith("# CONFIRM")):
            continue
        prev, nxt = event_bounds(line)
        tlo = prev[1] if prev else None; thi = nxt[1] if nxt else None
        te = None
        if tlo is not None and thi is not None:
            te = (tlo + thi) // 2
        elif tlo is not None:
            te = tlo
        elif thi is not None:
            te = thi
        etype = "event"; stage = None
        if text.startswith("# WALK STAGE "):
            etype = "stage"; parts = text.split(); stage = parts[3] if len(parts) > 3 else None
        elif "LEG START" in text: etype = "leg_start"
        elif "LOWER/STOP" in text: etype = "lower_req"
        elif "DISABLE ENQ" in text: etype = "disable_enq"
        elif "DISABLE TX" in text: etype = "disable_tx"
        elif "LEG GEAR" in text: etype = "gear"
        elif text.startswith("# OUTER"): etype = "outer"
        elif text.startswith("# RESET"): etype = "reset"
        events.append({"line": line, "text": text, "type": etype, "stage": stage,
                       "t_est_us": te, "t_lo_us": tlo, "t_hi_us": thi,
                       "rel": None if te is None else round((te - t0) / 1e6, 5),
                       "time_known": te is not None})
    # add OFF event
    if off is not None:
        ev = {"line": off["line"], "type": "off", "stage": "OFF",
              "text": f"OFF（{off['kind']}，{off['fields_present']}/{off['fields_total']}字段，缺失字段未知）",
              "fields_present": off["fields_present"], "fields_total": off["fields_total"],
              "truncated": True, "time_unknown": bool(off.get("time_unknown"))}
        if not off.get("time_unknown") and off.get("timestamp_us"):
            ev.update({"t_est_us": off["timestamp_us"], "t_lo_us": off["timestamp_us"],
                       "t_hi_us": off["timestamp_us"], "rel": off.get("rel"), "time_known": True})
        else:
            ev.update({"t_est_us": None, "t_lo_us": None, "t_hi_us": None,
                       "rel": off.get("rel"), "time_known": False})
        events.append(ev)
    events.sort(key=lambda e: (e["line"]))
    # stage times for jump buttons: first frame per stage, fallback event bounds
    stage_times = {}
    for fr in frames:
        st = fr["stage"]
        if st and st not in stage_times:
            stage_times[st] = fr["rel"]
    for e in events:
        if e["type"] == "stage" and e["stage"] and e["stage"] not in stage_times and e["rel"] is not None:
            stage_times[e["stage"]] = e["rel"]
    if off is not None:
        stage_times["OFF"] = off.get("rel", duration)
    # for stages without frame/event time, find any event text matching (already stage events)
    # --- lost / gap stats ---
    core_times = [r["t"] for r in core]
    hr_missing, hr_maxgap = estimate_lost(core_times, 66667)
    wl_times = sorted(w["t"] for w in wl if w.get("aligned") and "t" in w)
    wl_missing, wl_maxgap = estimate_lost(wl_times, 200000) if len(wl_times) > 1 else (0, 0)
    wd_times = sorted(wd["t"] for wd in parsed["wd"] if "t" in wd)
    wd_missing, wd_maxgap = estimate_lost(wd_times, 200000) if len(wd_times) > 1 else (0, 0)
    # validation checks
    exp = EXPECTED[deg]
    checks = []
    def add_check(name, actual, expected, ok, extra=""):
        checks.append({"name": name, "actual": actual, "expected": expected, "ok": bool(ok), "extra": extra})
    add_check("核心HR帧数", len(core), exp["frames"], len(core) == exp["frames"])
    add_check("核心跨度(s)", round(span_s, 3), exp["span_s"], abs(span_s - exp["span_s"]) <= 0.002)
    add_check("运动段HR帧数", len(motion), exp["motion_frames"], len(motion) == exp["motion_frames"])
    add_check("偏航变化(°)", round(yaw_delta, 2), exp["yaw_deg"], abs(yaw_delta - exp["yaw_deg"]) <= 0.02)
    add_check("后4秒四轮均速(rpm)", round(avg_rpm4, 1), exp["rpm4s"], abs(avg_rpm4 - exp["rpm4s"]) <= 0.5)
    off_kind_ok = off is not None and off["kind"].startswith(exp["off"])
    add_check("OFF截断记录类型", off["kind"] if off else "无", exp["off"], off_kind_ok)
    virtual = any(p["virtual"] == 1 for p in parsed["pw"])
    return {
        "angle": deg, "file": LOG_NAMES[deg], "virtual": virtual,
        "frames": frames, "wl": wl_out,
        "offsets": {"t0_us": t0, "core_end_us": t_end, "duration_s": round(duration, 5),
                    "core_span_s": round(span_s, 3), "motion_span_s": round(motion_s, 3)},
        "base": {"x0": round(base_x0, 5), "x1": round(base_x1, 5),
                 "pitch_deg": round(base_pitch_deg, 3)},
        "off": off, "events": events, "stage_times": stage_times,
        "counts": {
            "hr_raw": parsed["hr_raw"], "hr_complete": len(parsed["hr"]), "hr_invalid": parsed["hr_invalid"],
            "core_frames": len(core), "post_frames": len(post),
            "wl_raw": parsed["wl_raw"], "wl_valid": len(parsed["wl"]), "wl_invalid": parsed["wl_invalid"],
            "wl_aligned": len(wl_out), "wd_raw": parsed["wd_raw"], "wd_valid": len(parsed["wd"]),
            "wd_invalid": parsed["wd_invalid"], "wd_paired": wd_paired, "wd_timed": wd_timed,
            "lost_hr_est": hr_missing, "max_gap_hr_ms": round(hr_maxgap / 1000.0, 1),
            "lost_wl_est": wl_missing, "max_gap_wl_ms": round(wl_maxgap / 1000.0, 1),
            "lost_wd_est": wd_missing, "max_gap_wd_ms": round(wd_maxgap / 1000.0, 1),
        },
        "alignment": align,
        "crosscheck": {"stage_match": stage_match, "stage_mismatch": stage_mismatch,
                       "stage_mismatch_list": stage_mismatch_list,
                       "wd_stage_match": wd_match, "wd_stage_mismatch": wd_mismatch,
                       "wl_lp_consistent": lp_ok, "wl_lp_total": lp_total},
        "fit": {"coefs": {
                    "extend_pitch_delta_deg": pitch_coef, "lower_pitch_delta_deg": pitch_low_coef,
                    "extend_left_Nm": tq_ext_L, "extend_right_Nm": tq_ext_R,
                    "lower_left_Nm": tq_low_L, "lower_right_Nm": tq_low_R},
                "ranges": {"pitch": [0, 40], "torque": [5, 38]},
                "note": "pitch = start_pitch_rel_deg + poly(u), u=mean_actual_extension_deg/40; extend for EXTEND/HOLD/STRAIGHT/FULL, lower for LOWER/RECOVER/DONE; torque only 5-38deg & mean|leg vel|>0.04rad/s"},
        "validation": checks,
        "metrics": {"motion_frames": len(motion), "yaw_delta_deg": round(yaw_delta, 2),
                    "rpm4s": round(avg_rpm4, 2), "span_s": round(span_s, 3),
                    "motion_s": round(motion_s, 2),
                    "max_abs_yaw_deg": round(max(abs(r["yaw_rel"] - motion[0]["yaw_rel"]) * DEG for r in motion), 2),
                    "rim_mm": [round((core[-1]["theta"][j] - core[0]["theta"][j]) * 75.0, 1) for j in range(4)]},
    }


def main():
    here = Path(__file__).resolve()
    default_run = here.parents[3] / "coordination" / "runs" / "20261227-MC02板1麦轮行走优化"
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run-dir", type=Path, default=default_run)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--fit", type=Path, default=None)
    ap.add_argument("--validate-only", action="store_true")
    ap.add_argument("--json-out", type=Path, default=None)
    args = ap.parse_args()
    run_dir = args.run_dir
    fit_path = args.fit or (run_dir / "codex_fit" / "fit.json")
    out_path = args.out or (run_dir / "codex_fit" / "full_run.html")
    if not fit_path.exists():
        print(f"missing fit.json: {fit_path}", file=sys.stderr); sys.exit(2)
    fit = json.loads(fit_path.read_text(encoding="utf-8"))
    data = {}
    all_ok = True
    for deg in ANGLES:
        d = build_angle_data(deg, run_dir, fit)
        data[str(deg)] = d
        c = d["counts"]; a = d["alignment"]; m = d["metrics"]
        print(f"[{deg}deg] core_hr={c['core_frames']} post={c['post_frames']} span={m['span_s']:.3f}s "
              f"motion={c['motion_frames'] if 'motion_frames' in c else m['motion_frames']} yaw={m['yaw_delta_deg']:+.2f}deg "
              f"rpm4s={m['rpm4s']:.1f} rim={m['rim_mm']} OFF={d['off']['kind'] if d['off'] else None}")
        print(f"        HR raw/complete/invalid={c['hr_raw']}/{c['hr_complete']}/{c['hr_invalid']} "
              f"WL={c['wl_raw']}/{c['wl_valid']}/{c['wl_invalid']} aligned={c['wl_aligned']} "
              f"WD={c['wd_raw']}/{c['wd_valid']}/{c['wd_invalid']} paired={c['wd_paired']} timed={c['wd_timed']}")
        print(f"        lost_est HR={c['lost_hr_est']} maxgap={c['max_gap_hr_ms']}ms WL={c['lost_wl_est']} maxgap={c['max_gap_wl_ms']}ms; "
              f"WL start_offset={a['t_start_us']} bracket={a['bracket']} width={a.get('bracket_width_ms')}ms "
              f"rmse={a.get('rmse_rad')}rad max={a.get('max_abs_rad')}rad")
        print(f"        crosscheck stage={d['crosscheck']['stage_match']}/{d['crosscheck']['stage_mismatch']} "
              f"WD={d['crosscheck']['wd_stage_match']}/{d['crosscheck']['wd_stage_mismatch']} "
              f"WL-LP={d['crosscheck']['wl_lp_consistent']}/{d['crosscheck']['wl_lp_total']}")
        for ch in d["validation"]:
            print(f"        {'PASS' if ch['ok'] else 'FAIL'} {ch['name']}: actual={ch['actual']} expected={ch['expected']}")
            if not ch["ok"]: all_ok = False
    if args.json_out:
        args.json_out.write_text(json.dumps(data, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
        print("wrote", args.json_out)
    if args.validate_only:
        sys.exit(0 if all_ok else 1)
    # placeholder HTML replaced below
    html = build_html(data)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(html, encoding="utf-8")
    print("wrote", out_path)
    sys.exit(0 if all_ok else 1)


HTML_TEMPLATE = r'''<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MC02 模式4 伸腿直行全程回放</title>
<style>
:root{
  --bg:#0a1020; --bg2:#0f1730; --panel:#111b33; --panel2:#17233f; --line:#2a3b5e;
  --text:#e8f0ff; --muted:#90a4c7; --dim:#63789c;
  --cyan:#38bdf8; --orange:#fb923c; --blue:#60a5fa; --green:#34d399; --purple:#b48cff;
  --red:#f87171; --yellow:#fbbf24; --pink:#f472b6;
  --mono:ui-monospace,SFMono-Regular,Menlo,Consolas,"Liberation Mono",monospace;
  --sans:system-ui,-apple-system,"Segoe UI","PingFang SC","Microsoft YaHei",sans-serif;
}
*{box-sizing:border-box}
html,body{margin:0;padding:0;background:linear-gradient(180deg,#0a1020 0%,#0c1428 60%,#0a1020 100%);color:var(--text);font-family:var(--sans);font-size:14px;line-height:1.45}
body{min-height:100vh}
.topbar{display:flex;justify-content:space-between;gap:16px;align-items:flex-start;padding:18px 22px 10px;border-bottom:1px solid rgba(90,120,180,.18);flex-wrap:wrap}
h1{margin:0;font-size:20px;letter-spacing:.2px}
h2{margin:0;font-size:14px;color:#dbe7ff;letter-spacing:.2px}
.sub{color:var(--muted);font-size:12px;margin-top:3px}
.badges{display:flex;gap:8px;flex-wrap:wrap;justify-content:flex-end}
.badge{display:inline-flex;align-items:center;gap:6px;padding:4px 9px;border-radius:999px;background:#13213d;border:1px solid #2c4471;font-size:12px;color:#cfe0ff;white-space:nowrap}
.badge.warn{background:#3a2412;border-color:#9a5b22;color:#ffd49a}
.badge.good{background:#0d3328;border-color:#1c6b55;color:#9ef0cf}
.badge.bad{background:#3a1720;border-color:#8f2d3c;color:#ffb3bd}
main{padding:14px 22px 28px;max-width:1500px;margin:0 auto}
.panel{background:rgba(17,27,51,.88);border:1px solid rgba(72,102,158,.35);border-radius:12px;padding:14px;box-shadow:0 8px 24px rgba(0,0,0,.18)}
.controls{padding:12px 14px;margin-bottom:10px}
.row{display:flex;align-items:center;gap:10px;flex-wrap:wrap}
.seg{display:inline-flex;background:#0c1429;border:1px solid #2a3d63;border-radius:10px;padding:3px;gap:3px}
.seg button{background:transparent;border:0;color:#a9bde0;padding:6px 14px;border-radius:8px;cursor:pointer;font-size:13px;font-weight:600}
.seg button.active{background:#24446f;color:#fff;box-shadow:inset 0 0 0 1px #3b67a5}
.btn{background:#162440;color:#cfe0ff;border:1px solid #334d7d;border-radius:9px;padding:7px 12px;cursor:pointer;font-size:13px}
.btn:hover{background:#1c2e51}
.btn.primary{background:#1f5fa8;border-color:#3f8ad8;color:#fff;min-width:76px}
.btn.small{padding:4px 8px;font-size:12px}
.field{color:var(--muted);font-size:12px;display:inline-flex;align-items:center;gap:6px}
select{background:#0d1730;color:#dce8ff;border:1px solid #334d7d;border-radius:7px;padding:5px 7px;font-size:12px}
.check{display:inline-flex;align-items:center;gap:6px;color:var(--muted);font-size:12px;cursor:pointer}
.mono{font-family:var(--mono);font-variant-numeric:tabular-nums}
.big{font-size:14px;color:#e8f2ff;font-weight:600;margin-left:auto}
.timeline-row{margin-top:10px;display:flex;align-items:center;gap:10px}
input[type=range]{flex:1;accent-color:#4c9aff;height:22px;cursor:pointer}
.stages{display:flex;gap:5px;flex-wrap:wrap;margin-top:7px;align-items:center}
.stages .lab{font-size:11px;color:var(--dim);margin-right:2px}
.stage-btn{font-size:11px;padding:3px 8px;border-radius:999px;border:1px solid #314b79;background:#101c34;color:#a9c0e6;cursor:pointer}
.stage-btn:hover{background:#19294a}
.stage-btn.active{background:#1f5fa8;border-color:#5aa4e8;color:#fff}
.stage-btn.off{color:#ffc4cc;border-color:#7e3340}
.stage-btn:disabled{opacity:.35;cursor:not-allowed}
.warn-strip{margin:0 0 10px;padding:8px 12px;border-radius:9px;background:rgba(120,66,18,.28);border:1px solid rgba(220,140,55,.42);color:#ffd6a4;font-size:12px}
.grid-top{display:grid;grid-template-columns:minmax(320px,1fr) minmax(420px,1.35fr);gap:12px;margin-bottom:12px}
.panel-head{display:flex;align-items:center;justify-content:space-between;gap:8px;margin-bottom:8px;flex-wrap:wrap}
.hint{font-size:11px;color:var(--dim)}
#sideSvg{width:100%;height:auto;display:block;background:radial-gradient(ellipse at 50% 75%,rgba(37,62,107,.25),transparent 65%);border:1px solid rgba(62,88,140,.28);border-radius:10px}
.unknown-note{font-size:11px;color:var(--muted);margin-top:6px;display:flex;gap:10px;flex-wrap:wrap}
.unknown-note span{background:#0e1930;border:1px dashed #334b78;border-radius:6px;padding:2px 6px}
.readouts .readout-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
.card{background:#0f1931;border:1px solid #263b63;border-radius:9px;padding:8px 10px;min-height:60px}
.card.wide{grid-column:1/-1}
.card .k{font-size:11px;color:var(--muted);letter-spacing:.2px}
.card .v{font-size:14px;font-weight:650;margin-top:2px;color:#eef5ff;font-family:var(--mono);font-size:13px}
.card .s{font-size:11px;color:var(--muted);margin-top:2px;font-family:var(--mono)}
.card.warnish{border-color:#6b4b24;background:#1b1b24}
.stage-badge{display:inline-flex;align-items:center;padding:4px 11px;border-radius:999px;font-size:12px;font-weight:700;letter-spacing:.4px;background:#1b3f6b;border:1px solid #3a79bd;color:#e8f4ff}
.wheel-table{width:100%;border-collapse:collapse;font-size:12px;font-family:var(--mono)}
.wheel-table th{color:var(--muted);font-weight:500;text-align:right;padding:3px 4px;border-bottom:1px solid #2b4169}
.wheel-table th:first-child{text-align:left}
.wheel-table td{padding:3px 4px;text-align:right;border-bottom:1px dashed rgba(70,98,148,.25)}
.wheel-table td:first-child{text-align:left}
.dot{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:5px;vertical-align:middle}
.charts{display:grid;grid-template-columns:1fr;gap:10px}
.chart-card{background:#0d172e;border:1px solid #263b63;border-radius:10px;padding:8px 10px 6px}
.chart-title{font-size:12px;color:#d8e6ff;display:flex;justify-content:space-between;gap:8px;align-items:center;flex-wrap:wrap}
.chart-title .unit{color:var(--dim);font-weight:400;font-size:11px}
.chart-card canvas{width:100%;display:block;height:215px;cursor:crosshair;margin-top:4px}
.chart-card.tall canvas{height:245px}
.legend{display:flex;flex-wrap:wrap;gap:4px 10px;margin-top:3px;font-size:11px;color:var(--muted)}
.legend .li{display:inline-flex;align-items:center;gap:4px;white-space:nowrap}
.legend .sw{display:inline-block;width:16px;height:0;border-top:2px solid currentColor}
.legend .sw.dash{border-top-style:dashed}
.legend .sw.dot{border-top-style:dotted}
.grid-bottom{display:grid;grid-template-columns:1.05fr .95fr;gap:12px;margin-top:12px}
.event-list{max-height:280px;overflow:auto;border:1px solid #243a60;border-radius:9px;background:#0c162d}
.event-item{display:flex;gap:8px;align-items:flex-start;padding:5px 8px;border-bottom:1px solid rgba(55,80,125,.25);font-size:11.5px;cursor:pointer}
.event-item:hover{background:#12213d}
.event-item.active{background:#173158;box-shadow:inset 3px 0 0 #4c9aff}
.et-tag{flex:0 0 auto;padding:1px 5px;border-radius:4px;background:#18304f;color:#9cc6f5;font-size:10px;font-family:var(--mono);margin-top:1px}
.et-tag.stage{background:#1b3d2f;color:#9be3c5}
.et-tag.off{background:#3d1b25;color:#ffbdc7}
.et-tag.warn{background:#3d2b16;color:#ffd195}
.et-main{flex:1;word-break:break-word;color:#cbdaf4}
.et-time{flex:0 0 auto;color:var(--dim);font-size:10.5px;font-family:var(--mono);text-align:right;white-space:pre-line;line-height:1.35}
.checks{width:100%;border-collapse:collapse;font-size:11.5px;font-family:var(--mono)}
.checks td{padding:3px 4px;border-bottom:1px dashed rgba(70,98,148,.25)}
.checks td:nth-child(2),.checks td:nth-child(3){text-align:right}
.pass{color:#7ee8bd}.fail{color:#ff8e9d;font-weight:700}
.meta{font-size:11.5px;color:var(--muted);font-family:var(--mono);white-space:pre-wrap;line-height:1.55;margin-top:6px}
details{margin-top:8px}
summary{cursor:pointer;color:#b6cdf2;font-size:12px}
.footer{color:var(--dim);font-size:11px;margin-top:14px;line-height:1.6}
@media(max-width:980px){.grid-top,.grid-bottom{grid-template-columns:1fr}.readouts .readout-grid{grid-template-columns:1fr 1fr}.big{margin-left:0;width:100%}}
@media(max-width:560px){main{padding:10px}.topbar{padding:12px}.readouts .readout-grid{grid-template-columns:1fr}.chart-card canvas{height:190px}}
</style>
</head>
<body>
<header class="topbar">
  <div>
    <h1>MC02 板1 · 模式4 伸腿直行全程回放</h1>
    <div class="sub">TASK-033 §8.1 · 原始日志 v14 · 20° / 30° / 40° 三次独立连续记录 · 时间轴相对本次 PREP 后首条完整 HR</div>
  </div>
  <div class="badges">
    <span class="badge">walk_can2 v14</span>
    <span class="badge warn" id="virtualBadge">虚拟功率 24V/24W（占位，非真实功率）</span>
  </div>
</header>
<main>
  <section class="panel controls">
    <div class="row">
      <div class="seg" id="angleTabs"></div>
      <button class="btn primary" id="playBtn">▶ 播放</button>
      <button class="btn" id="restartBtn">⏮ 重播</button>
      <label class="field">速度
        <select id="speedSel">
          <option value="1">1× 原速</option>
          <option value="0.5">0.5× 慢放</option>
          <option value="0.25">0.25× 慢放</option>
          <option value="0.1">0.1× 超慢放</option>
        </select>
      </label>
      <label class="check"><input type="checkbox" id="fitToggle" checked> 显示拟合 / 目标参考</label>
      <span class="mono big" id="timeLabel">0.000 s / 0.000 s</span>
    </div>
    <div class="timeline-row">
      <input type="range" id="timeSlider" min="0" max="1" step="0.001" value="0">
    </div>
    <div class="stages" id="stageButtons"><span class="lab">阶段跳转</span></div>
  </section>

  <div class="warn-strip">本回放只展示板端记录。虚拟功率 24V/24W 为占位输入，<b>不是真实功率</b>；按键输入、实际承重、地面位移未记录，显示为未知。原始日志存在串口丢行/截断，缺失字段显示为 — / 未知。</div>

  <section class="grid-top">
    <div class="panel">
      <div class="panel-head"><h2>车体侧视示意</h2><span class="hint">示意非比例 · 车体俯仰与腿部角度随实测更新</span></div>
      <svg id="sideSvg" viewBox="0 0 420 270" role="img" aria-label="车体侧视示意">
        <defs>
          <marker id="arrow" markerWidth="7" markerHeight="7" refX="6" refY="3.5" orient="auto"><path d="M0,0 L7,3.5 L0,7 Z" fill="#8fa8cf"/></marker>
        </defs>
        <line x1="18" y1="225" x2="402" y2="225" stroke="#3b5177" stroke-width="2"/>
        <g id="chassisG">
          <rect x="72" y="120" width="276" height="40" rx="12" fill="#1d3155" stroke="#5b84c4" stroke-width="1.5"/>
          <rect x="86" y="106" width="120" height="16" rx="5" fill="#223b66" stroke="#446ca8" stroke-width="1"/>
          <text x="210" y="145" text-anchor="middle" fill="#cfe2ff" font-size="12" font-family="system-ui">MC02 底盘（示意）</text>
          <line x1="336" y1="140" x2="380" y2="140" stroke="#8fa8cf" stroke-width="1.6" marker-end="url(#arrow)"/>
          <text x="366" y="132" fill="#8fa8cf" font-size="10" font-family="system-ui">车头</text>
          <g id="wheelFront"><circle cx="292" cy="165" r="22" fill="#0c1529" stroke="#6c8fc7" stroke-width="2"/><circle cx="292" cy="165" r="12" fill="#182847" stroke="#5b84c4" stroke-width="1"/><line x1="292" y1="145" x2="292" y2="185" stroke="#6c8fc7" stroke-width="1.2" class="spoke"/><line x1="272" y1="165" x2="312" y2="165" stroke="#6c8fc7" stroke-width="1.2" class="spoke"/></g>
          <g id="wheelRear"><circle cx="128" cy="165" r="22" fill="#0c1529" stroke="#6c8fc7" stroke-width="2"/><circle cx="128" cy="165" r="12" fill="#182847" stroke="#5b84c4" stroke-width="1"/><line x1="128" y1="145" x2="128" y2="185" stroke="#6c8fc7" stroke-width="1.2" class="spoke"/><line x1="108" y1="165" x2="148" y2="165" stroke="#6c8fc7" stroke-width="1.2" class="spoke"/></g>
          <circle cx="82" cy="154" r="5" fill="#182847" stroke="#8fa8cf" stroke-width="1.5"/>
          <line id="legTargetL" x1="82" y1="154" x2="82" y2="238" stroke="#7dd3fc" stroke-width="1.4" stroke-dasharray="4 4" opacity=".7"/>
          <line id="legTargetR" x1="82" y1="154" x2="82" y2="238" stroke="#fdba74" stroke-width="1.4" stroke-dasharray="4 4" opacity=".7"/>
          <line id="legActualL" x1="82" y1="154" x2="82" y2="238" stroke="#38bdf8" stroke-width="3.2" stroke-linecap="round"/>
          <line id="legActualR" x1="82" y1="154" x2="82" y2="238" stroke="#fb923c" stroke-width="2.4" stroke-linecap="round" opacity=".95"/>
          <text id="legTextL" x="90" y="192" fill="#7dd3fc" font-size="10" font-family="ui-monospace,monospace">L --°</text>
          <text id="legTextR" x="90" y="206" fill="#fdba74" font-size="10" font-family="ui-monospace,monospace">R --°</text>
        </g>
        <text x="20" y="244" fill="#63789c" font-size="9.5" font-family="system-ui">地面（固定）</text>
        <text id="svgPitch" x="20" y="26" fill="#b9cdf0" font-size="11" font-family="ui-monospace,monospace">俯仰变化 Δ --°</text>
        <text x="20" y="41" fill="#63789c" font-size="9.5" font-family="system-ui">左右腿按同侧独立角度叠加显示；蓝=左腿，橙=右腿；虚线=目标参考</text>
      </svg>
      <div class="unknown-note">
        <span>按键输入：未知（未记录）</span><span>实际承重：未知（未记录）</span><span>地面位移：未知（未记录）</span>
      </div>
    </div>

    <div class="panel readouts">
      <div class="panel-head"><h2>当前状态</h2><span class="stage-badge" id="stageBadge">—</span></div>
      <div class="readout-grid">
        <div class="card"><div class="k">阶段 / LpCore状态</div><div class="v" id="ro-stage">—</div><div class="s" id="ro-lp">—</div></div>
        <div class="card"><div class="k">轮组模式 / 故障 / 安全</div><div class="v" id="ro-wm">—</div><div class="s" id="ro-fault">—</div></div>
        <div class="card"><div class="k">俯仰：实测 Δ / 拟合 Δ</div><div class="v" id="ro-pitch">—</div><div class="s" id="ro-pitch2">—</div></div>
        <div class="card"><div class="k">偏航变化 / 航向修正</div><div class="v" id="ro-yaw">—</div><div class="s" id="ro-yaw2">—</div></div>
        <div class="card"><div class="k">左腿角度：实测 / 目标</div><div class="v" id="ro-legL">—</div><div class="s" id="ro-legL2">—</div></div>
        <div class="card"><div class="k">右腿角度：实测 / 目标</div><div class="v" id="ro-legR">—</div><div class="s" id="ro-legR2">—</div></div>
        <div class="card"><div class="k">左腿力矩：反馈 / 命令</div><div class="v" id="ro-tqL">—</div><div class="s" id="ro-tqL2">—</div></div>
        <div class="card"><div class="k">右腿力矩：反馈 / 命令</div><div class="v" id="ro-tqR">—</div><div class="s" id="ro-tqR2">—</div></div>
        <div class="card wide"><div class="k">四轮目标 / 反馈转速（转子rpm）</div>
          <table class="wheel-table"><thead><tr><th>轮</th><th>目标</th><th>反馈</th><th>输出raw</th><th>轮轴角rad</th></tr></thead><tbody id="wheelRows"></tbody></table>
        </div>
        <div class="card wide warnish"><div class="k">功率来源（虚拟占位，非真实功率） / 需求 / 限后</div><div class="v" id="ro-power">—</div><div class="s" id="ro-power2">—</div></div>
        <div class="card wide"><div class="k">未记录项</div><div class="v" style="font-weight:500;color:#a9bde0">按键/操作输入：未知 · 实际承重：未知 · 地面位移：未知 · 真实功率：未知（仅虚拟24W占位）</div></div>
      </div>
    </div>
  </section>

  <section class="panel" style="margin-bottom:12px">
    <div class="panel-head"><h2>曲线回放</h2><span class="hint">横轴均为相对本次首条 PREP HR 的时间(s)；可点击/拖动曲线区域定位；虚线为参考/拟合，实线为实测</span></div>
    <div class="charts">
      <div class="chart-card"><div class="chart-title"><span>俯仰：实测变化 vs 拟合</span><span class="unit">° 相对起点 · 拟合范围0–40°</span></div><div class="legend" id="legend-pitch"></div><canvas id="chart-pitch"></canvas></div>
      <div class="chart-card"><div class="chart-title"><span>腿部伸展角：左右实测 vs 目标</span><span class="unit">° 相对起点 · 目标来自WL x_ref(约5Hz)</span></div><div class="legend" id="legend-leg"></div><canvas id="chart-leg"></canvas></div>
      <div class="chart-card"><div class="chart-title"><span>腿部力矩：左右反馈 vs 命令</span><span class="unit">N·m · 命令来自WL(约5Hz)；点线为拟合参考(仅5–38°运动段)</span></div><div class="legend" id="legend-torque"></div><canvas id="chart-torque"></canvas></div>
      <div class="chart-card tall"><div class="chart-title"><span>四轮转速：目标 vs 反馈</span><span class="unit">转子rpm · 实线反馈，虚线目标</span></div><div class="legend" id="legend-wheel"></div><canvas id="chart-wheel"></canvas></div>
      <div class="chart-card"><div class="chart-title"><span>偏航变化（IMU yaw_rel 相对起点）</span><span class="unit">°</span></div><div class="legend" id="legend-yaw"></div><canvas id="chart-yaw"></canvas></div>
    </div>
  </section>

  <section class="grid-bottom">
    <div class="panel">
      <div class="panel-head"><h2>阶段与事件</h2><span class="hint">点击事件可跳转；无精确时标事件显示相邻有效帧限定区间/事件顺序</span></div>
      <div class="event-list" id="eventList"></div>
    </div>
    <div class="panel">
      <div class="panel-head"><h2>校验与数据来源</h2><span class="hint">对照 CODEX-039 基准</span></div>
      <div id="validationBox"></div>
      <details><summary>采样、破损行过滤、对齐误差与阶段交叉核对明细</summary><div class="meta" id="metaBox"></div></details>
    </div>
  </section>

  <div class="footer">
    说明：本工具只解析本地日志并生成静态HTML，不连接板卡、不生成控制指令。阶段名优先采用 <span class="mono"># WALK STAGE</span>、WD/WL状态核对（HR中模式4阶段字段复用爬坡枚举，原始值显示在明细）。WL最后一列相对伸腿启动计时，按每次G确认启动事件的HR区间及WL↔HR腿角插值匹配估计绝对时标，不直接当绝对时间。力矩反馈/命令、轮速、偏航等按板端原始数值显示；WL/WD为约5Hz，HR为约15Hz。没有记录到的按键、承重、地面位移及真实功率一律标为未知。
  </div>
</main>
<script>
const DATA = __DATA__;
const STAGE_ORDER = ["PREP","EXTEND","HOLD","STRAIGHT","FULL","LOWER","RECOVER","DONE","OFF"];
const STAGE_COLORS = {PREP:"#4b5d7d",EXTEND:"#1d7f9e",HOLD:"#1c8069",STRAIGHT:"#7a5bd6",FULL:"#8a5bd6",LOWER:"#b46a1e",RECOVER:"#51627f",DONE:"#3b4a63",OFF:"#7a3340"};
const STAGE_CN = {PREP:"准备 PREP",EXTEND:"伸腿 EXTEND",HOLD:"到位保持 HOLD",STRAIGHT:"直行 STRAIGHT",FULL:"全向 FULL",LOWER:"受控回落 LOWER",RECOVER:"卸载/失能 RECOVER",DONE:"完成 DONE",OFF:"退出 OFF"};
const WHEEL_NAMES = ["RF","LF","LR","RR"];
const WHEEL_COLORS = ["#f87171","#34d399","#60a5fa","#c084fc"];
const COL = {cyan:"#38bdf8",orange:"#fb923c",cyanLt:"#7dd3fc",orangeLt:"#fdba74",fit:"#fbbf24",purple:"#b48cff",muted:"#90a4c7"};
let angle = 40, cur = 0, playing = false, speed = 1, fitOn = true, lastTs = 0, lastDraw = 0;
let A = null, charts = [], evActive = -1;

function $(id){ return document.getElementById(id); }
function fmt(v,d=1,sign=false){ if(v===null||v===undefined||!isFinite(v)) return "—"; let s=(sign&&v>0?"+":"")+Number(v).toFixed(d); return s; }
function fmtDeg(v,d=1){ return fmt(v,d,true)+"°"; }
function clamp(v,a,b){ return Math.max(a,Math.min(b,v)); }
function wmName(m){ return {0:"OFF",1:"HOLD",2:"SPEED",3:"ZERO"}[m] || ("WM"+m); }
function stageFromRel(t){ let s="PREP"; for(const fr of A.frames){ if(fr.rel<=t+1e-9) s=fr.stage||s; else break; } return s; }
function frameAt(t){
  let lo=0, hi=A.frames.length-1, ans=0;
  while(lo<=hi){ const m=(lo+hi)>>1; if(A.frames[m].rel<=t+1e-9){ ans=m; lo=m+1; } else hi=m-1; }
  return A.frames[ans];
}
function wlAt(t){
  let lo=0, hi=A.wl.length-1, ans=-1;
  while(lo<=hi){ const m=(lo+hi)>>1; if(A.wl[m].rel<=t+1e-9){ ans=m; lo=m+1; } else hi=m-1; }
  return ans>=0 ? A.wl[ans] : null;
}
function isOffAt(t){
  if(!A.off) return false;
  if(A.off.time_unknown) return t >= A.offsets.duration_s - 1e-6;
  return t >= A.off.rel - 1e-6;
}
function interpSeries(data, t){
  // data: [[x,y|null],...] sorted by x (linear, skip null gaps)
  if(!data.length) return null;
  let lo=0, hi=data.length-1, ans=-1;
  while(lo<=hi){ const m=(lo+hi)>>1; if(data[m][0]<=t+1e-9){ ans=m; lo=m+1; } else hi=m-1; }
  if(ans<0) return null;
  if(ans===data.length-1) return data[ans][1];
  const a=data[ans], b=data[ans+1];
  if(a[1]===null||b[1]===null) return a[1];
  if(b[0]===a[0]) return a[1];
  const w=clamp((t-a[0])/(b[0]-a[0]),0,1);
  return a[1]+(b[1]-a[1])*w;
}
function frameSeries(key){ return A.frames.map(fr=>[fr.rel, fr[key]===undefined?null:fr[key]]); }
function wlSeries(key){ return A.wl.map(w=>[w.rel, w[key]===undefined?null:w[key]]); }

function prepareChartData(d){
  const mf = key=>d.frames.map(fr=>[fr.rel, (fr[key]===undefined?null:fr[key])]);
  const mw = key=>d.wl.map(w=>[w.rel, (w[key]===undefined?null:w[key])]);
  d._charts = {
    pitch: [
      {id:"pitch_meas", name:"俯仰实测Δ", color:COL.cyan, pts:mf("pitch_delta")},
      {id:"pitch_fit", name:"俯仰拟合Δ", color:COL.fit, dash:[6,4], fitOnly:true, pts:mf("pitch_fit_delta")}
    ],
    leg: [
      {id:"legL", name:"左腿实测", color:COL.cyan, pts:mf("extL")},
      {id:"legR", name:"右腿实测", color:COL.orange, pts:mf("extR")},
      {id:"tgL", name:"左腿目标", color:COL.cyanLt, dash:[5,4], fitOnly:true, pts:mw("target_deg")},
      {id:"tgR", name:"右腿目标", color:COL.orangeLt, dash:[5,4], fitOnly:true, pts:mw("target_deg")}
    ],
    torque: [
      {id:"tqL", name:"左反馈", color:COL.cyan, pts:mf("tq0")},
      {id:"tqR", name:"右反馈", color:COL.orange, pts:mf("tq1")},
      {id:"cmdL", name:"左命令", color:COL.cyanLt, dash:[5,4], fitOnly:true, pts:mw("cmd0")},
      {id:"cmdR", name:"右命令", color:COL.orangeLt, dash:[5,4], fitOnly:true, pts:mw("cmd1")},
      {id:"fitL", name:"左拟合", color:"#fbbf24", dash:[2,4], dot:true, fitOnly:true, pts:mf("tfitL")},
      {id:"fitR", name:"右拟合", color:"#f97316", dash:[2,4], dot:true, fitOnly:true, pts:mf("tfitR")}
    ],
    wheel: [],
    yaw: [
      {id:"yaw", name:"偏航变化Δ", color:COL.purple, pts:mf("yaw_delta")}
    ]
  };
  for(let j=0;j<4;j++){
    d._charts.wheel.push({id:"wt"+j, name:WHEEL_NAMES[j]+"目标", color:WHEEL_COLORS[j], dash:[5,4], alpha:.8, dot:true, pts:d.frames.map(fr=>[fr.rel, fr.wt[j]])});
    d._charts.wheel.push({id:"wf"+j, name:WHEEL_NAMES[j]+"反馈", color:WHEEL_COLORS[j], pts:d.frames.map(fr=>[fr.rel, fr.wf[j]])});
  }
}

function buildChartsForAngle(){
  charts = [
    {key:"pitch", id:"chart-pitch", legend:"legend-pitch", yUnit:"°", series:A._charts.pitch, def:{color:"#263b63"}},
    {key:"leg", id:"chart-leg", legend:"legend-leg", yUnit:"°", series:A._charts.leg},
    {key:"torque", id:"chart-torque", legend:"legend-torque", yUnit:"N·m", series:A._charts.torque},
    {key:"wheel", id:"chart-wheel", legend:"legend-wheel", yUnit:"rpm", series:A._charts.wheel},
    {key:"yaw", id:"chart-yaw", legend:"legend-yaw", yUnit:"°", series:A._charts.yaw}
  ];
  for(const ch of charts) buildLegend(ch);
  drawAllCharts();
}
function visibleSeries(ch){ return ch.series.filter(s=>!s.fitOnly || fitOn); }
function buildLegend(ch){
  const el=$(ch.legend); let html="";
  if(ch.key==="wheel"){
    html='<span class="li"><span class="sw dash" style="color:#9fb3d4"></span>虚线=目标</span><span class="li"><span class="sw" style="color:#9fb3d4"></span>实线=反馈</span>';
    for(let j=0;j<4;j++) html+=`<span class="li"><span class="sw" style="color:${WHEEL_COLORS[j]}"></span>${WHEEL_NAMES[j]}</span>`;
  } else {
    for(const s of ch.series){
      if(s.fitOnly && !fitOn) continue;
      const cls=s.dash ? (s.dot?"dot":"dash") : "";
      html+=`<span class="li"><span class="sw ${cls}" style="color:${s.color}"></span>${s.name}</span>`;
    }
  }
  el.innerHTML=html;
}

function niceStep(span, target){
  if(!(span>0)) return 1;
  const raw=span/target, p=Math.pow(10,Math.floor(Math.log10(raw))), n=raw/p;
  let m=1; if(n>=5) m=10; else if(n>=2) m=5; else if(n>=1) m=2;
  return m*p;
}
function drawChart(ch){
  const canvas=$(ch.id), cw=canvas.clientWidth||600, chh=canvas.clientHeight||215, dpr=window.devicePixelRatio||1;
  if(canvas.width!==Math.round(cw*dpr)||canvas.height!==Math.round(chh*dpr)){ canvas.width=Math.round(cw*dpr); canvas.height=Math.round(chh*dpr); }
  const ctx=canvas.getContext("2d"); ctx.setTransform(dpr,0,0,dpr,0,0); ctx.clearRect(0,0,cw,chh);
  const M={l:50,r:14,t:16,b:25}; const W=cw-M.l-M.r, H=chh-M.t-M.b;
  const dur=Math.max(0.001,A.offsets.duration_s);
  const vis=visibleSeries(ch);
  let ymin=Infinity, ymax=-Infinity;
  for(const s of vis) for(const p of s.pts){ if(p[1]!==null && p[1]!==undefined && isFinite(p[1])){ ymin=Math.min(ymin,p[1]); ymax=Math.max(ymax,p[1]); } }
  if(!isFinite(ymin)){ ymin=-1; ymax=1; }
  if(ymin>0) ymin=0; if(ymax<0) ymax=0;
  if(Math.abs(ymax-ymin)<1e-6){ ymin-=1; ymax+=1; }
  const pad=(ymax-ymin)*0.08; ymin-=pad; ymax+=pad;
  const X=t=>M.l + clamp(t/dur,0,1)*W;
  const Y=v=>M.t + (1-(v-ymin)/(ymax-ymin))*H;
  // stage bands
  const bands=[];
  for(const fr of A.frames){
    const st=fr.stage||"—";
    if(!bands.length || bands[bands.length-1].stage!==st) bands.push({stage:st, a:fr.rel, b:fr.rel});
    else bands[bands.length-1].b=fr.rel;
  }
  if(bands.length) bands[bands.length-1].b=Math.max(bands[bands.length-1].b,dur);
  for(const bd of bands){
    const x0=X(bd.a), x1=X(bd.b);
    ctx.fillStyle=(STAGE_COLORS[bd.stage]||"#334155")+"2e"; ctx.fillRect(x0,M.t,Math.max(0,x1-x0),H);
    if(x1-x0>32){ ctx.fillStyle="rgba(200,220,255,.55)"; ctx.font="10px system-ui"; ctx.fillText(bd.stage, x0+4, M.t+11); }
  }
  // grid + axes
  ctx.lineWidth=1; ctx.strokeStyle="rgba(72,98,148,.36)"; ctx.fillStyle="#90a4c7"; ctx.font="10px ui-monospace,monospace";
  const ystep=niceStep(ymax-ymin,5); const y0=Math.ceil(ymin/ystep)*ystep;
  for(let y=y0; y<=ymax+1e-9; y+=ystep){
    const py=Y(y); ctx.beginPath(); ctx.moveTo(M.l,py); ctx.lineTo(M.l+W,py); ctx.stroke();
    ctx.textAlign="right"; ctx.fillText(Math.abs(ystep)<1?y.toFixed(2):y.toFixed(0), M.l-5, py+3);
  }
  ctx.strokeStyle="rgba(140,170,220,.45)"; ctx.beginPath(); ctx.moveTo(M.l,M.t); ctx.lineTo(M.l,M.t+H); ctx.lineTo(M.l+W,M.t+H); ctx.stroke();
  const xstep=niceStep(dur, Math.max(4,Math.floor(W/90)));
  for(let x=0; x<=dur+1e-9; x+=xstep){
    const px=X(x); ctx.strokeStyle="rgba(72,98,148,.25)"; ctx.beginPath(); ctx.moveTo(px,M.t); ctx.lineTo(px,M.t+H); ctx.stroke();
    ctx.fillStyle="#90a4c7"; ctx.textAlign="center"; ctx.fillText(x.toFixed(xstep<1?1:0)+"s", px, chh-8);
  }
  ctx.fillStyle="#6f84a8"; ctx.textAlign="left"; ctx.fillText(ch.yUnit, 6, M.t+10);
  // zero line
  if(ymin<0 && ymax>0){ ctx.strokeStyle="rgba(180,205,245,.35)"; ctx.setLineDash([4,4]); ctx.beginPath(); ctx.moveTo(M.l,Y(0)); ctx.lineTo(M.l+W,Y(0)); ctx.stroke(); ctx.setLineDash([]); }
  // series
  ctx.save(); ctx.beginPath(); ctx.rect(M.l,M.t,W,H); ctx.clip();
  for(const s of vis){
    if(!s.pts.length) continue;
    ctx.strokeStyle=s.color; ctx.lineWidth=s.dot?1.0:(s.dash?1.35:1.8); ctx.setLineDash(s.dash||[]); ctx.globalAlpha=s.alpha||1;
    ctx.beginPath(); let pen=false;
    for(const p of s.pts){
      if(p[1]===null||p[1]===undefined||!isFinite(p[1])){ pen=false; continue; }
      const px=X(p[0]), py=Y(p[1]);
      if(!pen){ ctx.moveTo(px,py); pen=true; } else ctx.lineTo(px,py);
    }
    ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha=1;
  }
  // cursor
  const cx=X(cur); ctx.strokeStyle="rgba(230,242,255,.8)"; ctx.lineWidth=1.2; ctx.setLineDash([3,3]); ctx.beginPath(); ctx.moveTo(cx,M.t); ctx.lineTo(cx,M.t+H); ctx.stroke(); ctx.setLineDash([]);
  for(const s of vis){
    const y=interpSeries(s.pts,cur);
    if(y!==null){ ctx.fillStyle=s.color; ctx.beginPath(); ctx.arc(cx, clamp(Y(y),M.t,M.t+H), 3, 0, Math.PI*2); ctx.fill(); ctx.strokeStyle="#0b1020"; ctx.lineWidth=1; ctx.stroke(); }
  }
  ctx.restore();
}
function drawAllCharts(){ for(const ch of charts) drawChart(ch); }

function buildAngleTabs(){
  const wrap=$("angleTabs"); wrap.innerHTML="";
  for(const deg of [20,30,40]){
    const b=document.createElement("button"); b.textContent=deg+"°"; b.dataset.deg=deg;
    b.className=(deg===angle?"active":""); b.onclick=()=>setAngle(deg); wrap.appendChild(b);
  }
}
function buildStageButtons(){
  const wrap=$("stageButtons"); wrap.innerHTML='<span class="lab">阶段跳转</span>';
  const order=STAGE_ORDER.concat(Object.keys(A.stage_times).filter(s=>!STAGE_ORDER.includes(s)));
  for(const st of order){
    if(!(st in A.stage_times)) continue;
    const b=document.createElement("button"); b.className="stage-btn"+(st==="OFF"?" off":""); b.dataset.stage=st;
    const rel=A.stage_times[st]; const unknownOff = st==="OFF" && A.off && A.off.time_unknown;
    b.textContent=(unknownOff?"OFF（时间未知）":st)+" · "+Number(rel).toFixed(2)+"s";
    b.title=STAGE_CN[st]||st;
    b.onclick=()=>{ pause(); setCur(Number(rel), true); };
    wrap.appendChild(b);
  }
}
function eventTimeText(e){
  if(e.type==="off"){
    if(e.time_unknown) return "时间未知\n（事件顺序末尾）";
    return "≈"+Number(e.rel).toFixed(3)+"s";
  }
  if(e.t_lo_us!==null && e.t_hi_us!==null && e.t_hi_us>e.t_lo_us){
    const lo=(e.t_lo_us-A.offsets.t0_us)/1e6, hi=(e.t_hi_us-A.offsets.t0_us)/1e6;
    const mid=(e.rel!==null && e.rel!==undefined)?("≈"+Number(e.rel).toFixed(3)+"s"):"区间";
    return mid+"\n["+lo.toFixed(3)+"~"+hi.toFixed(3)+"]";
  }
  if(e.time_known && e.rel!==null) return "≈"+Number(e.rel).toFixed(3)+"s";
  return "时间未知\n（事件顺序）";
}
function renderEvents(){
  const box=$("eventList"); box.innerHTML="";
  A.events.forEach((e,idx)=>{
    const div=document.createElement("div"); div.className="event-item"; div.dataset.idx=idx;
    let tag="EVT", cls="";
    if(e.type==="stage"){ tag="STAGE"; cls="stage"; }
    else if(e.type==="off"){ tag="OFF"; cls="off"; }
    else if(e.type==="disable_tx"||e.type==="disable_enq"){ tag="失能"; cls="warn"; }
    else if(e.type==="lower_req"){ tag="回落"; cls="warn"; }
    else if(e.type==="leg_start"){ tag="启动"; cls="stage"; }
    else if(e.type==="gear"){ tag="档位"; cls=""; }
    const t=eventTimeText(e);
    div.innerHTML=`<span class="et-tag ${cls}">${tag}</span><span class="et-main">${escapeHtml(e.text||"")}</span><span class="et-time">${t}</span>`;
    div.onclick=()=>{ if(e.rel!==null && e.rel!==undefined && e.type!=="off"){ pause(); setCur(clamp(e.rel,0,A.offsets.duration_s), true); } else if(e.type==="off"){ pause(); setCur(A.offsets.duration_s, true); } };
    box.appendChild(div);
  });
  highlightActiveEvent();
}
function escapeHtml(s){ return String(s).replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c])); }
function highlightActiveEvent(){
  let active=-1;
  A.events.forEach((e,idx)=>{ if(e.rel!==null && e.rel!==undefined && e.rel<=cur+1e-6 && e.type!=="off") active=idx; });
  if(isOffAt(cur)){ const offidx=A.events.findIndex(e=>e.type==="off"); if(offidx>=0) active=offidx; }
  if(active!==evActive){ evActive=active; const box=$("eventList"); Array.from(box.children).forEach((el,i)=>el.classList.toggle("active",i===active)); const ae=box.children[active]; if(ae && playing) ae.scrollIntoView({block:"nearest"}); }
}
function renderValidation(){
  const chk=A.validation.map(c=>`<tr><td>${escapeHtml(c.name)}</td><td>${escapeHtml(String(c.actual))}</td><td>${escapeHtml(String(c.expected))}</td><td class="${c.ok?"pass":"fail"}">${c.ok?"PASS":"FAIL"}</td></tr>`).join("");
  const m=A.metrics, c=A.counts, al=A.alignment, cc=A.crosscheck;
  $("validationBox").innerHTML=`<table class="checks"><thead><tr><th>项目</th><th>解析</th><th>基准</th><th>判定</th></tr></thead><tbody>${chk}</tbody></table>`;
  const off=A.off;
  $("metaBox").textContent =
`源文件: ${A.file}
固件版本: walk_can2 v14 (归档 ca1fee85 / bc0c6b9b)
虚拟功率: ${A.virtual?"是（PW末列 virtual=1，24V/24W占位，非真实功率）":"未检测到PW虚拟标记"}
运动段: ${m.motion_frames}帧, 时长${m.motion_s.toFixed(3)}s, 偏航Δ${fmt(m.yaw_delta_deg,3,true)}°, 最大|偏航偏差|${m.max_abs_yaw_deg.toFixed(2)}°, 后4秒均速${m.rpm4s.toFixed(1)}rpm
轮端位移(核心段, 75mm半径): ${m.rim_mm.join(" / ")} mm
OFF记录: ${off?off.kind+" ("+off.fields_present+"/"+off.fields_total+"字段"+(off.time_unknown?", 时间未知，按事件顺序":"")+")":"无"}
采样统计: HR raw/complete/invalid=${c.hr_raw}/${c.hr_complete}/${c.hr_invalid}, 核心=${c.core_frames}, 事后完整=${c.post_frames}; WL=${c.wl_raw}/${c.wl_valid}/${c.wl_invalid}, 对齐=${c.wl_aligned}; WD=${c.wd_raw}/${c.wd_valid}/${c.wd_invalid}, 配对=${c.wd_paired}, 有绝对时标=${c.wd_timed}
丢失估计(按间隔缺口): HR=${c.lost_hr_est} 最大gap=${c.max_gap_hr_ms}ms; WL=${c.lost_wl_est} 最大gap=${c.max_gap_wl_ms}ms; WD=${c.lost_wd_est} 最大gap=${c.max_gap_wd_ms}ms
WL对齐: t_start_offset=${al.t_start_us}us, 区间=[${al.bracket[0]}, ${al.bracket[1]}] (宽${al.bracket_width_ms}ms), 与HR腿角插值RMSE=${al.rmse_rad}rad, max=${al.max_abs_rad}rad, 对齐${al.aligned_wl}条; 预启动${al.pre_reset_wl}条未按相对计时使用
阶段交叉核对: #WALK STAGE vs HR原始爬坡枚举 一致${cc.stage_match}/不一致${cc.stage_mismatch}; 邻接WD阶段 一致${cc.wd_stage_match}/不一致${cc.wd_stage_mismatch}; WL的LpCore状态与阶段相容${cc.wl_lp_consistent}/${cc.wl_lp_total}
WD配对: 与同拍/相邻WL顺序配对赋时（${c.wd_paired}/${c.wd_valid}配对，${c.wd_timed}条有绝对时标）；WD末列是饱和计时sat_us，不当作绝对时标
拟合: ${A.fit.note}（保持/越界时沿用同分支最近有效俯仰拟合，力矩拟合仅5–38°运动段）
特征: 阶段名优先取# WALK STAGE（行序），HR/WD/WL转换无刷时间戳的按键等以相邻有效帧区间标记；WL hold_us按每次启动事件+腿角匹配对齐；未记录字段未知。`;
}

function updateSchematic(fr, wl, off){
  const pitch = fr ? fr.pitch_delta : 0;
  const g=$("chassisG"); if(g) g.setAttribute("transform",`rotate(${clamp(pitch,-35,35).toFixed(2)} 210 140)`);
  const extL = fr ? fr.extL : 0, extR = fr ? fr.extR : 0;
  const tgt = wl ? wl.target_deg : 0;
  const pivot={x:82,y:154}, len=86;
  function end(deg,ox){ const a=deg*Math.PI/180; return {x:pivot.x+ox-Math.sin(a)*len, y:pivot.y+Math.cos(a)*len}; }
  const eL=end(extL,-2), eR=end(extR,2), tL=end(tgt,-2), tR=end(tgt,2);
  $("legActualL").setAttribute("x2",eL.x.toFixed(1)); $("legActualL").setAttribute("y2",eL.y.toFixed(1));
  $("legActualR").setAttribute("x2",eR.x.toFixed(1)); $("legActualR").setAttribute("y2",eR.y.toFixed(1));
  $("legTargetL").setAttribute("x2",tL.x.toFixed(1)); $("legTargetL").setAttribute("y2",tL.y.toFixed(1));
  $("legTargetR").setAttribute("x2",tR.x.toFixed(1)); $("legTargetR").setAttribute("y2",tR.y.toFixed(1));
  $("legTextL").textContent=`L ${extL.toFixed(1)}° → ${wl?tgt.toFixed(1):"—"}°`;
  $("legTextR").textContent=`R ${extR.toFixed(1)}° → ${wl?tgt.toFixed(1):"—"}°`;
  $("svgPitch").textContent=off ? "OFF / 截断/未知" : `俯仰变化 Δ ${fmt(pitch,1,true)}°（拟合Δ ${fmt(fr?fr.pitch_fit_delta:null,1,true)}°）`;
  // wheel spin visual using theta average
  if(fr){ const th=(fr.theta[0]+fr.theta[1]+fr.theta[2]+fr.theta[3])/4*180/Math.PI; const deg=th%360;
    document.querySelectorAll("#wheelFront .spoke, #wheelRear .spoke").forEach(el=>{});
    const wf=$("wheelFront"), wr=$("wheelRear"); if(wf) wf.setAttribute("transform",`rotate(${deg.toFixed(1)} 292 165)`); if(wr) wr.setAttribute("transform",`rotate(${deg.toFixed(1)} 128 165)`);
  }
}

function setCard(id, v, s, id2){ const e=$(id); if(e) e.textContent=v; if(id2 && $(id2)) $(id2).textContent=s; }
function updateReadouts(fr, wl, off){
  const stage = off ? "OFF" : (fr.stage || "—");
  $("stageBadge").textContent = off ? "OFF（截断/未知）" : (STAGE_CN[fr.stage]||fr.stage);
  setCard("ro-stage", off ? "OFF" : (fr.stage||"—"), off ? "记录截断，字段缺失未知" : `LP=${wl?wl.lp_state_name:"—"} · 原始阶段字段=${fr.raw_stage}`);
  setCard("ro-wm", off ? "OFF" : wmName(fr.wm), off ? "状态未知（截断）" : `fault=${fr.fault} · run=${fr.run} · armed=${fr.armed}`);
  if(off){
    setCard("ro-pitch","—","OFF/截断未知","ro-pitch2");
    setCard("ro-yaw","—","—","ro-yaw2");
    setCard("ro-legL","—","—","ro-legL2"); setCard("ro-legR","—","—","ro-legR2");
    setCard("ro-tqL","—","—","ro-tqL2"); setCard("ro-tqR","—","—","ro-tqR2");
    $("ro-power").textContent="虚拟功率 24V/24W（占位，非真实功率）"; $("ro-power2").textContent="OFF：遥测未知";
    $("wheelRows").innerHTML='<tr><td colspan="5" style="text-align:center;color:#90a4c7">OFF 记录截断/字段未知</td></tr>';
    return;
  }
  const pd=fr.pitch_delta, pfd=fr.pitch_fit_delta;
  const pres=(pd!==null&&pfd!==null)?pd-pfd:null;
  $("ro-pitch").textContent=`Δ ${fmtDeg(pd,2)} / 拟合 ${pfd===null?"—":fmtDeg(pfd,2)}`;
  $("ro-pitch2").textContent=`绝对 ${fmt(fr.pitch*180/Math.PI,2,true)}° · 拟合绝对 ${fr.pitch_fit_abs===null?"—":fmt(fr.pitch_fit_abs,2,true)+"°"} · 残差Δ ${pres===null?"—":fmt(pres,2,true)+"°"}`;
  $("ro-yaw").textContent=`Δ ${fmtDeg(fr.yaw_delta,2)}`;
  $("ro-yaw2").textContent=`outer=${fr.outer} · yaw_corr=${fmt(fr.corr,4,true)} rad/s · imu=${fr.imu}/${fr.zero}`;
  const tgt=wl?wl.target_deg:null;
  $("ro-legL").textContent=`实测 ${fmtDeg(fr.extL,2)} / 目标 ${tgt===null?"—":fmtDeg(tgt,2)}`;
  $("ro-legL2").textContent=`x=${fmt(fr.leg0,4)} rad · vel=${fmt(fr.lvel0,3)} rad/s · MOS ${wl?wl.tmos0:"—"}°C`;
  $("ro-legR").textContent=`实测 ${fmtDeg(fr.extR,2)} / 目标 ${tgt===null?"—":fmtDeg(tgt,2)}`;
  $("ro-legR2").textContent=`x=${fmt(fr.leg1,4)} rad · vel=${fmt(fr.lvel1,3)} rad/s · MOS ${wl?wl.tmos1:"—"}°C`;
  $("ro-tqL").textContent=`反馈 ${fmt(fr.tq0,2)} / 命令 ${wl?fmt(wl.cmd0,2):"—"} N·m`;
  $("ro-tqL2").textContent=`WL反馈 ${wl?fmt(wl.fb0,2):"—"} · 拟合 ${fr.tfitL===null?"—":fmt(fr.tfitL,2)} (仅5–38°运动段)`;
  $("ro-tqR").textContent=`反馈 ${fmt(fr.tq1,2)} / 命令 ${wl?fmt(wl.cmd1,2):"—"} N·m`;
  $("ro-tqR2").textContent=`WL反馈 ${wl?fmt(wl.fb1,2):"—"} · 拟合 ${fr.tfitR===null?"—":fmt(fr.tfitR,2)} (仅5–38°运动段)`;
  let rows="";
  for(let j=0;j<4;j++){
    rows+=`<tr><td><span class="dot" style="background:${WHEEL_COLORS[j]}"></span>${WHEEL_NAMES[j]}</td><td>${fr.wt[j]}</td><td>${fr.wf[j].toFixed(1)}</td><td>${fr.out[j]}</td><td>${fr.theta[j].toFixed(3)}</td></tr>`;
  }
  $("wheelRows").innerHTML=rows;
  $("ro-power").textContent=`虚拟占位 24W · demand ${wl?fmt(wl.demand,1):"—"} W / limited ${wl?fmt(wl.limited,1):"—"} W`;
  $("ro-power2").textContent=`estimated ${wl?fmt(wl.est,1):"—"} W · PW virtual=${A.virtual?1:0} · 非真实功率测量`;
}

function updateAll(){
  if(!A) return;
  const off=isOffAt(cur); const fr=frameAt(cur); const wl=wlAt(cur);
  $("timeLabel").textContent=`${cur.toFixed(3)} s / ${A.offsets.duration_s.toFixed(3)} s`;
  $("timeSlider").max=A.offsets.duration_s; $("timeSlider").value=cur;
  updateSchematic(fr,wl,off); updateReadouts(fr,wl,off);
  drawAllCharts();
  // active stage button
  const st=off?"OFF":(fr.stage||"");
  document.querySelectorAll(".stage-btn").forEach(b=>b.classList.toggle("active",b.dataset.stage===st));
  highlightActiveEvent();
}
function setCur(t, keepPlaying=false){
  cur=clamp(t,0,A.offsets.duration_s);
  if(!keepPlaying){ /* caller keeps playing if needed */ }
  updateAll();
}
function pause(){ playing=false; $("playBtn").textContent="▶ 播放"; }
function togglePlay(){
  if(cur>=A.offsets.duration_s-1e-4) cur=0;
  playing=!playing; $("playBtn").textContent=playing?"⏸ 暂停":"▶ 播放"; lastTs=performance.now();
}
function setAngle(deg){
  pause(); cur=0; angle=deg;
  document.querySelectorAll("#angleTabs button").forEach(b=>b.classList.toggle("active",Number(b.dataset.deg)===deg));
  A=DATA[String(deg)];
  if(!A._charts) prepareChartData(A);
  $("virtualBadge").textContent=A.virtual?"虚拟功率 24V/24W（占位，非真实功率）":"未检测到虚拟功率标记";
  $("virtualBadge").className="badge "+(A.virtual?"warn":"");
  $("fitToggle").checked=fitOn;
  $("playBtn").textContent="▶ 播放";
  buildStageButtons(); renderEvents(); renderValidation(); buildChartsForAngle(); updateAll();
}
function onResize(){ drawAllCharts(); }

function bind(){
  buildAngleTabs();
  $("playBtn").onclick=togglePlay;
  $("restartBtn").onclick=()=>{ pause(); setCur(0,true); };
  $("speedSel").onchange=e=>{ speed=Number(e.target.value); };
  $("fitToggle").onchange=e=>{ fitOn=e.target.checked; for(const ch of charts) buildLegend(ch); drawAllCharts(); };
  $("timeSlider").oninput=e=>{ cur=Number(e.target.value); updateAll(); };
  for(const id of ["chart-pitch","chart-leg","chart-torque","chart-wheel","chart-yaw"]){
    const c=$(id);
    let dragging=false;
    const seekFromEvent=ev=>{
      const r=c.getBoundingClientRect(); const x=clamp(ev.clientX-r.left,0,r.width); const M={l:50,r:14}; const W=Math.max(1,r.width-M.l-M.r);
      const t=clamp((x-M.l)/W,0,1)*A.offsets.duration_s; pause(); cur=t; updateAll();
    };
    c.addEventListener("pointerdown",ev=>{ dragging=true; c.setPointerCapture(ev.pointerId); seekFromEvent(ev); });
    c.addEventListener("pointermove",ev=>{ if(dragging) seekFromEvent(ev); });
    c.addEventListener("pointerup",()=>{ dragging=false; });
    c.addEventListener("pointercancel",()=>{ dragging=false; });
  }
  window.addEventListener("resize",onResize);
  window.addEventListener("keydown",ev=>{
    if(ev.target && ["INPUT","SELECT","TEXTAREA"].includes(ev.target.tagName)) return;
    if(ev.code==="Space"){ ev.preventDefault(); togglePlay(); }
    else if(ev.code==="ArrowRight"){ pause(); setCur(cur+0.1,true); }
    else if(ev.code==="ArrowLeft"){ pause(); setCur(cur-0.1,true); }
  });
  // 使用固定间隔定时器推进，原速/慢放及后台/无头环境均可运行
  setInterval(()=>{
    if(!playing) return;
    const now=performance.now();
    if(!lastTs) lastTs=now;
    const dt=(now-lastTs)/1000; lastTs=now;
    cur+=dt*speed;
    if(cur>=A.offsets.duration_s){ cur=A.offsets.duration_s; playing=false; $("playBtn").textContent="▶ 播放"; }
    updateAll();
  },33);
}

prepareChartData(DATA["40"]);
prepareChartData(DATA["30"]);
prepareChartData(DATA["20"]);
bind();
setAngle(40);
</script>
</body>
</html>'''


def build_html(data):
    payload = json.dumps(data, ensure_ascii=False, separators=(",", ":")).replace("</", "<\\/")
    return HTML_TEMPLATE.replace("__DATA__", payload)


if __name__ == "__main__":
    main()
