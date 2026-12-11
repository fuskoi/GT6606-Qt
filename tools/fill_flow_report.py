#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
按样表模板填充流量报表 Excel。
用法:
  PYTHONPATH=/work/xunhuan/py_vendor \\
  python3 fill_flow_report.py <data.json> <out.xlsx>
  [可选模板路径，默认 /work/xunhuan/flow_report_template.xlsx]
"""
from __future__ import print_function

import json
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))

try:
    from openpyxl import load_workbook
    from openpyxl.cell.cell import MergedCell
except Exception:
    # 板端 vendored openpyxl（无系统包时）
    for p in (
        os.path.join(_HERE, "py_vendor"),
        "/work/xunhuan/py_vendor",
        os.path.join(_HERE, "..", "tools", "py_vendor"),
    ):
        if os.path.isdir(p) and p not in sys.path:
            sys.path.insert(0, p)
    from openpyxl import load_workbook
    from openpyxl.cell.cell import MergedCell

LINE_ROWS = [7, 9, 11, 13, 15]
GAP_ROWS = [8, 10, 12, 14, 16]
MAX_LINES = 5


def set_val(ws, row, col, value):
    cell = ws.cell(row, col)
    if isinstance(cell, MergedCell):
        return
    cell.value = value


def fmt_cn_time(s):
    """接受 'YYYY-MM-DD HH:MM' 或已是中文串。"""
    if not s:
        return ""
    if "年" in s:
        return s
    # 2026-10-29 14:42
    try:
        date, hm = s.strip().split()
        y, m, d = date.split("-")
        hh, mm = hm.split(":")[:2]
        return "%s年%s月%s日 %s时%s分" % (y, int(m), int(d), int(hh), int(mm))
    except Exception:
        return s


def replace_placeholders(text, mapping):
    if text is None:
        return text
    if not isinstance(text, str):
        try:
            text = unicode(text)  # noqa: py2
        except Exception:
            text = str(text)
    for k, v in mapping.items():
        text = text.replace("{%s}" % k, "" if v is None else str(v))
    return text


def fill(ws, data):
    station = data.get("station") or ""
    flow = float(data.get("flow_m3s") or 0)
    width = float(data.get("width_m") or 0)
    area = float(data.get("area_m2") or 0)
    avg_d = float(data.get("avg_depth_m") or 0)
    max_d = float(data.get("max_depth_m") or 0)
    avg_v = float(data.get("avg_vel_mps") or 0)
    max_v = float(data.get("max_vel_mps") or 0)
    wl = float(data.get("water_level_m") or 0)
    points = data.get("points") or []
    n_lines = min(len(points), MAX_LINES)

    mapping = {
        "YEAR": data.get("year") or "",
        "STATION": station,
        "FLOW": "%.2f" % flow,
        "T_START": fmt_cn_time(data.get("t_start")),
        "T_END": fmt_cn_time(data.get("t_end")),
        "WEATHER": data.get("weather") or "",
        "SECTION": data.get("section") or "",
        "METER_MODEL": data.get("meter_model") or "",
        "METER_NO": data.get("meter_no") or "",
        "METER_FORMULA": data.get("meter_formula") or "",
        "METER_YEAR": data.get("meter_year") or "",
        "METER_SIG": data.get("meter_sig") or "",
        "FLOW_U": "%.2f m³/s" % flow,
        "WIDTH_U": "%.2f m" % width,
        "AREA_U": "%.2f m²" % area,
        "AVG_DEPTH_U": "%.2f m" % avg_d,
        "MAX_DEPTH_U": "%.2f m" % max_d if max_d > 0 else "m",
        "AVG_VEL_U": "%.2fm/s" % avg_v,
        "MAX_VEL_U": "%.3fm/s" % max_v,
        "WL": "%.3f" % wl,
        "WL_U": "%.2f m" % wl,
        "N_LINES": str(n_lines),
    }

    for addr in ("A1", "A2", "A3", "E18", "L18", "E19", "L19", "AC19",
                 "L20", "E21", "L21", "AC21", "E22", "L22"):
        cell = ws[addr]
        if isinstance(cell, MergedCell):
            continue
        cell.value = replace_placeholders(cell.value, mapping)

    # 起点岸 / 终点岸
    bank0 = data.get("bank_start_m")
    bank1 = data.get("bank_end_m")
    if bank0 is None and points:
        bank0 = float(points[0].get("start_m") or 0)
    if bank1 is None:
        if width > 0 and bank0 is not None:
            bank1 = float(bank0) + width
        elif points:
            bank1 = float(points[-1].get("start_m") or 0)
    if bank0 is not None:
        set_val(ws, 6, 4, round(float(bank0), 2))
    if bank1 is not None:
        set_val(ws, 17, 4, round(float(bank1), 2))

    # 先收集垂线，便于算岸边/间隔部分面积与流量（对齐样表右侧列）
    lines = []
    for i in range(n_lines):
        p = points[i]
        start = float(p.get("start_m") or 0)
        depth = float(p.get("depth_m") or 0)
        rel = float(p.get("rel") or 0)
        pdepth = float(p.get("point_depth_m") or 0)
        speed = float(p.get("speed_mps") or 0)
        sig = int(p.get("signal_num") or 0)
        dur = float(p.get("duration_s") or 0)
        bed = float(p.get("bed_m") if p.get("bed_m") is not None else (wl - depth))
        coef = float(p.get("coef") or 1)
        mean_v = float(p.get("mean_v_mps") if p.get("mean_v_mps") is not None else speed)
        tm = p.get("time") or ""
        lines.append({
            "start": start, "depth": depth, "rel": rel, "pdepth": pdepth,
            "speed": speed, "sig": sig, "dur": dur, "bed": bed,
            "coef": coef, "mean_v": mean_v, "tm": tm,
        })

    def fill_partial(row, z, ab, ad):
        """Z部分平均 / AB平均水深 / AD间距 / AE测深垂线间 / AF部分 / AG测速垂线间 / AH取样垂线间"""
        z_r = round(z + 1e-8, 2)
        ab_r = round(ab + 1e-8, 2)
        ad_r = round(ad + 1e-8, 1) if ad >= 1 else round(ad + 1e-8, 2)
        ae = round(ab_r * ad_r + 1e-8, 1) if ab_r * ad_r >= 1 else round(ab_r * ad_r + 1e-8, 3)
        af = ae
        ag = af * z_r
        ag_r = round(ag + 1e-8, 3) if abs(ag) < 1 else round(ag + 1e-8, 2)
        set_val(ws, row, 26, z_r)
        set_val(ws, row, 28, ab_r)
        set_val(ws, row, 30, ad_r)
        set_val(ws, row, 31, ae)
        set_val(ws, row, 32, af)
        set_val(ws, row, 33, ag_r)
        set_val(ws, row, 34, ag_r)

    # 垂线本体
    for i, ln in enumerate(lines):
        r = LINE_ROWS[i]
        set_val(ws, r, 1, str(i + 1))
        set_val(ws, r, 4, round(ln["start"], 2))
        set_val(ws, r, 6, ln["tm"])
        set_val(ws, r, 7, round(wl, 2))
        set_val(ws, r, 9, round(ln["depth"], 2))
        set_val(ws, r, 10, round(ln["bed"], 2))
        set_val(ws, r, 11, round(ln["rel"], 2))
        set_val(ws, r, 12, round(ln["pdepth"], 2))
        set_val(ws, r, 13, ln["sig"])
        set_val(ws, r, 16, round(ln["dur"], 1) if ln["dur"] else "")
        set_val(ws, r, 17, ln["sig"])
        set_val(ws, r, 20, round(ln["dur"], 1) if ln["dur"] else "")
        set_val(ws, r, 21, round(ln["speed"], 3))
        set_val(ws, r, 23, ln["coef"])
        set_val(ws, r, 25, round(ln["mean_v"], 2))

    if lines:
        # 起点岸 → 第1垂线（水深/流速取半，岸流速为 0）
        if bank0 is not None:
            fill_partial(
                6,
                lines[0]["mean_v"] / 2.0,
                lines[0]["depth"] / 2.0,
                abs(lines[0]["start"] - float(bank0)),
            )
        # 垂线间
        for i in range(len(lines) - 1):
            a, b = lines[i], lines[i + 1]
            fill_partial(
                GAP_ROWS[i],
                (a["mean_v"] + b["mean_v"]) / 2.0,
                (a["depth"] + b["depth"]) / 2.0,
                abs(b["start"] - a["start"]),
            )
        # 末垂线 → 终点岸
        if bank1 is not None:
            last = lines[-1]
            fill_partial(
                GAP_ROWS[len(lines) - 1],
                last["mean_v"] / 2.0,
                last["depth"] / 2.0,
                abs(float(bank1) - last["start"]),
            )


def main():
    if len(sys.argv) < 3:
        print("usage: fill_flow_report.py data.json out.xlsx [template.xlsx]", file=sys.stderr)
        return 2
    data_path = sys.argv[1]
    out_path = sys.argv[2]
    tmpl = sys.argv[3] if len(sys.argv) > 3 else "/work/xunhuan/flow_report_template.xlsx"
    if not os.path.isfile(tmpl):
        alt = os.path.join(_HERE, "flow_report_template.xlsx")
        if os.path.isfile(alt):
            tmpl = alt
        else:
            print("template missing:", tmpl, file=sys.stderr)
            return 3

    with open(data_path, "r") as f:
        data = json.load(f)

    wb = load_workbook(tmpl)
    ws = wb[wb.sheetnames[0]]
    fill(ws, data)
    wb.save(out_path)
    print("OK", out_path)
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
